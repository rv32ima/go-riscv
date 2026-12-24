// SPDX-License-Identifier: GPL-2.0
/*
 * virtio_dom - VirtIO Preact Virtual-DOM bridge (/dev/dom0)
 *
 * Exposes a packet-framed bidirectional char device (/dev/dom0) over a
 * modern VirtIO MMIO device (DeviceID 0x444f). Each open() gets a unique
 * client_id with its own RX event queue and poll()/epoll() waitqueue.
 * Closing an fd automatically sends a CLOSE control packet so the browser
 * unmounts ephemeral UI trees owned by that process (e.g. on Ctrl-C).
 */

#include <linux/atomic.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/virtio.h>
#include <linux/virtio_config.h>
#include <linux/wait.h>

#define VIRTIO_ID_DOM		0x444f

#define VDOM_MSG_DATA		0
#define VDOM_MSG_CLOSE		1

#define VDOM_RX_BUFS		32
#define VDOM_RX_BUF_SIZE	4096
#define VDOM_DEFAULT_MAX_MSG	65536
#define VDOM_MAX_CLIENT_QUEUE	64

struct virtio_dom_config {
	__le32 version;
	__le32 max_msg_bytes;
} __packed;

struct virtio_dom_hdr {
	__le32 client_id;
	__le32 msg_type;
} __packed;

struct vdom_rx_pkt {
	struct list_head node;
	size_t len;
	size_t off;
	u8 data[];
};

struct vdom_client {
	struct list_head node;
	struct virtio_dom *vdom;
	u32 id;
	spinlock_t lock;
	struct list_head rx_list;
	unsigned int rx_count;
	wait_queue_head_t rx_wq;
};

struct virtio_dom {
	struct virtio_device *vdev;
	struct virtqueue *rx_vq;
	struct virtqueue *tx_vq;
	struct miscdevice miscdev;

	u32 version;
	u32 max_msg_bytes;
	atomic_t next_client_id;

	/* Protects rx_vq and clients list (acquired in IRQ context) */
	spinlock_t rx_lock;
	struct list_head clients;
	void *rx_bufs[VDOM_RX_BUFS];

	/* Serializes TX submissions; tx_spinlock protects tx_vq & tx_done */
	struct mutex tx_mutex;
	spinlock_t tx_spinlock;
	bool tx_done;
	wait_queue_head_t tx_wq;
};

static struct virtio_dom *g_vdom;

static void vdom_enqueue_client_pkt(struct vdom_client *client,
				    const u8 *payload, size_t len)
{
	struct vdom_rx_pkt *pkt;
	unsigned long flags;

	if (len == 0)
		return;

	pkt = kmalloc(struct_size(pkt, data, len), GFP_ATOMIC);
	if (!pkt)
		return;

	pkt->len = len;
	pkt->off = 0;
	memcpy(pkt->data, payload, len);

	spin_lock_irqsave(&client->lock, flags);
	if (client->rx_count >= VDOM_MAX_CLIENT_QUEUE) {
		struct vdom_rx_pkt *old = list_first_entry(&client->rx_list,
							   struct vdom_rx_pkt,
							   node);
		list_del(&old->node);
		client->rx_count--;
		kfree(old);
	}
	list_add_tail(&pkt->node, &client->rx_list);
	client->rx_count++;
	spin_unlock_irqrestore(&client->lock, flags);

	wake_up_interruptible(&client->rx_wq);
}

static void vdom_rx_done(struct virtqueue *vq)
{
	struct virtio_dom *vdom = vq->vdev->priv;
	unsigned long flags;
	unsigned int len;
	void *buf;
	bool need_kick = false;

	spin_lock_irqsave(&vdom->rx_lock, flags);
	while ((buf = virtqueue_get_buf(vq, &len)) != NULL) {
		if (len > sizeof(struct virtio_dom_hdr)) {
			const struct virtio_dom_hdr *hdr = buf;
			u32 client_id = le32_to_cpu(hdr->client_id);
			size_t plen = len - sizeof(*hdr);
			const u8 *payload = (const u8 *)buf + sizeof(*hdr);
			struct vdom_client *c;

			list_for_each_entry(c, &vdom->clients, node) {
				if (client_id == 0 || c->id == client_id) {
					vdom_enqueue_client_pkt(c, payload, plen);
					if (client_id != 0)
						break;
				}
			}
		}

		{
			struct scatterlist sg;

			sg_init_one(&sg, buf, VDOM_RX_BUF_SIZE);
			if (virtqueue_add_inbuf(vq, &sg, 1, buf, GFP_ATOMIC) == 0)
				need_kick = true;
		}
	}
	if (need_kick)
		virtqueue_kick(vq);
	spin_unlock_irqrestore(&vdom->rx_lock, flags);
}

static void vdom_tx_done(struct virtqueue *vq)
{
	struct virtio_dom *vdom = vq->vdev->priv;
	unsigned long flags;
	unsigned int len;
	bool woke = false;

	spin_lock_irqsave(&vdom->tx_spinlock, flags);
	while (virtqueue_get_buf(vq, &len) != NULL) {
		vdom->tx_done = true;
		woke = true;
	}
	spin_unlock_irqrestore(&vdom->tx_spinlock, flags);

	if (woke)
		wake_up(&vdom->tx_wq);
}

static bool vdom_tx_completed(struct virtio_dom *vdom)
{
	unsigned long flags;
	unsigned int len;
	bool done;

	spin_lock_irqsave(&vdom->tx_spinlock, flags);
	while (virtqueue_get_buf(vdom->tx_vq, &len) != NULL)
		vdom->tx_done = true;
	done = vdom->tx_done;
	spin_unlock_irqrestore(&vdom->tx_spinlock, flags);
	return done;
}

static int vdom_send_packet(struct virtio_dom *vdom, u32 client_id,
			    u32 msg_type, const void *payload, size_t plen)
{
	struct virtio_dom_hdr *hdr;
	struct scatterlist sg;
	size_t total = sizeof(*hdr) + plen;
	unsigned long flags;
	u8 *kbuf;
	int err;

	kbuf = kmalloc(total, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	hdr = (struct virtio_dom_hdr *)kbuf;
	hdr->client_id = cpu_to_le32(client_id);
	hdr->msg_type = cpu_to_le32(msg_type);
	if (plen > 0 && payload)
		memcpy(kbuf + sizeof(*hdr), payload, plen);

	mutex_lock(&vdom->tx_mutex);

	spin_lock_irqsave(&vdom->tx_spinlock, flags);
	vdom->tx_done = false;
	sg_init_one(&sg, kbuf, total);
	err = virtqueue_add_outbuf(vdom->tx_vq, &sg, 1, kbuf, GFP_ATOMIC);
	if (!err)
		virtqueue_kick(vdom->tx_vq);
	spin_unlock_irqrestore(&vdom->tx_spinlock, flags);

	if (!err)
		wait_event(vdom->tx_wq, vdom_tx_completed(vdom));

	mutex_unlock(&vdom->tx_mutex);
	kfree(kbuf);
	return err;
}

static int vdom_open(struct inode *inode, struct file *file)
{
	struct virtio_dom *vdom = g_vdom;
	struct vdom_client *client;
	unsigned long flags;

	if (!vdom)
		return -ENODEV;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return -ENOMEM;

	client->vdom = vdom;
	client->id = (u32)atomic_inc_return(&vdom->next_client_id);
	if (client->id == 0)
		client->id = (u32)atomic_inc_return(&vdom->next_client_id);
	spin_lock_init(&client->lock);
	INIT_LIST_HEAD(&client->rx_list);
	init_waitqueue_head(&client->rx_wq);

	spin_lock_irqsave(&vdom->rx_lock, flags);
	list_add_tail(&client->node, &vdom->clients);
	spin_unlock_irqrestore(&vdom->rx_lock, flags);

	file->private_data = client;
	return 0;
}

static int vdom_release(struct inode *inode, struct file *file)
{
	struct vdom_client *client = file->private_data;
	struct virtio_dom *vdom = client->vdom;
	struct vdom_rx_pkt *pkt, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&vdom->rx_lock, flags);
	list_del(&client->node);
	spin_unlock_irqrestore(&vdom->rx_lock, flags);

	spin_lock_irqsave(&client->lock, flags);
	list_for_each_entry_safe(pkt, tmp, &client->rx_list, node) {
		list_del(&pkt->node);
		kfree(pkt);
	}
	spin_unlock_irqrestore(&client->lock, flags);

	vdom_send_packet(vdom, client->id, VDOM_MSG_CLOSE, NULL, 0);
	kfree(client);
	return 0;
}

static bool vdom_client_has_rx(struct vdom_client *client)
{
	unsigned long flags;
	bool has;

	spin_lock_irqsave(&client->lock, flags);
	has = !list_empty(&client->rx_list);
	spin_unlock_irqrestore(&client->lock, flags);
	return has;
}

static ssize_t vdom_read(struct file *file, char __user *ubuf,
			 size_t count, loff_t *ppos)
{
	struct vdom_client *client = file->private_data;
	u8 sbuf[64];
	u8 *tmp = NULL;
	unsigned long flags;
	size_t n = 0;
	int err;

	if (count == 0)
		return 0;

	for (;;) {
		struct vdom_rx_pkt *pkt = NULL;

		spin_lock_irqsave(&client->lock, flags);
		if (!list_empty(&client->rx_list)) {
			pkt = list_first_entry(&client->rx_list,
					       struct vdom_rx_pkt, node);
			n = min(count, pkt->len - pkt->off);
		}
		spin_unlock_irqrestore(&client->lock, flags);

		if (pkt) {
			tmp = (n <= sizeof(sbuf)) ? sbuf : kmalloc(n, GFP_KERNEL);
			if (!tmp)
				return -ENOMEM;

			spin_lock_irqsave(&client->lock, flags);
			if (!list_empty(&client->rx_list)) {
				pkt = list_first_entry(&client->rx_list,
						       struct vdom_rx_pkt, node);
				n = min(n, pkt->len - pkt->off);
				memcpy(tmp, pkt->data + pkt->off, n);
				pkt->off += n;
				if (pkt->off >= pkt->len) {
					list_del(&pkt->node);
					client->rx_count--;
				} else {
					pkt = NULL; /* keep head for remaining bytes */
				}
			} else {
				n = 0;
				pkt = NULL;
			}
			spin_unlock_irqrestore(&client->lock, flags);

			kfree(pkt);
			if (n > 0)
				break;
			if (tmp != sbuf)
				kfree(tmp);
			tmp = NULL;
		}

		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;

		err = wait_event_interruptible(client->rx_wq,
					       vdom_client_has_rx(client));
		if (err)
			return err;
	}

	if (copy_to_user(ubuf, tmp, n)) {
		if (tmp != sbuf)
			kfree(tmp);
		return -EFAULT;
	}

	if (tmp != sbuf)
		kfree(tmp);
	return (ssize_t)n;
}

static ssize_t vdom_write(struct file *file, const char __user *ubuf,
			  size_t count, loff_t *ppos)
{
	struct vdom_client *client = file->private_data;
	struct virtio_dom *vdom = client->vdom;
	void *tmp;
	int err;

	if (count == 0)
		return 0;
	if (count > vdom->max_msg_bytes)
		return -EMSGSIZE;

	tmp = kmalloc(count, GFP_KERNEL);
	if (!tmp)
		return -ENOMEM;

	if (copy_from_user(tmp, ubuf, count)) {
		kfree(tmp);
		return -EFAULT;
	}

	err = vdom_send_packet(vdom, client->id, VDOM_MSG_DATA, tmp, count);
	kfree(tmp);
	if (err)
		return err;

	return (ssize_t)count;
}

static __poll_t vdom_poll(struct file *file, poll_table *wait)
{
	struct vdom_client *client = file->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(file, &client->rx_wq, wait);
	if (vdom_client_has_rx(client))
		mask |= EPOLLIN | EPOLLRDNORM;

	return mask;
}

static const struct file_operations vdom_fops = {
	.owner		= THIS_MODULE,
	.open		= vdom_open,
	.release	= vdom_release,
	.read		= vdom_read,
	.write		= vdom_write,
	.poll		= vdom_poll,
};

static int virtio_dom_probe(struct virtio_device *vdev)
{
	struct virtqueue_info vqs_info[] = {
		{ "rx", vdom_rx_done },
		{ "tx", vdom_tx_done },
	};
	struct virtqueue *vqs[2];
	struct virtio_dom *vdom;
	int err, i;

	vdom = kzalloc(sizeof(*vdom), GFP_KERNEL);
	if (!vdom)
		return -ENOMEM;

	vdom->vdev = vdev;
	vdev->priv = vdom;
	atomic_set(&vdom->next_client_id, 0);
	spin_lock_init(&vdom->rx_lock);
	INIT_LIST_HEAD(&vdom->clients);
	mutex_init(&vdom->tx_mutex);
	spin_lock_init(&vdom->tx_spinlock);
	init_waitqueue_head(&vdom->tx_wq);

	vdom->version = virtio_cread32(vdev, offsetof(struct virtio_dom_config, version));
	vdom->max_msg_bytes = virtio_cread32(vdev, offsetof(struct virtio_dom_config, max_msg_bytes));
	if (vdom->max_msg_bytes == 0 || vdom->max_msg_bytes > (256 * 1024))
		vdom->max_msg_bytes = VDOM_DEFAULT_MAX_MSG;

	err = virtio_find_vqs(vdev, 2, vqs, vqs_info, NULL);
	if (err)
		goto err_free;

	vdom->rx_vq = vqs[0];
	vdom->tx_vq = vqs[1];

	for (i = 0; i < VDOM_RX_BUFS; i++) {
		struct scatterlist sg;
		void *buf = kmalloc(VDOM_RX_BUF_SIZE, GFP_KERNEL);

		if (!buf) {
			err = -ENOMEM;
			goto err_vqs;
		}
		vdom->rx_bufs[i] = buf;
		sg_init_one(&sg, buf, VDOM_RX_BUF_SIZE);
		err = virtqueue_add_inbuf(vdom->rx_vq, &sg, 1, buf, GFP_KERNEL);
		if (err)
			goto err_vqs;
	}

	virtio_device_ready(vdev);
	virtqueue_kick(vdom->rx_vq);

	vdom->miscdev.minor = MISC_DYNAMIC_MINOR;
	vdom->miscdev.name = "dom0";
	vdom->miscdev.fops = &vdom_fops;
	vdom->miscdev.mode = 0666;

	g_vdom = vdom;
	err = misc_register(&vdom->miscdev);
	if (err) {
		g_vdom = NULL;
		goto err_vqs;
	}

	dev_info(&vdev->dev,
		 "registered /dev/dom0 (preact vdom bridge v%u, max %u bytes)\n",
		 vdom->version, vdom->max_msg_bytes);
	return 0;

err_vqs:
	virtio_reset_device(vdev);
	vdev->config->del_vqs(vdev);
	for (i = 0; i < VDOM_RX_BUFS; i++)
		kfree(vdom->rx_bufs[i]);
err_free:
	kfree(vdom);
	return err;
}

static void virtio_dom_remove(struct virtio_device *vdev)
{
	struct virtio_dom *vdom = vdev->priv;
	int i;

	misc_deregister(&vdom->miscdev);
	g_vdom = NULL;
	virtio_reset_device(vdev);
	vdev->config->del_vqs(vdev);
	for (i = 0; i < VDOM_RX_BUFS; i++)
		kfree(vdom->rx_bufs[i]);
	kfree(vdom);
}

static const struct virtio_device_id virtio_dom_id_table[] = {
	{ VIRTIO_ID_DOM, VIRTIO_DEV_ANY_ID },
	{ 0 },
};

static struct virtio_driver virtio_dom_driver = {
	.driver.name	= KBUILD_MODNAME,
	.id_table	= virtio_dom_id_table,
	.probe		= virtio_dom_probe,
	.remove		= virtio_dom_remove,
};

module_virtio_driver(virtio_dom_driver);
MODULE_DEVICE_TABLE(virtio, virtio_dom_id_table);
MODULE_DESCRIPTION("VirtIO Preact Virtual-DOM bridge (/dev/dom0)");
MODULE_LICENSE("GPL");

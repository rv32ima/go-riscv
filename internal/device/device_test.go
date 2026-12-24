package device

import (
	"bytes"
	"encoding/binary"
	"testing"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

func TestPLICClaimComplete(t *testing.T) {
	bus := riscv.NewBus(1 << 20)
	cpu := riscv.NewCPU(bus)
	plic := NewPLIC(cpu)

	// Enable IRQ 10 with priority 1 for S-mode context (ctx 1).
	plic.Store(10*4, 4, 1)
	plic.Store(0x2000+0x80*1, 4, 1<<10)
	plic.Store(0x200000+0x1000*1, 4, 0) // threshold 0

	plic.SetSource(10, true)
	// Claim on ctx 1
	id, _ := plic.Load(0x200000+0x1000*1+4, 4)
	if id != 10 {
		t.Fatalf("claimed irq = %d, want 10", id)
	}
	// Second claim before complete returns 0
	id2, _ := plic.Load(0x200000+0x1000*1+4, 4)
	if id2 != 0 {
		t.Fatalf("second claim = %d, want 0", id2)
	}
	// Complete while source still high -> claimable again
	plic.Store(0x200000+0x1000*1+4, 4, 10)
	id3, _ := plic.Load(0x200000+0x1000*1+4, 4)
	if id3 != 10 {
		t.Fatalf("re-claim = %d, want 10", id3)
	}
}

func TestUARTTxRx(t *testing.T) {
	var out bytes.Buffer
	var irqLevel bool
	u := NewUART16550(&out, func(high bool) { irqLevel = high })

	u.Store(0, 1, 'H')
	u.Store(0, 1, 'i')
	if out.String() != "Hi" {
		t.Fatalf("uart tx = %q, want Hi", out.String())
	}

	// Enable RX interrupt (IER bit 0)
	u.Store(1, 1, 0x01)
	if irqLevel {
		t.Fatalf("irq should be low with empty rx buffer")
	}
	u.PushInput([]byte("A"))
	if !irqLevel {
		t.Fatalf("irq should be high after PushInput")
	}
	lsr, _ := u.Load(5, 1)
	if (lsr & 0x01) == 0 {
		t.Fatalf("LSR DR bit not set")
	}
	ch, _ := u.Load(0, 1)
	if ch != 'A' {
		t.Fatalf("rx byte = %q, want 'A'", byte(ch))
	}
	if irqLevel {
		t.Fatalf("irq should drop after reading last rx byte")
	}
}

type memDisk []byte

func (m memDisk) ReadAt(p []byte, off int64) (int, error)  { return copy(p, m[off:]), nil }
func (m memDisk) WriteAt(p []byte, off int64) (int, error) { return copy(m[off:], p), nil }

func TestVirtIOBlkReadWrite(t *testing.T) {
	bus := riscv.NewBus(1 << 20)
	disk := make(memDisk, 4096)
	copy(disk[512:], []byte("hello virtio-blk!"))

	var irq bool
	blk := NewVirtIOBlk(disk, uint64(len(disk)), false)
	v := NewVirtIOMMIO(bus, blk, func(high bool) { irq = high })

	descAddr := riscv.RAMBase + 0x1000
	availAddr := riscv.RAMBase + 0x2000
	usedAddr := riscv.RAMBase + 0x3000
	hdrAddr := riscv.RAMBase + 0x4000
	dataAddr := riscv.RAMBase + 0x5000
	statusAddr := riscv.RAMBase + 0x6000

	// Configure queue 0
	v.Store(0x030, 4, 0)
	v.Store(0x038, 4, 8)
	v.Store(0x080, 4, descAddr&0xffff_ffff)
	v.Store(0x084, 4, descAddr>>32)
	v.Store(0x090, 4, availAddr&0xffff_ffff)
	v.Store(0x094, 4, availAddr>>32)
	v.Store(0x0a0, 4, usedAddr&0xffff_ffff)
	v.Store(0x0a4, 4, usedAddr>>32)
	v.Store(0x044, 4, 1) // QueueReady

	// Request header: READ sector 1
	hdr, _ := bus.RAMSlice(hdrAddr, 16)
	binary.LittleEndian.PutUint32(hdr[0:], virtioBlkTIn)
	binary.LittleEndian.PutUint64(hdr[8:], 1)

	// 3-descriptor chain: hdr -> data(512) -> status(1)
	putDesc := func(i uint64, addr uint64, length uint32, flags, next uint16) {
		d, _ := bus.RAMSlice(descAddr+i*16, 16)
		binary.LittleEndian.PutUint64(d[0:], addr)
		binary.LittleEndian.PutUint32(d[8:], length)
		binary.LittleEndian.PutUint16(d[12:], flags)
		binary.LittleEndian.PutUint16(d[14:], next)
	}
	putDesc(0, hdrAddr, 16, virtqDescFNext, 1)
	putDesc(1, dataAddr, 512, virtqDescFNext|virtqDescFWrite, 2)
	putDesc(2, statusAddr, 1, virtqDescFWrite, 0)

	bus.Store16(availAddr+4, 0) // ring[0] = head 0
	bus.Store16(availAddr+2, 1) // avail.idx = 1

	v.Store(0x050, 4, 0) // notify queue 0

	if !irq {
		t.Fatalf("expected IRQ after virtio-blk completion")
	}
	st, _ := bus.Load8(statusAddr)
	if st != 0 {
		t.Fatalf("blk status = %d, want 0", st)
	}
	got, _ := bus.RAMSlice(dataAddr, 17)
	if string(got) != "hello virtio-blk!" {
		t.Fatalf("read data = %q, want %q", string(got), "hello virtio-blk!")
	}
}

func TestVirtIOSndPCMStream(t *testing.T) {
	bus := riscv.NewBus(1 << 20)
	snd := NewVirtIOSnd()
	var irq bool
	v := NewVirtIOMMIO(bus, snd, func(high bool) { irq = high })

	// Verify config space: streams = 1 at offset 4.
	streams, _ := v.Load(0x104, 4)
	if streams != 1 {
		t.Fatalf("streams = %d, want 1", streams)
	}

	// Setup TX queue (q=2)
	descAddr := riscv.RAMBase + 0x1000
	availAddr := riscv.RAMBase + 0x2000
	usedAddr := riscv.RAMBase + 0x3000
	xferAddr := riscv.RAMBase + 0x4000
	statusAddr := riscv.RAMBase + 0x5000

	v.Store(0x030, 4, virtioSndVQTX)
	v.Store(0x038, 4, 8)
	v.Store(0x080, 4, descAddr&0xffff_ffff)
	v.Store(0x084, 4, descAddr>>32)
	v.Store(0x090, 4, availAddr&0xffff_ffff)
	v.Store(0x094, 4, availAddr>>32)
	v.Store(0x0a0, 4, usedAddr&0xffff_ffff)
	v.Store(0x0a4, 4, usedAddr>>32)
	v.Store(0x044, 4, 1)

	// Mark stream started directly and enqueue 8 bytes of PCM (4-byte xfer hdr + 8 bytes audio)
	snd.started = true
	xferBuf, _ := bus.RAMSlice(xferAddr, 12)
	binary.LittleEndian.PutUint32(xferBuf[0:4], 0)
	copy(xferBuf[4:12], []byte{1, 2, 3, 4, 5, 6, 7, 8})

	putDesc := func(i uint64, addr uint64, length uint32, flags, next uint16) {
		d, _ := bus.RAMSlice(descAddr+i*16, 16)
		binary.LittleEndian.PutUint64(d[0:], addr)
		binary.LittleEndian.PutUint32(d[8:], length)
		binary.LittleEndian.PutUint16(d[12:], flags)
		binary.LittleEndian.PutUint16(d[14:], next)
	}
	putDesc(0, xferAddr, 12, virtqDescFNext, 1)
	putDesc(1, statusAddr, 8, virtqDescFWrite, 0)
	bus.Store16(availAddr+4, 0)
	bus.Store16(availAddr+2, 1)
	v.Store(0x050, 4, virtioSndVQTX)

	out := make([]byte, 8)
	n, err := snd.Read(out)
	if err != nil || n != 8 {
		t.Fatalf("Read = (%d, %v), want (8, nil)", n, err)
	}
	for i := range 8 {
		if out[i] != byte(i+1) {
			t.Fatalf("out[%d]=%d, want %d", i, out[i], i+1)
		}
	}
	if !irq {
		t.Fatalf("expected IRQ after TX buffer drained")
	}
	st, _ := bus.Load32(statusAddr)
	if uint32(st) != virtioSndSOK {
		t.Fatalf("status = 0x%x, want 0x%x", st, virtioSndSOK)
	}
}

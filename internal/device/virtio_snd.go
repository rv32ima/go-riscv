package device

import (
	"encoding/binary"
	"sync"
	"time"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

const (
	virtioSndDeviceID uint32 = 25

	virtioSndVQControl = 0
	virtioSndVQEvent   = 1
	virtioSndVQTX      = 2
	virtioSndVQRX      = 3

	virtioSndRPCMInfo      uint32 = 0x0100
	virtioSndRPCMSetParams uint32 = 0x0101
	virtioSndRPCMPrepare   uint32 = 0x0102
	virtioSndRPCMRelease   uint32 = 0x0103
	virtioSndRPCMStart     uint32 = 0x0104
	virtioSndRPCMStop      uint32 = 0x0105

	virtioSndSOK      uint32 = 0x8000
	virtioSndSBadMsg  uint32 = 0x8001
	virtioSndSNotSupp uint32 = 0x8002

	virtioSndDOutput = 0

	virtioSndFmtS16    = 5 // 16-bit signed LE
	virtioSndRate44100 = 6 // 44100 Hz

	VirtIOSndSampleRate = 44100
	VirtIOSndBytesPerSec = VirtIOSndSampleRate * 4 // stereo S16_LE
)

type sndTXChunk struct {
	head       uint16
	statusAddr uint64
	data       []byte
	pos        int
}

type sndCompletedTX struct {
	head       uint16
	statusAddr uint64
	latency    uint32
}

// VirtIOSnd implements a VirtIO Sound (v1.2, DeviceID=25) playback device
// exposing 1 stereo 44100 Hz S16_LE output stream, implementing io.Reader
// for live host PCM playback (e.g. ebiten/v2/audio).
type VirtIOSnd struct {
	mu          sync.Mutex
	mmio        *VirtIOMMIO
	started     bool
	txQueue     []sndTXChunk
	queuedBytes int
	hasConsumer bool
	lastDrain   time.Time
}

func NewVirtIOSnd() *VirtIOSnd {
	return &VirtIOSnd{}
}

// SetHostConsumer marks whether a real host audio callback (Read) is draining PCM.
func (s *VirtIOSnd) SetHostConsumer(active bool) {
	s.mu.Lock()
	s.hasConsumer = active
	s.mu.Unlock()
}

func (s *VirtIOSnd) DeviceID() uint32        { return virtioSndDeviceID }
func (s *VirtIOSnd) Features() uint64        { return VirtIOFVersion1 }
func (s *VirtIOSnd) NumQueues() int          { return 4 }
func (s *VirtIOSnd) QueueMaxSize(int) uint32 { return 64 }

func (s *VirtIOSnd) OnReset() {
	s.mu.Lock()
	s.started = false
	s.txQueue = nil
	s.queuedBytes = 0
	s.mu.Unlock()
}

func (s *VirtIOSnd) ReadConfig(offset uint64, size int) uint64 {
	// struct virtio_snd_config { jacks=0, streams=1, chmaps=0, controls=0 }
	var cfg [16]byte
	binary.LittleEndian.PutUint32(cfg[0:4], 0)
	binary.LittleEndian.PutUint32(cfg[4:8], 1)
	binary.LittleEndian.PutUint32(cfg[8:12], 0)
	binary.LittleEndian.PutUint32(cfg[12:16], 0)
	if offset >= uint64(len(cfg)) {
		return 0
	}
	var out uint64
	for i := 0; i < size && int(offset)+i < len(cfg); i++ {
		out |= uint64(cfg[int(offset)+i]) << (8 * uint(i))
	}
	return out
}

func (s *VirtIOSnd) WriteConfig(offset uint64, size int, val uint64) {}

func (s *VirtIOSnd) OnQueueNotify(v *VirtIOMMIO, q int) {
	s.mu.Lock()
	s.mmio = v
	s.mu.Unlock()

	switch q {
	case virtioSndVQControl:
		s.handleControl(v)
	case virtioSndVQTX:
		s.handleTX(v)
	}
}

func readChainInput(bus *riscv.Bus, chain []VirtDesc) []byte {
	var total int
	for _, d := range chain {
		if (d.Flags & virtqDescFWrite) == 0 {
			total += int(d.Len)
		}
	}
	out := make([]byte, 0, total)
	for _, d := range chain {
		if (d.Flags & virtqDescFWrite) != 0 {
			continue
		}
		if buf, ok := bus.RAMSlice(d.Addr, uint64(d.Len)); ok {
			out = append(out, buf...)
		}
	}
	return out
}

func writeChainOutput(bus *riscv.Bus, chain []VirtDesc, data []byte) uint32 {
	var written uint32
	rem := data
	for _, d := range chain {
		if (d.Flags & virtqDescFWrite) == 0 {
			continue
		}
		if len(rem) == 0 {
			break
		}
		buf, ok := bus.RAMSlice(d.Addr, uint64(d.Len))
		if !ok {
			break
		}
		n := copy(buf, rem)
		rem = rem[n:]
		written += uint32(n)
	}
	return written
}

func (s *VirtIOSnd) handleControl(v *VirtIOMMIO) {
	bus := v.Bus()
	for {
		head, chain, ok := v.PopAvail(virtioSndVQControl)
		if !ok {
			return
		}
		req := readChainInput(bus, chain)
		if len(req) < 4 {
			var resp [4]byte
			binary.LittleEndian.PutUint32(resp[:], virtioSndSBadMsg)
			w := writeChainOutput(bus, chain, resp[:])
			v.PushUsed(virtioSndVQControl, head, w)
			continue
		}

		code := binary.LittleEndian.Uint32(req[0:4])
		switch code {
		case virtioSndRPCMInfo:
			if len(req) < 16 {
				var resp [4]byte
				binary.LittleEndian.PutUint32(resp[:], virtioSndSBadMsg)
				w := writeChainOutput(bus, chain, resp[:])
				v.PushUsed(virtioSndVQControl, head, w)
				continue
			}
			startID := binary.LittleEndian.Uint32(req[4:8])
			count := binary.LittleEndian.Uint32(req[8:12])
			if startID != 0 || count != 1 {
				var resp [4]byte
				binary.LittleEndian.PutUint32(resp[:], virtioSndSBadMsg)
				w := writeChainOutput(bus, chain, resp[:])
				v.PushUsed(virtioSndVQControl, head, w)
				continue
			}
			// 4-byte hdr + 32-byte virtio_snd_pcm_info
			var resp [36]byte
			binary.LittleEndian.PutUint32(resp[0:4], virtioSndSOK)
			binary.LittleEndian.PutUint32(resp[4:8], 0)                      // hda_fn_nid
			binary.LittleEndian.PutUint32(resp[8:12], 0)                     // features
			binary.LittleEndian.PutUint64(resp[12:20], 1<<virtioSndFmtS16)   // formats
			binary.LittleEndian.PutUint64(resp[20:28], 1<<virtioSndRate44100) // rates
			resp[28] = virtioSndDOutput                                      // direction
			resp[29] = 2                                                     // channels_min
			resp[30] = 2                                                     // channels_max
			w := writeChainOutput(bus, chain, resp[:])
			v.PushUsed(virtioSndVQControl, head, w)

		case virtioSndRPCMSetParams, virtioSndRPCMPrepare:
			var resp [4]byte
			binary.LittleEndian.PutUint32(resp[:], virtioSndSOK)
			w := writeChainOutput(bus, chain, resp[:])
			v.PushUsed(virtioSndVQControl, head, w)

		case virtioSndRPCMStart:
			s.mu.Lock()
			s.started = true
			s.lastDrain = time.Now()
			s.mu.Unlock()
			var resp [4]byte
			binary.LittleEndian.PutUint32(resp[:], virtioSndSOK)
			w := writeChainOutput(bus, chain, resp[:])
			v.PushUsed(virtioSndVQControl, head, w)

		case virtioSndRPCMStop:
			s.mu.Lock()
			s.started = false
			s.mu.Unlock()
			var resp [4]byte
			binary.LittleEndian.PutUint32(resp[:], virtioSndSOK)
			w := writeChainOutput(bus, chain, resp[:])
			v.PushUsed(virtioSndVQControl, head, w)

		case virtioSndRPCMRelease:
			// Complete all pending TX buffers immediately (required by Linux virtio-snd).
			s.mu.Lock()
			s.started = false
			pending := s.txQueue
			s.txQueue = nil
			s.queuedBytes = 0
			s.mu.Unlock()

			for _, ch := range pending {
				if ch.statusAddr != 0 {
					if sb, ok := bus.RAMSlice(ch.statusAddr, 8); ok {
						binary.LittleEndian.PutUint32(sb[0:4], virtioSndSOK)
						binary.LittleEndian.PutUint32(sb[4:8], 0)
					}
				}
				v.PushUsed(virtioSndVQTX, ch.head, 8)
			}

			var resp [4]byte
			binary.LittleEndian.PutUint32(resp[:], virtioSndSOK)
			w := writeChainOutput(bus, chain, resp[:])
			v.PushUsed(virtioSndVQControl, head, w)

		default:
			var resp [4]byte
			binary.LittleEndian.PutUint32(resp[:], virtioSndSNotSupp)
			w := writeChainOutput(bus, chain, resp[:])
			v.PushUsed(virtioSndVQControl, head, w)
		}
	}
}

func (s *VirtIOSnd) handleTX(v *VirtIOMMIO) {
	bus := v.Bus()
	for {
		head, chain, ok := v.PopAvail(virtioSndVQTX)
		if !ok {
			return
		}
		in := readChainInput(bus, chain)
		var statusAddr uint64
		for i := len(chain) - 1; i >= 0; i-- {
			if (chain[i].Flags & virtqDescFWrite) != 0 {
				statusAddr = chain[i].Addr
				break
			}
		}

		// Skip the 4-byte virtio_snd_pcm_xfer header.
		var pcm []byte
		if len(in) > 4 {
			pcm = in[4:]
		}
		if len(pcm) == 0 {
			if statusAddr != 0 {
				if sb, ok := bus.RAMSlice(statusAddr, 8); ok {
					binary.LittleEndian.PutUint32(sb[0:4], virtioSndSOK)
					binary.LittleEndian.PutUint32(sb[4:8], 0)
				}
			}
			v.PushUsed(virtioSndVQTX, head, 8)
			continue
		}

		s.mu.Lock()
		s.txQueue = append(s.txQueue, sndTXChunk{
			head:       head,
			statusAddr: statusAddr,
			data:       pcm,
		})
		s.queuedBytes += len(pcm)
		s.mu.Unlock()
	}
}

// Read implements io.Reader for host audio playback (44100 Hz stereo S16_LE).
// Always fills p completely (with silence if guest stream is idle) and completes
// guest TX virtqueue descriptors as soon as their audio bytes are consumed.
func (s *VirtIOSnd) Read(p []byte) (int, error) {
	var completed []sndCompletedTX
	var mmio *VirtIOMMIO

	s.mu.Lock()
	mmio = s.mmio
	written := 0
	if s.started {
		for written < len(p) && len(s.txQueue) > 0 {
			ch := &s.txQueue[0]
			n := copy(p[written:], ch.data[ch.pos:])
			ch.pos += n
			written += n
			s.queuedBytes -= n
			if ch.pos >= len(ch.data) {
				completed = append(completed, sndCompletedTX{
					head:       ch.head,
					statusAddr: ch.statusAddr,
					latency:    uint32(s.queuedBytes),
				})
				s.txQueue = s.txQueue[1:]
			}
		}
	}
	s.mu.Unlock()

	if written < len(p) {
		clear(p[written:])
	}

	if len(completed) > 0 && mmio != nil {
		s.completeTX(mmio, completed)
	}
	return len(p), nil
}

// TickHeadless drains queued PCM at realtime 44100 Hz when running without host audio.
func (s *VirtIOSnd) TickHeadless() {
	s.mu.Lock()
	if s.hasConsumer || !s.started || len(s.txQueue) == 0 {
		s.mu.Unlock()
		return
	}
	now := time.Now()
	if s.lastDrain.IsZero() {
		s.lastDrain = now
		s.mu.Unlock()
		return
	}
	elapsed := now.Sub(s.lastDrain)
	bytesDue := int(elapsed.Nanoseconds() * VirtIOSndBytesPerSec / 1_000_000_000)
	bytesDue &^= 3
	if bytesDue <= 0 {
		s.mu.Unlock()
		return
	}
	s.lastDrain = now
	mmio := s.mmio
	var completed []sndCompletedTX
	for bytesDue > 0 && len(s.txQueue) > 0 {
		ch := &s.txQueue[0]
		rem := len(ch.data) - ch.pos
		if bytesDue >= rem {
			bytesDue -= rem
			s.queuedBytes -= rem
			completed = append(completed, sndCompletedTX{
				head:       ch.head,
				statusAddr: ch.statusAddr,
				latency:    uint32(s.queuedBytes),
			})
			s.txQueue = s.txQueue[1:]
		} else {
			ch.pos += bytesDue
			s.queuedBytes -= bytesDue
			bytesDue = 0
		}
	}
	s.mu.Unlock()

	if len(completed) > 0 && mmio != nil {
		s.completeTX(mmio, completed)
	}
}

func (s *VirtIOSnd) completeTX(mmio *VirtIOMMIO, completed []sndCompletedTX) {
	mmio.WithLock(func() {
		bus := mmio.Bus()
		for _, c := range completed {
			if c.statusAddr != 0 {
				if sb, ok := bus.RAMSlice(c.statusAddr, 8); ok {
					binary.LittleEndian.PutUint32(sb[0:4], virtioSndSOK)
					binary.LittleEndian.PutUint32(sb[4:8], c.latency)
				}
			}
			mmio.PushUsed(virtioSndVQTX, c.head, 8)
		}
	})
}

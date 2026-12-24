package device

import (
	"encoding/binary"
)

const (
	virtioInputDeviceID uint32 = 18

	// VirtIO input config selectors
	virtioInputCfgUnset    byte = 0x00
	virtioInputCfgIDName   byte = 0x01
	virtioInputCfgIDSerial byte = 0x02
	virtioInputCfgIDDevIDs byte = 0x03
	virtioInputCfgPropBits byte = 0x10
	virtioInputCfgEvBits   byte = 0x11
	virtioInputCfgAbsInfo  byte = 0x12

	// Linux input event types & codes
	EvSyn uint16 = 0x00
	EvKey uint16 = 0x01
	EvAbs uint16 = 0x03

	SynReport uint16 = 0

	AbsX uint16 = 0x00
	AbsY uint16 = 0x01

	BtnLeft   uint16 = 0x110
	BtnRight  uint16 = 0x111
	BtnMiddle uint16 = 0x112
)

type absInfo struct {
	min  uint32
	max  uint32
	fuzz uint32
	flat uint32
	res  uint32
}

// VirtIOInput implements a VirtIO keyboard or absolute tablet input backend.
type VirtIOInput struct {
	name   string
	serial string
	evBits map[byte][]byte
	abs    map[byte]absInfo

	sel    byte
	subsel byte
}

func NewVirtIOKeyboard() *VirtIOInput {
	keyBits := make([]byte, 32) // keys 0..255
	for code := 1; code < 250; code++ {
		keyBits[code/8] |= 1 << (uint(code) % 8)
	}
	return &VirtIOInput{
		name:   "go-riscv keyboard",
		serial: "go-riscv-kbd0",
		evBits: map[byte][]byte{
			byte(EvKey): keyBits,
		},
		abs: map[byte]absInfo{},
	}
}

func NewVirtIOTablet() *VirtIOInput {
	keyBits := make([]byte, 64)
	for _, btn := range []uint16{BtnLeft, BtnRight, BtnMiddle} {
		keyBits[btn/8] |= 1 << (uint(btn) % 8)
	}
	absBits := make([]byte, 8)
	absBits[AbsX/8] |= 1 << (AbsX % 8)
	absBits[AbsY/8] |= 1 << (AbsY % 8)

	return &VirtIOInput{
		name:   "go-riscv tablet",
		serial: "go-riscv-tab0",
		evBits: map[byte][]byte{
			byte(EvKey): keyBits,
			byte(EvAbs): absBits,
		},
		abs: map[byte]absInfo{
			byte(AbsX): {min: 0, max: 32767},
			byte(AbsY): {min: 0, max: 32767},
		},
	}
}

func (in *VirtIOInput) DeviceID() uint32        { return virtioInputDeviceID }
func (in *VirtIOInput) Features() uint64        { return VirtIOFVersion1 }
func (in *VirtIOInput) NumQueues() int          { return 2 } // 0: eventq, 1: statusq
func (in *VirtIOInput) QueueMaxSize(int) uint32 { return 64 }
func (in *VirtIOInput) OnReset() {
	in.sel = 0
	in.subsel = 0
}

func (in *VirtIOInput) OnQueueNotify(v *VirtIOMMIO, q int) {
	// statusq (q=1): drain any LED status buffers from guest cleanly
	if q == 1 {
		for {
			head, _, ok := v.PopAvail(1)
			if !ok {
				return
			}
			v.PushUsed(1, head, 0)
		}
	}
}

func (in *VirtIOInput) configPayload() []byte {
	switch in.sel {
	case virtioInputCfgIDName:
		return []byte(in.name)
	case virtioInputCfgIDSerial:
		return []byte(in.serial)
	case virtioInputCfgIDDevIDs:
		var b [8]byte
		binary.LittleEndian.PutUint16(b[0:], 0x06) // BUS_VIRTUAL
		binary.LittleEndian.PutUint16(b[2:], 0x0627)
		binary.LittleEndian.PutUint16(b[4:], 0x0001)
		binary.LittleEndian.PutUint16(b[6:], 0x0001)
		return b[:]
	case virtioInputCfgEvBits:
		return in.evBits[in.subsel]
	case virtioInputCfgAbsInfo:
		info, ok := in.abs[in.subsel]
		if !ok {
			return nil
		}
		var b [20]byte
		binary.LittleEndian.PutUint32(b[0:], info.min)
		binary.LittleEndian.PutUint32(b[4:], info.max)
		binary.LittleEndian.PutUint32(b[8:], info.fuzz)
		binary.LittleEndian.PutUint32(b[12:], info.flat)
		binary.LittleEndian.PutUint32(b[16:], info.res)
		return b[:]
	default:
		return nil
	}
}

func (in *VirtIOInput) ReadConfig(offset uint64, size int) uint64 {
	var cfg [136]byte
	cfg[0] = in.sel
	cfg[1] = in.subsel
	payload := in.configPayload()
	if len(payload) > 128 {
		payload = payload[:128]
	}
	cfg[2] = byte(len(payload))
	copy(cfg[8:], payload)

	if offset >= uint64(len(cfg)) {
		return 0
	}
	var out uint64
	for i := 0; i < size && int(offset)+i < len(cfg); i++ {
		out |= uint64(cfg[int(offset)+i]) << (8 * uint(i))
	}
	return out
}

func (in *VirtIOInput) WriteConfig(offset uint64, size int, val uint64) {
	for i := 0; i < size; i++ {
		b := byte(val >> (8 * uint(i)))
		switch offset + uint64(i) {
		case 0:
			in.sel = b
		case 1:
			in.subsel = b
		}
	}
}

// PushInputEvent injects a Linux input event into a VirtIOMMIO wrapping VirtIOInput.
func PushInputEvent(v *VirtIOMMIO, evType, code uint16, value uint32) bool {
	var pushed bool
	v.WithLock(func() {
		head, chain, ok := v.PopAvail(0)
		if !ok || len(chain) == 0 || chain[0].Len < 8 {
			return
		}
		buf, ok := v.Bus().RAMSlice(chain[0].Addr, 8)
		if !ok {
			return
		}
		binary.LittleEndian.PutUint16(buf[0:2], evType)
		binary.LittleEndian.PutUint16(buf[2:4], code)
		binary.LittleEndian.PutUint32(buf[4:8], value)
		v.PushUsed(0, head, 8)
		pushed = true
	})
	return pushed
}

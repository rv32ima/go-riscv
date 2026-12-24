package machine

import (
	"bytes"
	"crypto/rand"
	"encoding/binary"
)

const (
	fdtMagic     uint32 = 0xd00dfeed
	fdtBeginNode uint32 = 1
	fdtEndNode   uint32 = 2
	fdtProp      uint32 = 3
	fdtEnd       uint32 = 9
)

// FDTBuilder builds a v17 Flattened Device Tree (DTB) binary in pure Go.
type FDTBuilder struct {
	structBuf  bytes.Buffer
	stringsBuf bytes.Buffer
	stringOffs map[string]uint32
}

func NewFDTBuilder() *FDTBuilder {
	return &FDTBuilder{
		stringOffs: make(map[string]uint32),
	}
}

func (b *FDTBuilder) putU32(v uint32) {
	var tmp [4]byte
	binary.BigEndian.PutUint32(tmp[:], v)
	b.structBuf.Write(tmp[:])
}

func (b *FDTBuilder) pad4() {
	for b.structBuf.Len()%4 != 0 {
		b.structBuf.WriteByte(0)
	}
}

func (b *FDTBuilder) addString(s string) uint32 {
	if off, ok := b.stringOffs[s]; ok {
		return off
	}
	off := uint32(b.stringsBuf.Len())
	b.stringsBuf.WriteString(s)
	b.stringsBuf.WriteByte(0)
	b.stringOffs[s] = off
	return off
}

func (b *FDTBuilder) BeginNode(name string) {
	b.putU32(fdtBeginNode)
	b.structBuf.WriteString(name)
	b.structBuf.WriteByte(0)
	b.pad4()
}

func (b *FDTBuilder) EndNode() {
	b.putU32(fdtEndNode)
}

func (b *FDTBuilder) PropBytes(name string, val []byte) {
	nameOff := b.addString(name)
	b.putU32(fdtProp)
	b.putU32(uint32(len(val)))
	b.putU32(nameOff)
	b.structBuf.Write(val)
	b.pad4()
}

func (b *FDTBuilder) PropEmpty(name string) {
	b.PropBytes(name, nil)
}

func (b *FDTBuilder) PropString(name, val string) {
	buf := append([]byte(val), 0)
	b.PropBytes(name, buf)
}

func (b *FDTBuilder) PropStringList(name string, vals ...string) {
	var buf bytes.Buffer
	for _, s := range vals {
		buf.WriteString(s)
		buf.WriteByte(0)
	}
	b.PropBytes(name, buf.Bytes())
}

func (b *FDTBuilder) PropU32(name string, vals ...uint32) {
	buf := make([]byte, 4*len(vals))
	for i, v := range vals {
		binary.BigEndian.PutUint32(buf[4*i:], v)
	}
	b.PropBytes(name, buf)
}

func (b *FDTBuilder) PropU64(name string, vals ...uint64) {
	buf := make([]byte, 8*len(vals))
	for i, v := range vals {
		binary.BigEndian.PutUint64(buf[8*i:], v)
	}
	b.PropBytes(name, buf)
}

func (b *FDTBuilder) Build() []byte {
	b.putU32(fdtEnd)

	const headerSize = 40
	const rsvMapOff = 48 // 8-byte aligned
	const rsvMapSize = 16
	structOff := uint32(rsvMapOff + rsvMapSize)
	structBytes := b.structBuf.Bytes()
	stringsOff := structOff + uint32(len(structBytes))
	stringsBytes := b.stringsBuf.Bytes()
	totalSize := stringsOff + uint32(len(stringsBytes))

	out := make([]byte, totalSize)
	binary.BigEndian.PutUint32(out[0:], fdtMagic)
	binary.BigEndian.PutUint32(out[4:], totalSize)
	binary.BigEndian.PutUint32(out[8:], structOff)
	binary.BigEndian.PutUint32(out[12:], stringsOff)
	binary.BigEndian.PutUint32(out[16:], rsvMapOff)
	binary.BigEndian.PutUint32(out[20:], 17) // version
	binary.BigEndian.PutUint32(out[24:], 16) // last_comp_version
	binary.BigEndian.PutUint32(out[28:], 0)  // boot_cpuid_phys
	binary.BigEndian.PutUint32(out[32:], uint32(len(stringsBytes)))
	binary.BigEndian.PutUint32(out[36:], uint32(len(structBytes)))

	copy(out[structOff:], structBytes)
	copy(out[stringsOff:], stringsBytes)
	return out
}

// DTBConfig describes the virtual machine hardware exposed in the generated DTB.
type DTBConfig struct {
	RAMBase     uint64
	RAMSize     uint64
	BootArgs    string
	InitrdStart uint64
	InitrdEnd   uint64

	// Optional simple-framebuffer region (reserved at FBAddr in RAM).
	FBAddr   uint64
	FBWidth  uint32
	FBHeight uint32
	FBStride uint32

	// Optional second NS16550A UART at 0x1000_0100 (IRQ 11) for host DOM/shader bridge.
	EnableDOMBridge bool

	// VirtIO MMIO slots (each at Base with IRQ).
	VirtIOSlots []VirtIOSlotDesc
}

type VirtIOSlotDesc struct {
	Base uint64
	Size uint64
	IRQ  uint32
}

// BuildVirtDTB generates a QEMU-virt-compatible Flattened Device Tree for RV64GC Linux.
func BuildVirtDTB(cfg DTBConfig) []byte {
	const (
		phandleCPUIntc uint32 = 1
		phandlePLIC    uint32 = 2
		phandleSyscon  uint32 = 3
	)

	f := NewFDTBuilder()
	f.BeginNode("")
	f.PropU32("#address-cells", 2)
	f.PropU32("#size-cells", 2)
	f.PropString("compatible", "riscv-virtio")
	f.PropString("model", "go-riscv,rv64gc")

	// /chosen
	f.BeginNode("chosen")
	if cfg.BootArgs != "" {
		f.PropString("bootargs", cfg.BootArgs)
	}
	var rngSeed [32]byte
	if _, err := rand.Read(rngSeed[:]); err == nil {
		f.PropBytes("rng-seed", rngSeed[:])
	}
	f.PropString("stdout-path", "/soc/serial@10000000")
	if cfg.InitrdEnd > cfg.InitrdStart {
		f.PropU64("linux,initrd-start", cfg.InitrdStart)
		f.PropU64("linux,initrd-end", cfg.InitrdEnd)
	}
	if cfg.FBWidth > 0 && cfg.FBHeight > 0 {
		f.PropU32("#address-cells", 2)
		f.PropU32("#size-cells", 2)
		f.PropEmpty("ranges")
		fbSize := uint64(cfg.FBStride) * uint64(cfg.FBHeight)
		f.BeginNode("framebuffer@" + hexAddr(cfg.FBAddr))
		f.PropString("compatible", "simple-framebuffer")
		f.PropU64("reg", cfg.FBAddr, fbSize)
		f.PropU32("width", cfg.FBWidth)
		f.PropU32("height", cfg.FBHeight)
		f.PropU32("stride", cfg.FBStride)
		f.PropString("format", "x8r8g8b8")
		f.EndNode()
	}
	f.EndNode()

	// /memory
	f.BeginNode("memory@80000000")
	f.PropString("device_type", "memory")
	f.PropU64("reg", cfg.RAMBase, cfg.RAMSize)
	f.EndNode()

	// /reserved-memory for framebuffer
	if cfg.FBWidth > 0 && cfg.FBHeight > 0 {
		fbSize := (uint64(cfg.FBStride)*uint64(cfg.FBHeight) + 0xfff) &^ 0xfff
		f.BeginNode("reserved-memory")
		f.PropU32("#address-cells", 2)
		f.PropU32("#size-cells", 2)
		f.PropEmpty("ranges")
		f.BeginNode("framebuffer@reserved")
		f.PropU64("reg", cfg.FBAddr, fbSize)
		f.PropEmpty("no-map")
		f.EndNode()
		f.EndNode()
	}

	// /cpus
	f.BeginNode("cpus")
	f.PropU32("#address-cells", 1)
	f.PropU32("#size-cells", 0)
	f.PropU32("timebase-frequency", 10_000_000)

	f.BeginNode("cpu@0")
	f.PropString("device_type", "cpu")
	f.PropU32("reg", 0)
	f.PropString("status", "okay")
	f.PropString("compatible", "riscv")
	f.PropString("riscv,isa", "rv64imafdc_zicsr_zifencei_sstc")
	f.PropStringList("riscv,isa-extensions", "i", "m", "a", "f", "d", "c", "zicsr", "zifencei", "sstc")
	f.PropString("mmu-type", "riscv,sv39")
	f.PropU32("clock-frequency", 100_000_000)

	f.BeginNode("interrupt-controller")
	f.PropU32("#interrupt-cells", 1)
	f.PropEmpty("interrupt-controller")
	f.PropString("compatible", "riscv,cpu-intc")
	f.PropU32("phandle", phandleCPUIntc)
	f.EndNode()

	f.EndNode() // cpu@0
	f.EndNode() // cpus

	// /soc
	f.BeginNode("soc")
	f.PropU32("#address-cells", 2)
	f.PropU32("#size-cells", 2)
	f.PropString("compatible", "simple-bus")
	f.PropEmpty("ranges")

	// SiFive test syscon (poweroff/reboot)
	f.BeginNode("test@100000")
	f.PropStringList("compatible", "sifive,test1", "sifive,test0", "syscon")
	f.PropU64("reg", 0x0010_0000, 0x1000)
	f.PropU32("phandle", phandleSyscon)
	f.EndNode()

	f.BeginNode("poweroff")
	f.PropString("compatible", "syscon-poweroff")
	f.PropU32("regmap", phandleSyscon)
	f.PropU32("offset", 0)
	f.PropU32("value", 0x5555)
	f.EndNode()

	f.BeginNode("reboot")
	f.PropString("compatible", "syscon-reboot")
	f.PropU32("regmap", phandleSyscon)
	f.PropU32("offset", 0)
	f.PropU32("value", 0x7777)
	f.EndNode()

	// CLINT
	f.BeginNode("clint@2000000")
	f.PropStringList("compatible", "sifive,clint0", "riscv,clint0")
	f.PropU64("reg", 0x0200_0000, 0x10000)
	f.PropU32("interrupts-extended", phandleCPUIntc, 3, phandleCPUIntc, 7)
	f.EndNode()

	// PLIC
	f.BeginNode("plic@c000000")
	f.PropStringList("compatible", "sifive,plic-1.0.0", "riscv,plic0")
	f.PropU32("#interrupt-cells", 1)
	f.PropU32("#address-cells", 0)
	f.PropEmpty("interrupt-controller")
	f.PropU64("reg", 0x0c00_0000, 0x40_0000)
	f.PropU32("riscv,ndev", 63)
	f.PropU32("interrupts-extended", phandleCPUIntc, 11, phandleCPUIntc, 9)
	f.PropU32("phandle", phandlePLIC)
	f.EndNode()

	// NS16550A UART0 (console)
	f.BeginNode("serial@10000000")
	f.PropString("compatible", "ns16550a")
	f.PropU64("reg", 0x1000_0000, 0x100)
	f.PropU32("clock-frequency", 3_686_400)
	f.PropU32("interrupt-parent", phandlePLIC)
	f.PropU32("interrupts", 10)
	f.EndNode()

	// Optional NS16550A UART1 (host DOM/shader bridge -> /dev/ttyS1)
	if cfg.EnableDOMBridge {
		f.BeginNode("serial@10000100")
		f.PropString("compatible", "ns16550a")
		f.PropU64("reg", 0x1000_0100, 0x100)
		f.PropU32("clock-frequency", 3_686_400)
		f.PropU32("interrupt-parent", phandlePLIC)
		f.PropU32("interrupts", 11)
		f.EndNode()
	}

	// VirtIO MMIO devices
	for _, slot := range cfg.VirtIOSlots {
		f.BeginNode("virtio_mmio@" + hexAddr(slot.Base))
		f.PropString("compatible", "virtio,mmio")
		f.PropU64("reg", slot.Base, slot.Size)
		f.PropU32("interrupt-parent", phandlePLIC)
		f.PropU32("interrupts", slot.IRQ)
		f.EndNode()
	}

	f.EndNode() // soc
	f.EndNode() // root

	return f.Build()
}

func hexAddr(v uint64) string {
	const digits = "0123456789abcdef"
	var buf [16]byte
	i := len(buf)
	if v == 0 {
		return "0"
	}
	for v > 0 {
		i--
		buf[i] = digits[v&0xf]
		v >>= 4
	}
	return string(buf[i:])
}

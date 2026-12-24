package machine

import (
	"context"
	"encoding/binary"
	"fmt"
	"io"
	"os"
	"time"

	"github.com/rv32ima/go-riscv/internal/device"
	"github.com/rv32ima/go-riscv/internal/riscv"
)

const (
	// Standard QEMU virt layout inside RAM:
	// 0x8000_0000: OpenSBI fw_dynamic.bin
	// 0x8020_0000: Linux kernel Image
	// 0x8400_0000: Initramfs (optional)
	// Near top of RAM: fw_dynamic_info struct + DTB + optional simplefb
	OpenSBIAddr uint64 = 0x8000_0000
	KernelAddr  uint64 = 0x8020_0000
	InitrdAddr  uint64 = 0x8400_0000

	fwDynamicInfoMagic   uint64 = 0x4942534f // "OSBI"
	fwDynamicInfoVersion uint64 = 2
	fwDynamicNextModeS   uint64 = 1
)

// Config defines what images and hardware a Machine boots with.
type Config struct {
	RAMSize         uint64
	OpenSBIPath     string
	KernelPath      string
	InitrdPath      string
	OpenSBIBytes    []byte
	KernelBytes     []byte
	InitrdBytes     []byte
	DiskPath        string
	DiskRO          bool
	BootArgs        string
	SerialOut       io.Writer
	EnableDOMBridge bool
	DOMBridgeOut    io.Writer
	DOMFS           *device.DOMFS
	EnableVirtIODOM bool
	VirtIODOMTX     func(clientID uint32, msgType uint32, payload []byte)
	EnableNet       bool
	NetTX           func([]byte)
	FBWidth         uint32
	FBHeight        uint32
	EnableInput     bool
	EnableSound     bool
}

// Machine ties together an RV64GC CPU, Bus, and QEMU-virt-compatible peripherals.
type Machine struct {
	Bus     *riscv.Bus
	CPU     *riscv.CPU
	Syscon  *device.Syscon
	CLINT   *device.CLINT
	PLIC    *device.PLIC
	UART    *device.UART16550
	DOMUART *device.UART16550

	Disk     *device.VirtIOMMIO
	Keyboard *device.VirtIOMMIO
	Tablet   *device.VirtIOMMIO
	Sound    *device.VirtIOSnd
	DOMFS    *device.DOMFS
	VirtIODOM *device.VirtIODOM
	Net      *device.VirtIONet
	diskFile *os.File

	FBAddr   uint64
	FBWidth  uint32
	FBHeight uint32
	FBStride uint32
}

func New(cfg Config) (*Machine, error) {
	if cfg.RAMSize == 0 {
		cfg.RAMSize = 512 << 20
	}
	if cfg.BootArgs == "" {
		cfg.BootArgs = "console=ttyS0 earlycon=sbi"
	}

	bus := riscv.NewBus(cfg.RAMSize)
	cpu := riscv.NewCPU(bus)

	syscon := &device.Syscon{}
	clint := device.NewCLINT()
	plic := device.NewPLIC(cpu)
	uart := device.NewUART16550(cfg.SerialOut, func(high bool) {
		plic.SetSource(device.UARTIRQ, high)
	})

	cpu.TimeFn = clint.Time

	bus.AddDevice("syscon", device.SysconBase, device.SysconSize, syscon)
	bus.AddDevice("clint", device.CLINTBase, device.CLINTSize, clint)
	bus.AddDevice("plic", device.PLICBase, device.PLICSize, plic)
	bus.AddDevice("uart0", device.UARTBase, device.UARTSize, uart)

	var domUART *device.UART16550
	if cfg.EnableDOMBridge {
		domUART = device.NewUART16550(cfg.DOMBridgeOut, func(high bool) {
			plic.SetSource(11, high)
		})
		bus.AddDevice("uart1", device.UARTBase+0x100, device.UARTSize, domUART)
	}

	m := &Machine{
		Bus:     bus,
		CPU:     cpu,
		Syscon:  syscon,
		CLINT:   clint,
		PLIC:    plic,
		UART:    uart,
		DOMUART: domUART,
	}

	var virtioSlots []VirtIOSlotDesc
	nextSlot := uint64(0)
	addVirtIO := func(name string, backend device.VirtIOBackend) *device.VirtIOMMIO {
		base := device.VirtIOMMIOBase + nextSlot*device.VirtIOMMIOStride
		irq := uint32(1 + nextSlot)
		nextSlot++
		dev := device.NewVirtIOMMIO(bus, backend, func(high bool) {
			plic.SetSource(irq, high)
		})
		bus.AddDevice(name, base, device.VirtIOMMIOSize, dev)
		virtioSlots = append(virtioSlots, VirtIOSlotDesc{
			Base: base,
			Size: device.VirtIOMMIOSize,
			IRQ:  irq,
		})
		return dev
	}

	if cfg.DiskPath != "" {
		flags := os.O_RDWR
		if cfg.DiskRO {
			flags = os.O_RDONLY
		}
		f, err := os.OpenFile(cfg.DiskPath, flags, 0)
		if err != nil {
			return nil, fmt.Errorf("open disk: %w", err)
		}
		st, err := f.Stat()
		if err != nil {
			f.Close()
			return nil, fmt.Errorf("stat disk: %w", err)
		}
		m.diskFile = f
		m.Disk = addVirtIO("virtio-blk", device.NewVirtIOBlk(f, uint64(st.Size()), cfg.DiskRO))
	}

	if cfg.EnableInput {
		m.Keyboard = addVirtIO("virtio-kbd", device.NewVirtIOKeyboard())
		m.Tablet = addVirtIO("virtio-tablet", device.NewVirtIOTablet())
	}

	if cfg.EnableSound {
		m.Sound = device.NewVirtIOSnd()
		addVirtIO("virtio-snd", m.Sound)
	}

	if cfg.DOMFS != nil {
		m.DOMFS = cfg.DOMFS
		addVirtIO("virtio-fs", device.NewVirtIOFS("dom", cfg.DOMFS))
	}

	if cfg.EnableVirtIODOM {
		m.VirtIODOM = device.NewVirtIODOM(cfg.VirtIODOMTX)
		mmio := addVirtIO("virtio-dom", m.VirtIODOM)
		m.VirtIODOM.Attach(mmio)
	}

	if cfg.EnableNet {
		m.Net = device.NewVirtIONet([6]byte{}, cfg.NetTX)
		mmio := addVirtIO("virtio-net", m.Net)
		m.Net.Attach(mmio)
	}

	// Load OpenSBI firmware
	if len(cfg.OpenSBIBytes) > 0 {
		if err := loadBytesIntoRAM(bus, cfg.OpenSBIBytes, OpenSBIAddr); err != nil {
			return nil, fmt.Errorf("load opensbi bytes: %w", err)
		}
	} else if cfg.OpenSBIPath != "" {
		if _, err := loadFileIntoRAM(bus, cfg.OpenSBIPath, OpenSBIAddr); err != nil {
			return nil, fmt.Errorf("load opensbi: %w", err)
		}
	}

	// Load Linux kernel Image
	if len(cfg.KernelBytes) > 0 {
		if err := loadBytesIntoRAM(bus, cfg.KernelBytes, KernelAddr); err != nil {
			return nil, fmt.Errorf("load kernel bytes: %w", err)
		}
	} else if cfg.KernelPath != "" {
		if _, err := loadFileIntoRAM(bus, cfg.KernelPath, KernelAddr); err != nil {
			return nil, fmt.Errorf("load kernel: %w", err)
		}
	}

	// Load optional initramfs
	var initrdStart, initrdEnd uint64
	if len(cfg.InitrdBytes) > 0 {
		if err := loadBytesIntoRAM(bus, cfg.InitrdBytes, InitrdAddr); err != nil {
			return nil, fmt.Errorf("load initrd bytes: %w", err)
		}
		initrdStart = InitrdAddr
		initrdEnd = InitrdAddr + uint64(len(cfg.InitrdBytes))
	} else if cfg.InitrdPath != "" {
		n, err := loadFileIntoRAM(bus, cfg.InitrdPath, InitrdAddr)
		if err != nil {
			return nil, fmt.Errorf("load initrd: %w", err)
		}
		initrdStart = InitrdAddr
		initrdEnd = InitrdAddr + uint64(n)
	}

	// Reserve top of RAM for optional framebuffer + DTB + fw_dynamic_info
	top := riscv.RAMBase + cfg.RAMSize
	if cfg.FBWidth > 0 && cfg.FBHeight > 0 {
		m.FBWidth = cfg.FBWidth
		m.FBHeight = cfg.FBHeight
		m.FBStride = cfg.FBWidth * 4
		fbSize := (uint64(m.FBStride)*uint64(m.FBHeight) + 0xfff) &^ 0xfff
		top = (top - fbSize) &^ 0xfff
		m.FBAddr = top
	}

	dtbBytes := BuildVirtDTB(DTBConfig{
		RAMBase:         riscv.RAMBase,
		RAMSize:         cfg.RAMSize,
		BootArgs:        cfg.BootArgs,
		InitrdStart:     initrdStart,
		InitrdEnd:       initrdEnd,
		FBAddr:          m.FBAddr,
		FBWidth:         m.FBWidth,
		FBHeight:        m.FBHeight,
		FBStride:        m.FBStride,
		EnableDOMBridge: cfg.EnableDOMBridge,
		VirtIOSlots:     virtioSlots,
	})

	dtbSize := (uint64(len(dtbBytes)) + 0xfff) &^ 0xfff
	dtbAddr := (top - dtbSize - 0x1000) &^ 0xfff
	dst, ok := bus.RAMSlice(dtbAddr, uint64(len(dtbBytes)))
	if !ok {
		return nil, fmt.Errorf("DTB does not fit in RAM")
	}
	copy(dst, dtbBytes)

	// Write OpenSBI fw_dynamic_info struct right after DTB
	dynAddr := dtbAddr + dtbSize
	dynSlice, ok := bus.RAMSlice(dynAddr, 48)
	if !ok {
		return nil, fmt.Errorf("fw_dynamic_info does not fit in RAM")
	}
	binary.LittleEndian.PutUint64(dynSlice[0:], fwDynamicInfoMagic)
	binary.LittleEndian.PutUint64(dynSlice[8:], fwDynamicInfoVersion)
	binary.LittleEndian.PutUint64(dynSlice[16:], KernelAddr)
	binary.LittleEndian.PutUint64(dynSlice[24:], fwDynamicNextModeS)
	binary.LittleEndian.PutUint64(dynSlice[32:], 0) // options
	binary.LittleEndian.PutUint64(dynSlice[40:], 0) // boot_hart

	// Entry registers for OpenSBI fw_dynamic:
	// a0 = hartid (0), a1 = dtbAddr, a2 = fw_dynamic_info addr
	cpu.PC = OpenSBIAddr
	cpu.X[10] = 0
	cpu.X[11] = dtbAddr
	cpu.X[12] = dynAddr

	return m, nil
}

// Close releases host resources such as an open disk image.
func (m *Machine) Close() error {
	if m.diskFile != nil {
		return m.diskFile.Close()
	}
	return nil
}

// Framebuffer returns the raw XRGB8888 guest framebuffer byte slice, if enabled.
func (m *Machine) Framebuffer() []byte {
	if m.FBAddr == 0 {
		return nil
	}
	s, _ := m.Bus.RAMSlice(m.FBAddr, uint64(m.FBStride)*uint64(m.FBHeight))
	return s
}

// Run executes the machine until syscon poweroff or ctx cancellation.
func (m *Machine) Run(ctx context.Context) error {
	for {
		if ctx.Err() != nil {
			return ctx.Err()
		}
		m.CLINT.Update(m.CPU)
		if m.Sound != nil {
			m.Sound.TickHeadless()
		}
		_, res := m.CPU.Run(4096)
		if m.Syscon.Poweroff {
			return nil
		}
		if res == riscv.StepWFI {
			time.Sleep(250 * time.Microsecond)
		}
	}
}

func loadBytesIntoRAM(bus *riscv.Bus, data []byte, addr uint64) error {
	dst, ok := bus.RAMSlice(addr, uint64(len(data)))
	if !ok {
		return fmt.Errorf("buffer (%d bytes) at 0x%x exceeds RAM", len(data), addr)
	}
	copy(dst, data)
	return nil
}

func loadFileIntoRAM(bus *riscv.Bus, path string, addr uint64) (int, error) {
	data, err := os.ReadFile(path)
	if err != nil {
		return 0, err
	}
	dst, ok := bus.RAMSlice(addr, uint64(len(data)))
	if !ok {
		return 0, fmt.Errorf("file %s (%d bytes) at 0x%x exceeds RAM", path, len(data), addr)
	}
	copy(dst, data)
	return len(data), nil
}

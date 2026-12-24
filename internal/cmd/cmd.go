package cmd

import (
	"context"
	"flag"
	"fmt"
	"os"
	"os/signal"
	"syscall"

	"github.com/rv32ima/go-riscv/internal/display"
	"github.com/rv32ima/go-riscv/internal/machine"
	"github.com/rv32ima/go-riscv/internal/riscv"
)

func Execute() error {
	fs := flag.NewFlagSet("riscv", flag.ContinueOnError)
	ramMB := fs.Uint64("ram", 512, "RAM size in MiB")
	elfPath := fs.String("elf", "", "RISC-V ELF binary to load and execute")
	biosPath := fs.String("bios", "", "OpenSBI fw_dynamic.bin path")
	kernelPath := fs.String("kernel", "", "Linux kernel Image path")
	initrdPath := fs.String("initrd", "", "Optional initramfs path")
	diskPath := fs.String("disk", "", "Optional VirtIO block disk image path")
	diskRO := fs.Bool("disk-ro", false, "Mount VirtIO block disk read-only")
	fbWidth := fs.Uint("fb-width", 0, "Optional simplefb width (e.g. 800)")
	fbHeight := fs.Uint("fb-height", 0, "Optional simplefb height (e.g. 600)")
	gui := fs.Bool("gui", false, "Open a native GUI window (defaults to 800x600 with VirtIO keyboard+tablet+sound)")
	screenshotPath := fs.String("screenshot", "", "Save framebuffer PNG to this path on exit")
	enableInput := fs.Bool("input", false, "Attach VirtIO keyboard and tablet devices")
	enableSound := fs.Bool("sound", false, "Attach VirtIO sound device")
	cmdline := fs.String("cmdline", "console=ttyS0 earlycon=sbi", "Linux kernel command line")
	maxSteps := fs.Uint64("max-steps", 10_000_000, "maximum instructions for -elf mode (0 = unlimited)")

	if err := fs.Parse(os.Args[1:]); err != nil {
		return err
	}

	if *elfPath != "" {
		return runELF(*elfPath, *ramMB<<20, *maxSteps)
	}
	if *biosPath == "" || *kernelPath == "" {
		fs.Usage()
		return fmt.Errorf("specify either -elf or both -bios and -kernel")
	}

	if *gui {
		if *fbWidth == 0 {
			*fbWidth = 800
		}
		if *fbHeight == 0 {
			*fbHeight = 600
		}
		*enableInput = true
		*enableSound = true
	}

	m, err := machine.New(machine.Config{
		RAMSize:     *ramMB << 20,
		OpenSBIPath: *biosPath,
		KernelPath:  *kernelPath,
		InitrdPath:  *initrdPath,
		DiskPath:    *diskPath,
		DiskRO:      *diskRO,
		BootArgs:    *cmdline,
		SerialOut:   os.Stdout,
		FBWidth:     uint32(*fbWidth),
		FBHeight:    uint32(*fbHeight),
		EnableInput: *enableInput,
		EnableSound: *enableSound,
	})
	if err != nil {
		return err
	}
	defer m.Close()

	ctx, cancel := signal.NotifyContext(context.Background(), os.Interrupt, syscall.SIGTERM)
	defer cancel()

	// Forward stdin into UART RX FIFO in background.
	go func() {
		var buf [64]byte
		for {
			n, err := os.Stdin.Read(buf[:])
			if n > 0 {
				m.UART.PushInput(buf[:n])
			}
			if err != nil {
				return
			}
		}
	}()

	if *gui {
		done := make(chan struct{})
		var runErr error
		go func() {
			defer close(done)
			runErr = m.Run(ctx)
		}()

		winErr := display.RunWindow(ctx, display.WindowConfig{
			Title:    "go-riscv (RV64GC)",
			Width:    int(m.FBWidth),
			Height:   int(m.FBHeight),
			FB:       m.Framebuffer(),
			Keyboard: m.Keyboard,
			Tablet:   m.Tablet,
			Sound:    m.Sound,
			Done:     done,
		})
		cancel()
		<-done

		if *screenshotPath != "" && m.FBAddr != 0 {
			if saveErr := display.SavePNG(*screenshotPath, m.Framebuffer(), int(m.FBWidth), int(m.FBHeight)); saveErr != nil {
				fmt.Fprintf(os.Stderr, "warning: save screenshot: %v\n", saveErr)
			}
		}
		if winErr != nil {
			return winErr
		}
		if runErr != nil && ctx.Err() != nil {
			return nil
		}
		return runErr
	}

	err = m.Run(ctx)
	if *screenshotPath != "" && m.FBAddr != 0 {
		if saveErr := display.SavePNG(*screenshotPath, m.Framebuffer(), int(m.FBWidth), int(m.FBHeight)); saveErr != nil {
			fmt.Fprintf(os.Stderr, "warning: save screenshot: %v\n", saveErr)
		}
	}
	if err != nil && ctx.Err() != nil {
		return nil
	}
	return err
}

func runELF(path string, ramSize, maxSteps uint64) error {
	f, err := os.Open(path)
	if err != nil {
		return err
	}
	defer f.Close()

	bus := riscv.NewBus(ramSize)
	info, err := riscv.LoadELF(bus, f)
	if err != nil {
		return err
	}

	cpu := riscv.NewCPU(bus)
	cpu.PC = info.Entry

	var total uint64
	for {
		steps, res := cpu.Run(4096)
		total += uint64(steps)

		if info.HasToHost {
			if v, ok := bus.Load64(info.ToHostAddr); ok && v != 0 {
				if v == 1 {
					fmt.Printf("PASS (%d instructions)\n", total)
					return nil
				}
				return fmt.Errorf("FAIL: tohost=0x%x (test case %d) after %d instructions", v, v>>1, total)
			}
		}

		if res == riscv.StepWFI {
			return fmt.Errorf("halted in WFI at pc=0x%x after %d instructions", cpu.PC, total)
		}
		if maxSteps > 0 && total >= maxSteps {
			return fmt.Errorf("reached max-steps (%d) at pc=0x%x", total, cpu.PC)
		}
	}
}

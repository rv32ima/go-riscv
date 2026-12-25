//go:build js && wasm

package main

import (
	"bytes"
	"math"
	"math/bits"
	"syscall/js"

	"github.com/rv32ima/go-riscv/internal/device"
	"github.com/rv32ima/go-riscv/internal/machine"
	"github.com/rv32ima/go-riscv/internal/riscv"
)

type lineWriter struct {
	buf bytes.Buffer
	cb  js.Value
}

func (w *lineWriter) Write(p []byte) (int, error) {
	for _, b := range p {
		if b == '\r' {
			continue
		}
		if b == '\n' {
			line := w.buf.String()
			w.buf.Reset()
			if line != "" && !w.cb.IsUndefined() && !w.cb.IsNull() {
				w.cb.Invoke(line)
			}
			continue
		}
		w.buf.WriteByte(b)
	}
	return len(p), nil
}

func jsBytes(v js.Value) []byte {
	if v.IsUndefined() || v.IsNull() {
		return nil
	}
	n := v.Get("byteLength").Int()
	if n == 0 {
		return nil
	}
	out := make([]byte, n)
	js.CopyBytesToGo(out, v)
	return out
}

func main() {
	var (
		mach      *machine.Machine
		jit       *wasmJIT
		serialBuf bytes.Buffer
		serialCB  js.Value
		netTXCB   js.Value
		vdomTXCB  js.Value
		prevRegs  [32]uint64
		regSnap   [128]byte
	)

	js.Global().Set("rvBoot", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if len(args) < 5 {
			return "rvBoot requires (bios, kernel, initrd, onSerial, onDOM)"
		}
		bios := jsBytes(args[0])
		kernel := jsBytes(args[1])
		initrd := jsBytes(args[2])
		serialCB = args[3]
		domCB := args[4]

		ramSize := uint64(128 << 20)
		if len(args) >= 6 && args[5].Type() == js.TypeNumber {
			ramSize = uint64(args[5].Int()) << 20
		}

		serialBuf.Reset()
		domFS := device.NewDOMFS(func(line string) {
			if !domCB.IsUndefined() && !domCB.IsNull() {
				domCB.Invoke(line)
			}
		})
		m, err := machine.New(machine.Config{
			RAMSize:         ramSize,
			OpenSBIBytes:    bios,
			KernelBytes:     kernel,
			InitrdBytes:     initrd,
			BootArgs:        "console=ttyS0 earlycon=sbi cryptomgr.notests",
			SerialOut:       &serialBuf,
			EnableDOMBridge: true,
			DOMBridgeOut:    &lineWriter{cb: domCB},
			DOMFS:           domFS,
			EnableVirtIODOM: true,
			VirtIODOMTX: func(clientID uint32, msgType uint32, payload []byte) {
				if vdomTXCB.IsUndefined() || vdomTXCB.IsNull() {
					return
				}
				if msgType == 0 && len(payload) >= 4 &&
					payload[0] == 0x56 && payload[1] == 0x44 && payload[2] == 0x42 && payload[3] == 0x01 {
					// Binary VDOM frame ("VDB\x01") -> raw Uint8Array (msgType = 2)
					arr := js.Global().Get("Uint8Array").New(len(payload))
					js.CopyBytesToJS(arr, payload)
					vdomTXCB.Invoke(int(clientID), 2, arr)
					return
				}
				vdomTXCB.Invoke(int(clientID), int(msgType), string(payload))
			},
			EnableNet:       true,
			NetTX: func(frame []byte) {
				if netTXCB.IsUndefined() || netTXCB.IsNull() {
					return
				}
				arr := js.Global().Get("Uint8Array").New(len(frame))
				js.CopyBytesToJS(arr, frame)
				netTXCB.Invoke(arr)
			},
		})
		if err != nil {
			return err.Error()
		}
		jit = newWasmJIT(m.CPU)
		if jit != nil {
			m.CPU.JIT = jit
		}
		mach = m
		return ""
	}))

	js.Global().Set("rvSetJIT", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach != nil && jit != nil && len(args) >= 1 {
			on := args[0].Bool()
			jit.SetEnabled(on)
			if on {
				mach.CPU.JIT = jit
			} else {
				mach.CPU.JIT = nil
			}
		}
		return nil
	}))

	js.Global().Set("rvStats", js.FuncOf(func(_ js.Value, _ []js.Value) any {
		if mach == nil {
			return nil
		}
		st := riscv.JITStats{}
		if jit != nil {
			st = jit.Stats()
		}
		return map[string]any{
			"compiledBlocks": float64(st.CompiledBlocks),
			"jitInsns":       float64(st.JITInsns),
			"interpInsns":    float64(st.InterpInsns),
			"flushes":        float64(st.Flushes),
			"instret":        float64(mach.CPU.Instret),
			"jitEnabled":     jit != nil && jit.enabled,
			"wfi":            mach.CPU.WFI,
			"priv":           int(mach.CPU.Priv),
		}
	}))

	// rvCpuSnapshot(dstUint8Array) packs x0..x31 into 32 RGBA texels (128 bytes) and returns live core scalars.
	js.Global().Set("rvCpuSnapshot", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil {
			return nil
		}
		if len(args) >= 1 && !args[0].IsUndefined() && !args[0].IsNull() {
			for i := 0; i < 32; i++ {
				v := mach.CPU.X[i]
				diff := v ^ prevRegs[i]
				prevRegs[i] = v
				off := i * 4
				regSnap[off+0] = uint8(v)
				regSnap[off+1] = uint8((v >> 8) ^ (v >> 24) ^ (v >> 40))
				regSnap[off+2] = uint8(bits.OnesCount64(v) * 4)
				flips := bits.OnesCount64(diff) * 6
				if flips > 255 {
					flips = 255
				}
				regSnap[off+3] = uint8(flips)
			}
			js.CopyBytesToJS(args[0], regSnap[:])
		}
		st := riscv.JITStats{}
		if jit != nil {
			st = jit.Stats()
		}
		pc := mach.CPU.PC
		return map[string]any{
			"pcLo":           float64(uint32(pc)),
			"pcHi":           float64(uint32(pc >> 32)),
			"priv":           int(mach.CPU.Priv),
			"wfi":            mach.CPU.WFI,
			"instret":        float64(mach.CPU.Instret),
			"compiledBlocks": float64(st.CompiledBlocks),
			"flushes":        float64(st.Flushes),
		}
	}))

	// rvNextWakeupMs() -> milliseconds until the next enabled M/S-mode timer IRQ (clamped 0..5000).
	js.Global().Set("rvNextWakeupMs", js.FuncOf(func(_ js.Value, _ []js.Value) any {
		if mach == nil {
			return 5000
		}
		now := mach.CLINT.Time()
		next := uint64(math.MaxUint64)
		if (mach.CPU.Mie & riscv.MIPMTIP) != 0 {
			if mt := mach.CLINT.Mtimecmp(); mt < next {
				next = mt
			}
		}
		if (mach.CPU.Mie & riscv.MIPSTIP) != 0 {
			if st := mach.CPU.Stimecmp; st < next {
				next = st
			}
		}
		if next == math.MaxUint64 {
			return 5000
		}
		if next <= now {
			return 0
		}
		// 10 MHz timebase => 10,000 ticks/ms. Round up so Time() >= next on wakeup.
		ms := (next - now + 9999) / 10000
		if ms < 1 {
			ms = 1
		}
		if ms > 5000 {
			ms = 5000
		}
		return int(ms)
	}))

	// rvStep(maxSteps) -> 0 (ok), 1 (wfi), 2 (poweroff)
	js.Global().Set("rvStep", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil {
			return 2
		}
		steps := 32768
		if len(args) >= 1 && args[0].Type() == js.TypeNumber {
			steps = args[0].Int()
		}

		mach.CLINT.Update(mach.CPU)
		_, res := mach.CPU.Run(steps)

		if serialBuf.Len() > 0 && !serialCB.IsUndefined() && !serialCB.IsNull() {
			serialCB.Invoke(serialBuf.String())
			serialBuf.Reset()
		}
		if mach.Syscon.Poweroff {
			return 2
		}
		if res == riscv.StepWFI {
			return 1
		}
		return 0
	}))

	js.Global().Set("rvSendInput", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil || len(args) < 1 {
			return nil
		}
		mach.UART.PushInput([]byte(args[0].String()))
		return nil
	}))

	js.Global().Set("rvSendDOM", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil || mach.DOMUART == nil || len(args) < 1 {
			return nil
		}
		mach.DOMUART.PushInput([]byte(args[0].String() + "\n"))
		return nil
	}))

	// rvSyncDOM(jsonStr) updates the live virtiofs /dom filesystem mirror from browser UI state.
	js.Global().Set("rvSyncDOM", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil || mach.DOMFS == nil || len(args) < 1 {
			return nil
		}
		_ = mach.DOMFS.SyncFromJSON([]byte(args[0].String()))
		return nil
	}))

	// rvPutAsset(name, uint8Array) mounts a lazy-fetched binary asset at /dom/assets/<name>.
	js.Global().Set("rvPutAsset", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil || mach.DOMFS == nil || len(args) < 2 {
			return false
		}
		mach.DOMFS.PutAsset(args[0].String(), jsBytes(args[1]))
		return true
	}))

	// rvSetNetTX(callback) registers the JS callback receiving raw L2 Ethernet frames from guest eth0.
	js.Global().Set("rvSetNetTX", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if len(args) >= 1 {
			netTXCB = args[0]
		}
		return nil
	}))

	// rvNetPushFrame(uint8Array) injects a raw L2 Ethernet frame into guest eth0's RX virtqueue.
	js.Global().Set("rvNetPushFrame", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil || mach.Net == nil || len(args) < 1 {
			return false
		}
		frame := jsBytes(args[0])
		return mach.Net.PushFrame(frame)
	}))

	// rvSetVDOMTX(callback) registers the JS callback receiving (clientID, msgType, jsonStr) from /dev/dom0.
	js.Global().Set("rvSetVDOMTX", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if len(args) >= 1 {
			vdomTXCB = args[0]
		}
		return nil
	}))

	// rvVDOMPushEvent(clientID, jsonStr) injects a browser UI event into guest /dev/dom0's RX virtqueue.
	js.Global().Set("rvVDOMPushEvent", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if mach == nil || mach.VirtIODOM == nil || len(args) < 2 {
			return false
		}
		clientID := uint32(args[0].Int())
		payload := []byte(args[1].String())
		return mach.VirtIODOM.PushEvent(clientID, payload)
	}))

	// rvRunELF(elfBytes, hotThreshold, maxSteps) -> { tohost, steps, compiledBlocks, jitInsns, interpInsns, err }
	js.Global().Set("rvRunELF", js.FuncOf(func(_ js.Value, args []js.Value) any {
		elfBytes := jsBytes(args[0])
		hot := uint16(1)
		if len(args) >= 2 && args[1].Type() == js.TypeNumber {
			hot = uint16(args[1].Int())
		}
		maxSteps := 2_000_000
		if len(args) >= 3 && args[2].Type() == js.TypeNumber {
			maxSteps = args[2].Int()
		}
		bus := riscv.NewBus(32 << 20)
		info, err := riscv.LoadELF(bus, bytes.NewReader(elfBytes))
		if err != nil {
			return map[string]any{"err": err.Error()}
		}
		cpu := riscv.NewCPU(bus)
		cpu.PC = info.Entry
		var ej *wasmJIT
		if hot > 0 {
			ej = newWasmJIT(cpu)
			if ej != nil {
				ej.hotThreshold = hot
				cpu.JIT = ej
			}
		}
		var tohost uint64
		total := 0
		for total < maxSteps {
			n, _ := cpu.Run(1024)
			total += n
			if info.HasToHost {
				if v, ok := bus.Load64(info.ToHostAddr); ok && v != 0 {
					tohost = v
					break
				}
			}
		}
		st := riscv.JITStats{}
		if ej != nil {
			st = ej.Stats()
		}
		return map[string]any{
			"tohost":         float64(tohost),
			"steps":          float64(total),
			"compiledBlocks": float64(st.CompiledBlocks),
			"jitInsns":       float64(st.JITInsns),
			"interpInsns":    float64(st.InterpInsns),
			"err":            "",
		}
	}))

	// Keep Go WASM runtime alive.
	select {}
}

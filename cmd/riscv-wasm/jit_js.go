//go:build js && wasm

package main

import (
	"syscall/js"

	"github.com/rv32ima/go-riscv/internal/riscv"
	"github.com/rv32ima/go-riscv/internal/riscv/wasmjit"
)

const (
	jitHotThreshold = 32
	jitMaxBlocks    = 1536
	jitCacheSize    = 4096
	jitCacheMask    = jitCacheSize - 1
)

type jitKey struct {
	physPC   uint64
	virtPage uint64
}

type jitCacheEntry struct {
	physPC   uint64
	virtPage uint64
	id       int32 // >=0 compiled, -1 rejected, -2 empty
	hits     uint16
}

type wasmJIT struct {
	host        js.Value
	fnCompile   js.Value
	fnRunChain  js.Value
	fnFlush     js.Value
	fnFlushUser js.Value

	enabled      bool
	hotThreshold uint16
	cache        [jitCacheSize]jitCacheEntry
	blocks       map[jitKey]int
	reject       map[jitKey]struct{}
	stats        riscv.JITStats
}

func newWasmJIT(c *riscv.CPU) *wasmJIT {
	host := js.Global().Get("__rvJIT")
	if host.IsUndefined() || host.IsNull() {
		return nil
	}
	host.Call(
		"configure",
		uint32(c.RegsPtr()),
		uint32(c.PCPtr()),
		uint32(c.Bus.RAMPtr()),
		uint32(len(c.Bus.RAM)),
		uint32(c.ITLBPtr()),
		uint32(c.RTLBPtr()),
		uint32(c.WTLBPtr()),
	)
	host.Call("flush")
	j := &wasmJIT{
		host:         host,
		fnCompile:    host.Get("compile"),
		fnRunChain:   host.Get("runChain"),
		fnFlush:      host.Get("flush"),
		fnFlushUser:  host.Get("flushUser"),
		enabled:      true,
		hotThreshold: jitHotThreshold,
		blocks:       make(map[jitKey]int, 512),
		reject:       make(map[jitKey]struct{}, 256),
	}
	for i := range j.cache {
		j.cache[i].id = -2
	}
	return j
}

func (j *wasmJIT) SetEnabled(on bool) {
	j.enabled = on
}

func (j *wasmJIT) Flush() {
	if j == nil {
		return
	}
	if len(j.blocks) == 0 && len(j.reject) == 0 {
		return
	}
	for i := range j.cache {
		j.cache[i] = jitCacheEntry{id: -2}
	}
	clear(j.blocks)
	clear(j.reject)
	j.fnFlush.Invoke()
	j.stats.CompiledBlocks = 0
	j.stats.Flushes++
}

// FlushUser invalidates only U-mode (virtPage bit 63 == 0) compiled blocks so
// Linux execve() FENCE.I keeps hot S-mode kernel syscall/IRQ blocks compiled.
func (j *wasmJIT) FlushUser() {
	if j == nil {
		return
	}
	if j.fnFlushUser.IsUndefined() || j.fnFlushUser.IsNull() {
		j.Flush()
		return
	}
	if len(j.blocks) == 0 && len(j.reject) == 0 {
		return
	}
	removed := false
	for i := range j.cache {
		if j.cache[i].id != -2 && (j.cache[i].virtPage>>63) == 0 {
			j.cache[i] = jitCacheEntry{id: -2}
			removed = true
		}
	}
	for k := range j.blocks {
		if (k.virtPage >> 63) == 0 {
			delete(j.blocks, k)
			removed = true
		}
	}
	for k := range j.reject {
		if (k.virtPage >> 63) == 0 {
			delete(j.reject, k)
		}
	}
	if removed {
		j.fnFlushUser.Invoke()
		j.stats.CompiledBlocks = uint64(len(j.blocks))
		j.stats.Flushes++
	}
}

func (j *wasmJIT) Stats() riscv.JITStats {
	if j == nil {
		return riscv.JITStats{}
	}
	return j.stats
}

func (j *wasmJIT) Exec(c *riscv.CPU, maxSteps int) int {
	if !j.enabled || maxSteps <= 0 {
		j.stats.InterpInsns++
		return 0
	}

	physPC, ok := c.TranslateExec(c.PC)
	if !ok {
		j.stats.InterpInsns++
		return 0
	}

	virtPage := c.PC &^ 0xfff
	slot := &j.cache[(physPC>>1)&jitCacheMask]
	var id int
	if slot.physPC == physPC && slot.virtPage == virtPage {
		if slot.id >= 0 {
			id = int(slot.id)
		} else if slot.id == -1 {
			j.stats.InterpInsns++
			return 0
		} else {
			slot.hits++
			if slot.hits < j.hotThreshold {
				j.stats.InterpInsns++
				return 0
			}
			id = j.compileOrLookup(c, physPC, virtPage, slot)
			if id < 0 {
				j.stats.InterpInsns++
				return 0
			}
		}
	} else {
		key := jitKey{physPC: physPC, virtPage: virtPage}
		if cid, ok := j.blocks[key]; ok {
			slot.physPC = physPC
			slot.virtPage = virtPage
			slot.id = int32(cid)
			id = cid
		} else if _, bad := j.reject[key]; bad {
			slot.physPC = physPC
			slot.virtPage = virtPage
			slot.id = -1
			j.stats.InterpInsns++
			return 0
		} else {
			slot.physPC = physPC
			slot.virtPage = virtPage
			slot.id = -2
			slot.hits = 1
			if j.hotThreshold <= 1 {
				id = j.compileOrLookup(c, physPC, virtPage, slot)
				if id < 0 {
					j.stats.InterpInsns++
					return 0
				}
			} else {
				j.stats.InterpInsns++
				return 0
			}
		}
	}

	dataGen := c.EffectiveDataGen()
	execGen := c.EffectiveExecGen()
	n := j.fnRunChain.Invoke(
		id,
		uint32(dataGen),
		uint32(dataGen>>32),
		uint32(execGen),
		uint32(execGen>>32),
		maxSteps,
	).Int()
	if n > 0 {
		j.stats.JITInsns += uint64(n)
		return n
	}
	j.stats.InterpInsns++
	return 0
}

func (j *wasmJIT) compileOrLookup(c *riscv.CPU, physPC, virtPage uint64, slot *jitCacheEntry) int {
	key := jitKey{physPC: physPC, virtPage: virtPage}
	if len(j.blocks) >= jitMaxBlocks {
		j.Flush()
	}
	res, ok := wasmjit.CompileRegion(c.Bus.RAM, c.PC, physPC)
	if !ok {
		j.reject[key] = struct{}{}
		slot.id = -1
		return -1
	}
	jsBuf := js.Global().Get("Uint8Array").New(len(res.WasmBytes))
	js.CopyBytesToJS(jsBuf, res.WasmBytes)
	vpLo := uint32(virtPage)
	vpHi := uint32(virtPage >> 32)
	id := j.fnCompile.Invoke(jsBuf, float64(physPC), vpLo, vpHi).Int()
	if id < 0 {
		j.reject[key] = struct{}{}
		slot.id = -1
		return -1
	}
	j.blocks[key] = id
	slot.id = int32(id)
	j.stats.CompiledBlocks = uint64(len(j.blocks))
	return id
}

package wasmjit

// Minimal zero-dependency WebAssembly 1.0 binary encoder used by the RV64GC -> WASM JIT.

const (
	ValI32 byte = 0x7f
	ValI64 byte = 0x7e

	BlockVoid byte = 0x40
	BlockI64  byte = 0x7e
	BlockI32  byte = 0x7f

	// Control
	OpUnreachable byte = 0x00
	OpNop         byte = 0x01
	OpBlock       byte = 0x02
	OpLoop        byte = 0x03
	OpIf          byte = 0x04
	OpElse        byte = 0x05
	OpEnd         byte = 0x0b
	OpBr          byte = 0x0c
	OpBrIf        byte = 0x0d
	OpBrTable     byte = 0x0e
	OpReturn      byte = 0x0f

	// Parametric
	OpDrop   byte = 0x1a
	OpSelect byte = 0x1b

	// Locals
	OpLocalGet byte = 0x20
	OpLocalSet byte = 0x21
	OpLocalTee byte = 0x22

	// Memory
	OpI32Load    byte = 0x28
	OpI64Load    byte = 0x29
	OpI64Load8S  byte = 0x30
	OpI64Load8U  byte = 0x31
	OpI64Load16S byte = 0x32
	OpI64Load16U byte = 0x33
	OpI64Load32S byte = 0x34
	OpI64Load32U byte = 0x35
	OpI32Store   byte = 0x36
	OpI64Store   byte = 0x37
	OpI64Store8  byte = 0x3c
	OpI64Store16 byte = 0x3d
	OpI64Store32 byte = 0x3e

	// Constants
	OpI32Const byte = 0x41
	OpI64Const byte = 0x42

	// i32 comparisons
	OpI32Eqz byte = 0x45
	OpI32Eq  byte = 0x46
	OpI32Ne  byte = 0x47
	OpI32LtS byte = 0x48
	OpI32LtU byte = 0x49
	OpI32GtS byte = 0x4a
	OpI32GtU byte = 0x4b
	OpI32LeS byte = 0x4c
	OpI32LeU byte = 0x4d
	OpI32GeS byte = 0x4e
	OpI32GeU byte = 0x4f

	// i64 comparisons
	OpI64Eqz byte = 0x50
	OpI64Eq  byte = 0x51
	OpI64Ne  byte = 0x52
	OpI64LtS byte = 0x53
	OpI64LtU byte = 0x54
	OpI64GtS byte = 0x55
	OpI64GtU byte = 0x56
	OpI64LeS byte = 0x57
	OpI64LeU byte = 0x58
	OpI64GeS byte = 0x59
	OpI64GeU byte = 0x5a

	// i32 arithmetic
	OpI32Add  byte = 0x6a
	OpI32Sub  byte = 0x6b
	OpI32Mul  byte = 0x6c
	OpI32DivS byte = 0x6d
	OpI32DivU byte = 0x6e
	OpI32RemS byte = 0x6f
	OpI32RemU byte = 0x70
	OpI32And  byte = 0x71
	OpI32Or   byte = 0x72
	OpI32Xor  byte = 0x73
	OpI32Shl  byte = 0x74
	OpI32ShrS byte = 0x75
	OpI32ShrU byte = 0x76

	// i64 arithmetic
	OpI64Add  byte = 0x7c
	OpI64Sub  byte = 0x7d
	OpI64Mul  byte = 0x7e
	OpI64DivS byte = 0x7f
	OpI64DivU byte = 0x80
	OpI64RemS byte = 0x81
	OpI64RemU byte = 0x82
	OpI64And  byte = 0x83
	OpI64Or   byte = 0x84
	OpI64Xor  byte = 0x85
	OpI64Shl  byte = 0x86
	OpI64ShrS byte = 0x87
	OpI64ShrU byte = 0x88

	// Conversions
	OpI32WrapI64   byte = 0xa7
	OpI64ExtendI32S byte = 0xac
	OpI64ExtendI32U byte = 0xad
)

type buf struct {
	b []byte
}

func (w *buf) u8(v byte) {
	w.b = append(w.b, v)
}

func (w *buf) bytes(p []byte) {
	w.b = append(w.b, p...)
}

func (w *buf) uleb(v uint32) {
	for {
		c := byte(v & 0x7f)
		v >>= 7
		if v != 0 {
			c |= 0x80
		}
		w.b = append(w.b, c)
		if v == 0 {
			break
		}
	}
}

func (w *buf) sleb32(v int32) {
	for {
		c := byte(v & 0x7f)
		v >>= 7
		done := (v == 0 && (c&0x40) == 0) || (v == -1 && (c&0x40) != 0)
		if !done {
			c |= 0x80
		}
		w.b = append(w.b, c)
		if done {
			break
		}
	}
}

func (w *buf) sleb64(v int64) {
	for {
		c := byte(v & 0x7f)
		v >>= 7
		done := (v == 0 && (c&0x40) == 0) || (v == -1 && (c&0x40) != 0)
		if !done {
			c |= 0x80
		}
		w.b = append(w.b, c)
		if done {
			break
		}
	}
}

func (w *buf) str(s string) {
	w.uleb(uint32(len(s)))
	w.b = append(w.b, s...)
}

func (w *buf) section(id byte, payload []byte) {
	w.u8(id)
	w.uleb(uint32(len(payload)))
	w.bytes(payload)
}

func (w *buf) op(o byte)           { w.u8(o) }
func (w *buf) i32Const(v int32)    { w.u8(OpI32Const); w.sleb32(v) }
func (w *buf) i64Const(v int64)    { w.u8(OpI64Const); w.sleb64(v) }
func (w *buf) localGet(idx uint32) { w.u8(OpLocalGet); w.uleb(idx) }
func (w *buf) localSet(idx uint32) { w.u8(OpLocalSet); w.uleb(idx) }
func (w *buf) localTee(idx uint32) { w.u8(OpLocalTee); w.uleb(idx) }
func (w *buf) br(depth uint32)     { w.u8(OpBr); w.uleb(depth) }
func (w *buf) brIf(depth uint32)   { w.u8(OpBrIf); w.uleb(depth) }

func (w *buf) memOp(op byte, align, offset uint32) {
	w.u8(op)
	w.uleb(align)
	w.uleb(offset)
}

// buildSingleFuncModule wraps a single compiled function body into a complete WASM module
// importing (import "env" "mem" (memory 1)) and exporting (export "run" (func 0)).
func buildSingleFuncModule(params, results []byte, localI32Count, localI64Count uint32, body []byte) []byte {
	var mod buf
	mod.bytes([]byte{0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00})

	// Section 1: Type
	var secType buf
	secType.uleb(1)
	secType.u8(0x60)
	secType.uleb(uint32(len(params)))
	secType.bytes(params)
	secType.uleb(uint32(len(results)))
	secType.bytes(results)
	mod.section(1, secType.b)

	// Section 2: Import (env.mem, memory min=1)
	var secImp buf
	secImp.uleb(1)
	secImp.str("env")
	secImp.str("mem")
	secImp.u8(0x02) // memory
	secImp.u8(0x00) // limits: min only
	secImp.uleb(1)
	mod.section(2, secImp.b)

	// Section 3: Function (1 func -> type 0)
	var secFunc buf
	secFunc.uleb(1)
	secFunc.uleb(0)
	mod.section(3, secFunc.b)

	// Section 7: Export ("run" -> func 0)
	var secExp buf
	secExp.uleb(1)
	secExp.str("run")
	secExp.u8(0x00) // func
	secExp.uleb(0)
	mod.section(7, secExp.b)

	// Section 10: Code
	var fnBody buf
	var localGroups uint32
	if localI32Count > 0 {
		localGroups++
	}
	if localI64Count > 0 {
		localGroups++
	}
	fnBody.uleb(localGroups)
	if localI32Count > 0 {
		fnBody.uleb(localI32Count)
		fnBody.u8(ValI32)
	}
	if localI64Count > 0 {
		fnBody.uleb(localI64Count)
		fnBody.u8(ValI64)
	}
	fnBody.bytes(body)
	fnBody.u8(OpEnd)

	var secCode buf
	secCode.uleb(1)
	secCode.uleb(uint32(len(fnBody.b)))
	secCode.bytes(fnBody.b)
	mod.section(10, secCode.b)

	return mod.b
}

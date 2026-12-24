package device

import (
	"io"
	"sync"
)

const (
	UARTBase uint64 = 0x1000_0000
	UARTSize uint64 = 0x100
	UARTIRQ  uint32 = 10
)

// UART16550 implements a standard NS16550A serial controller.
type UART16550 struct {
	mu sync.Mutex

	out   io.Writer
	onIRQ func(bool)

	rxBuf []byte
	ier   byte
	lcr   byte
	mcr   byte
	scr   byte
	dll   byte
	dlm   byte
	thre  bool
}

func NewUART16550(out io.Writer, onIRQ func(bool)) *UART16550 {
	return &UART16550{
		out:   out,
		onIRQ: onIRQ,
		thre:  true,
	}
}

// PushInput queues bytes received from the host terminal into the UART RX FIFO.
func (u *UART16550) PushInput(data []byte) {
	if len(data) == 0 {
		return
	}
	u.mu.Lock()
	u.rxBuf = append(u.rxBuf, data...)
	irq := u.irqPendingLocked()
	u.mu.Unlock()
	if u.onIRQ != nil {
		u.onIRQ(irq)
	}
}

func (u *UART16550) irqPendingLocked() bool {
	if len(u.rxBuf) > 0 && (u.ier&0x01) != 0 {
		return true
	}
	if u.thre && (u.ier&0x02) != 0 {
		return true
	}
	return false
}

func (u *UART16550) Load(offset uint64, size int) (uint64, bool) {
	u.mu.Lock()
	var val byte
	dlab := (u.lcr & 0x80) != 0

	switch offset {
	case 0: // RBR / DLL
		if dlab {
			val = u.dll
		} else if len(u.rxBuf) > 0 {
			val = u.rxBuf[0]
			u.rxBuf = u.rxBuf[1:]
		}
	case 1: // IER / DLM
		if dlab {
			val = u.dlm
		} else {
			val = u.ier
		}
	case 2: // IIR
		switch {
		case len(u.rxBuf) > 0 && (u.ier&0x01) != 0:
			val = 0xc4 // FIFOs enabled + RX data available
		case u.thre && (u.ier&0x02) != 0:
			val = 0xc2 // FIFOs enabled + THR empty
			u.thre = false
		default:
			val = 0xc1 // FIFOs enabled + no interrupt pending
		}
	case 3: // LCR
		val = u.lcr
	case 4: // MCR
		val = u.mcr
	case 5: // LSR
		val = 0x60 // THRE | TEMT
		if len(u.rxBuf) > 0 {
			val |= 0x01 // DR
		}
	case 6: // MSR
		val = 0xb0 // CTS | DSR | DCD
	case 7: // SCR
		val = u.scr
	}

	irq := u.irqPendingLocked()
	u.mu.Unlock()
	if u.onIRQ != nil {
		u.onIRQ(irq)
	}
	return uint64(val), true
}

func (u *UART16550) Store(offset uint64, size int, val uint64) bool {
	b := byte(val)
	var txByte byte
	var doTX bool

	u.mu.Lock()
	dlab := (u.lcr & 0x80) != 0

	switch offset {
	case 0: // THR / DLL
		if dlab {
			u.dll = b
		} else {
			txByte = b
			doTX = true
			u.thre = true
		}
	case 1: // IER / DLM
		if dlab {
			u.dlm = b
		} else {
			u.ier = b & 0x0f
			if (u.ier & 0x02) != 0 {
				u.thre = true
			}
		}
	case 2: // FCR
		if (b & 0x02) != 0 {
			u.rxBuf = u.rxBuf[:0]
		}
	case 3: // LCR
		u.lcr = b
	case 4: // MCR
		u.mcr = b
	case 7: // SCR
		u.scr = b
	}

	irq := u.irqPendingLocked()
	u.mu.Unlock()

	if doTX && u.out != nil {
		_, _ = u.out.Write([]byte{txByte})
	}
	if u.onIRQ != nil {
		u.onIRQ(irq)
	}
	return true
}

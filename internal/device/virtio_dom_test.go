package device

import (
	"encoding/binary"
	"testing"

	"github.com/rv32ima/go-riscv/internal/riscv"
)

func setupVirtIODOMQueue(t *testing.T, bus *riscv.Bus, mmio *VirtIOMMIO, q uint32, base uint64) {
	t.Helper()
	mmio.Store(0x030, 4, uint64(q)) // QueueSel
	mmio.Store(0x038, 4, 8)         // QueueNum
	descAddr := base
	availAddr := base + 0x200
	usedAddr := base + 0x400
	mmio.Store(0x080, 4, descAddr&0xffffffff)
	mmio.Store(0x084, 4, descAddr>>32)
	mmio.Store(0x090, 4, availAddr&0xffffffff)
	mmio.Store(0x094, 4, availAddr>>32)
	mmio.Store(0x0a0, 4, usedAddr&0xffffffff)
	mmio.Store(0x0a4, 4, usedAddr>>32)
	mmio.Store(0x044, 4, 1) // QueueReady
	_ = bus
}

func TestVirtIODOMRoundTripAndReentrancy(t *testing.T) {
	bus := riscv.NewBus(1 << 20)
	var gotClient, gotType uint32
	var gotPayload string
	var irqCount int

	var dom *VirtIODOM
	dom = NewVirtIODOM(func(clientID, msgType uint32, payload []byte) {
		gotClient = clientID
		gotType = msgType
		gotPayload = string(payload)
		// Re-entrantly push an event right from inside OnTX (must not deadlock!)
		if msgType == VirtIODOMMsgData {
			dom.PushEvent(clientID, []byte(`{"event":"ack"}`+"\n"))
		}
	})
	mmio := NewVirtIOMMIO(bus, dom, func(high bool) {
		if high {
			irqCount++
		}
	})
	dom.Attach(mmio)

	if got := dom.ReadConfig(0, 4); got != uint64(VirtIODOMVersion) {
		t.Fatalf("version = %d, want %d", got, VirtIODOMVersion)
	}
	if got := dom.ReadConfig(4, 4); got != uint64(VirtIODOMMaxBytes) {
		t.Fatalf("max_msg_bytes = %d, want %d", got, VirtIODOMMaxBytes)
	}

	rxBase := riscv.RAMBase + 0x10000
	txBase := riscv.RAMBase + 0x20000
	setupVirtIODOMQueue(t, bus, mmio, 0, rxBase)
	setupVirtIODOMQueue(t, bus, mmio, 1, txBase)

	// Post 1 RX buffer (writable) at 0x30000
	rxBufAddr := riscv.RAMBase + 0x30000
	rxDesc, _ := bus.RAMSlice(rxBase, 16)
	binary.LittleEndian.PutUint64(rxDesc[0:8], rxBufAddr)
	binary.LittleEndian.PutUint32(rxDesc[8:12], 512)
	binary.LittleEndian.PutUint16(rxDesc[12:14], virtqDescFWrite)
	rxAvail, _ := bus.RAMSlice(rxBase+0x200, 16)
	binary.LittleEndian.PutUint16(rxAvail[4:6], 0)
	binary.LittleEndian.PutUint16(rxAvail[2:4], 1)

	// Post 1 TX buffer (readable) at 0x31000 with client_id=7, msg_type=DATA
	txBufAddr := riscv.RAMBase + 0x31000
	msg := `{"op":"mount","id":"hi"}`
	txBuf, _ := bus.RAMSlice(txBufAddr, uint64(virtioDOMHdrSize+len(msg)))
	binary.LittleEndian.PutUint32(txBuf[0:4], 7)
	binary.LittleEndian.PutUint32(txBuf[4:8], VirtIODOMMsgData)
	copy(txBuf[8:], msg)

	txDesc, _ := bus.RAMSlice(txBase, 16)
	binary.LittleEndian.PutUint64(txDesc[0:8], txBufAddr)
	binary.LittleEndian.PutUint32(txDesc[8:12], uint32(virtioDOMHdrSize+len(msg)))
	binary.LittleEndian.PutUint16(txDesc[12:14], 0)
	txAvail, _ := bus.RAMSlice(txBase+0x200, 16)
	binary.LittleEndian.PutUint16(txAvail[4:6], 0)
	binary.LittleEndian.PutUint16(txAvail[2:4], 1)

	// Notify TX queue (q=1)
	mmio.Store(0x050, 4, 1)

	if gotClient != 7 || gotType != VirtIODOMMsgData || gotPayload != msg {
		t.Fatalf("tx got (%d, %d, %q), want (7, 0, %q)", gotClient, gotType, gotPayload, msg)
	}
	if irqCount == 0 {
		t.Fatalf("expected IRQ to fire")
	}

	// Verify re-entrant RX event landed in rxBufAddr with header!
	rxUsed, _ := bus.RAMSlice(rxBase+0x400, 16)
	usedIdx := binary.LittleEndian.Uint16(rxUsed[2:4])
	usedLen := binary.LittleEndian.Uint32(rxUsed[8:12])
	if usedIdx != 1 {
		t.Fatalf("rx usedIdx = %d, want 1", usedIdx)
	}
	rxData, _ := bus.RAMSlice(rxBufAddr, uint64(usedLen))
	rxClient := binary.LittleEndian.Uint32(rxData[0:4])
	rxType := binary.LittleEndian.Uint32(rxData[4:8])
	rxPayload := string(rxData[8:])
	if rxClient != 7 || rxType != VirtIODOMMsgData || rxPayload != "{\"event\":\"ack\"}\n" {
		t.Fatalf("rx got (%d, %d, %q)", rxClient, rxType, rxPayload)
	}
}

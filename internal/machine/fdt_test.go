package machine

import (
	"encoding/binary"
	"testing"
)

func TestBuildVirtDTB(t *testing.T) {
	dtb := BuildVirtDTB(DTBConfig{
		RAMBase:  0x8000_0000,
		RAMSize:  512 << 20,
		BootArgs: "console=ttyS0",
		FBAddr:   0x9fc0_0000,
		FBWidth:  800,
		FBHeight: 600,
		FBStride: 800 * 4,
	})
	if len(dtb) < 64 {
		t.Fatalf("dtb too small: %d", len(dtb))
	}
	magic := binary.BigEndian.Uint32(dtb[0:4])
	if magic != fdtMagic {
		t.Fatalf("bad magic: 0x%x", magic)
	}
	total := binary.BigEndian.Uint32(dtb[4:8])
	if int(total) != len(dtb) {
		t.Fatalf("totalsize=%d != len=%d", total, len(dtb))
	}
}

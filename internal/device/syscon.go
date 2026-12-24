package device

const (
	SysconBase uint64 = 0x0010_0000
	SysconSize uint64 = 0x1000

	FinisherFail  uint32 = 0x3333
	FinisherPass  uint32 = 0x5555
	FinisherReset uint32 = 0x7777
)

// Syscon implements the SiFive test/finisher poweroff & reboot MMIO device.
type Syscon struct {
	Poweroff bool
	Reboot   bool
	ExitCode int
}

func (s *Syscon) Load(offset uint64, size int) (uint64, bool) {
	if offset == 0 {
		return 0, true
	}
	return 0, true
}

func (s *Syscon) Store(offset uint64, size int, val uint64) bool {
	if offset == 0 {
		code := uint32(val & 0xffff)
		switch code {
		case FinisherPass:
			s.Poweroff = true
			s.ExitCode = 0
		case FinisherFail:
			s.Poweroff = true
			s.ExitCode = int(val >> 16)
		case FinisherReset:
			s.Reboot = true
		}
	}
	return true
}

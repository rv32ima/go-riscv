package display

import (
	"context"
	"errors"
	"fmt"
	"os"
	"time"

	"github.com/hajimehoshi/ebiten/v2"
	"github.com/hajimehoshi/ebiten/v2/audio"
	"github.com/rv32ima/go-riscv/internal/device"
)

// WindowConfig connects a host Ebiten GUI window to a guest framebuffer, VirtIO input, and VirtIO sound.
type WindowConfig struct {
	Title    string
	Width    int
	Height   int
	FB       []byte
	Keyboard *device.VirtIOMMIO
	Tablet   *device.VirtIOMMIO
	Sound    *device.VirtIOSnd
	Done     <-chan struct{}
}

type guiGame struct {
	cfg     WindowConfig
	rgba    []byte
	fbImg   *ebiten.Image
	keyDown map[ebiten.Key]bool

	lastX int
	lastY int
	btnL  bool
	btnR  bool
	btnM  bool
}

var errGuestStopped = errors.New("guest stopped")

func (g *guiGame) Update() error {
	select {
	case <-g.cfg.Done:
		return errGuestStopped
	default:
	}

	// Forward keyboard transitions to VirtIO keyboard
	if g.cfg.Keyboard != nil {
		anyKey := false
		for ek, code := range ebitenToLinuxKey {
			down := ebiten.IsKeyPressed(ek)
			if down != g.keyDown[ek] {
				g.keyDown[ek] = down
				var val uint32
				if down {
					val = 1
				}
				device.PushInputEvent(g.cfg.Keyboard, device.EvKey, code, val)
				anyKey = true
			}
		}
		if anyKey {
			device.PushInputEvent(g.cfg.Keyboard, device.EvSyn, device.SynReport, 0)
		}
	}

	// Forward absolute pointer & mouse buttons to VirtIO tablet
	if g.cfg.Tablet != nil {
		cx, cy := ebiten.CursorPosition()
		if cx < 0 {
			cx = 0
		} else if cx >= g.cfg.Width {
			cx = g.cfg.Width - 1
		}
		if cy < 0 {
			cy = 0
		} else if cy >= g.cfg.Height {
			cy = g.cfg.Height - 1
		}

		bl := ebiten.IsMouseButtonPressed(ebiten.MouseButtonLeft)
		br := ebiten.IsMouseButtonPressed(ebiten.MouseButtonRight)
		bm := ebiten.IsMouseButtonPressed(ebiten.MouseButtonMiddle)

		moved := cx != g.lastX || cy != g.lastY
		btnChanged := bl != g.btnL || br != g.btnR || bm != g.btnM

		if moved {
			g.lastX, g.lastY = cx, cy
			absX := uint32(cx * 32767 / max(1, g.cfg.Width-1))
			absY := uint32(cy * 32767 / max(1, g.cfg.Height-1))
			device.PushInputEvent(g.cfg.Tablet, device.EvAbs, device.AbsX, absX)
			device.PushInputEvent(g.cfg.Tablet, device.EvAbs, device.AbsY, absY)
		}
		if bl != g.btnL {
			g.btnL = bl
			device.PushInputEvent(g.cfg.Tablet, device.EvKey, device.BtnLeft, boolU32(bl))
		}
		if br != g.btnR {
			g.btnR = br
			device.PushInputEvent(g.cfg.Tablet, device.EvKey, device.BtnRight, boolU32(br))
		}
		if bm != g.btnM {
			g.btnM = bm
			device.PushInputEvent(g.cfg.Tablet, device.EvKey, device.BtnMiddle, boolU32(bm))
		}
		if moved || btnChanged {
			device.PushInputEvent(g.cfg.Tablet, device.EvSyn, device.SynReport, 0)
		}
	}

	return nil
}

func (g *guiGame) Draw(screen *ebiten.Image) {
	CopyXRGB8888ToRGBA(g.rgba, g.cfg.FB)
	g.fbImg.WritePixels(g.rgba)
	screen.DrawImage(g.fbImg, nil)
}

func (g *guiGame) Layout(outsideWidth, outsideHeight int) (int, int) {
	return g.cfg.Width, g.cfg.Height
}

// RunWindow opens a native host GUI window (must be called on the main OS thread on macOS).
func RunWindow(ctx context.Context, cfg WindowConfig) error {
	if cfg.Title == "" {
		cfg.Title = "go-riscv (RV64GC)"
	}
	ebiten.SetWindowSize(cfg.Width, cfg.Height)
	ebiten.SetWindowResizingMode(ebiten.WindowResizingModeEnabled)
	ebiten.SetWindowTitle(cfg.Title)
	ebiten.SetTPS(60)

	var audioPlayer *audio.Player
	if cfg.Sound != nil {
		audioCtx := audio.NewContext(device.VirtIOSndSampleRate)
		p, err := audioCtx.NewPlayer(cfg.Sound)
		if err != nil {
			fmt.Fprintf(os.Stderr, "warning: audio init failed: %v\n", err)
		} else {
			p.SetBufferSize(40 * time.Millisecond)
			cfg.Sound.SetHostConsumer(true)
			p.Play()
			audioPlayer = p
			defer func() {
				cfg.Sound.SetHostConsumer(false)
				_ = audioPlayer.Close()
			}()
		}
	}

	g := &guiGame{
		cfg:     cfg,
		rgba:    make([]byte, cfg.Width*cfg.Height*4),
		fbImg:   ebiten.NewImage(cfg.Width, cfg.Height),
		keyDown: make(map[ebiten.Key]bool),
		lastX:   -1,
		lastY:   -1,
	}

	err := ebiten.RunGame(g)
	if errors.Is(err, errGuestStopped) || errors.Is(err, ebiten.Termination) {
		return nil
	}
	return err
}

func boolU32(b bool) uint32 {
	if b {
		return 1
	}
	return 0
}

// Linux input-event-codes.h key mappings
var ebitenToLinuxKey = map[ebiten.Key]uint16{
	ebiten.KeyEscape:       1,
	ebiten.KeyDigit1:       2,
	ebiten.KeyDigit2:       3,
	ebiten.KeyDigit3:       4,
	ebiten.KeyDigit4:       5,
	ebiten.KeyDigit5:       6,
	ebiten.KeyDigit6:       7,
	ebiten.KeyDigit7:       8,
	ebiten.KeyDigit8:       9,
	ebiten.KeyDigit9:       10,
	ebiten.KeyDigit0:       11,
	ebiten.KeyMinus:        12,
	ebiten.KeyEqual:        13,
	ebiten.KeyBackspace:    14,
	ebiten.KeyTab:          15,
	ebiten.KeyQ:            16,
	ebiten.KeyW:            17,
	ebiten.KeyE:            18,
	ebiten.KeyR:            19,
	ebiten.KeyT:            20,
	ebiten.KeyY:            21,
	ebiten.KeyU:            22,
	ebiten.KeyI:            23,
	ebiten.KeyO:            24,
	ebiten.KeyP:            25,
	ebiten.KeyBracketLeft:  26,
	ebiten.KeyBracketRight: 27,
	ebiten.KeyEnter:        28,
	ebiten.KeyControlLeft:  29,
	ebiten.KeyA:            30,
	ebiten.KeyS:            31,
	ebiten.KeyD:            32,
	ebiten.KeyF:            33,
	ebiten.KeyG:            34,
	ebiten.KeyH:            35,
	ebiten.KeyJ:            36,
	ebiten.KeyK:            37,
	ebiten.KeyL:            38,
	ebiten.KeySemicolon:    39,
	ebiten.KeyQuote:        40,
	ebiten.KeyBackquote:    41,
	ebiten.KeyShiftLeft:    42,
	ebiten.KeyBackslash:    43,
	ebiten.KeyZ:            44,
	ebiten.KeyX:            45,
	ebiten.KeyC:            46,
	ebiten.KeyV:            47,
	ebiten.KeyB:            48,
	ebiten.KeyN:            49,
	ebiten.KeyM:            50,
	ebiten.KeyComma:        51,
	ebiten.KeyPeriod:       52,
	ebiten.KeySlash:        53,
	ebiten.KeyShiftRight:   54,
	ebiten.KeyAltLeft:      56,
	ebiten.KeySpace:        57,
	ebiten.KeyCapsLock:     58,
	ebiten.KeyF1:           59,
	ebiten.KeyF2:           60,
	ebiten.KeyF3:           61,
	ebiten.KeyF4:           62,
	ebiten.KeyF5:           63,
	ebiten.KeyF6:           64,
	ebiten.KeyF7:           65,
	ebiten.KeyF8:           66,
	ebiten.KeyF9:           67,
	ebiten.KeyF10:          68,
	ebiten.KeyF11:          87,
	ebiten.KeyF12:          88,
	ebiten.KeyControlRight: 97,
	ebiten.KeyAltRight:     100,
	ebiten.KeyHome:         102,
	ebiten.KeyArrowUp:      103,
	ebiten.KeyPageUp:       104,
	ebiten.KeyArrowLeft:    105,
	ebiten.KeyArrowRight:   106,
	ebiten.KeyEnd:          107,
	ebiten.KeyArrowDown:    108,
	ebiten.KeyPageDown:     109,
	ebiten.KeyInsert:       110,
	ebiten.KeyDelete:       111,
	ebiten.KeyMetaLeft:     125,
	ebiten.KeyMetaRight:    126,
}

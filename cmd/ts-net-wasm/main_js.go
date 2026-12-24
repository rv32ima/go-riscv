//go:build js && wasm

// ts-net-wasm builds a standalone browser WebAssembly Tailscale node that bridges
// raw Layer-2 Ethernet frames (from go-riscv's virtio-net eth0) directly to a
// Tailscale WireGuard/DERP userspace engine with built-in proxy-ARP and MagicDNS.
package main

import (
	"bytes"
	"context"
	"encoding/binary"
	"encoding/hex"
	"encoding/json"
	"fmt"
	"io"
	"net/netip"
	"os"
	"strings"
	"sync"
	"syscall/js"
	"time"

	"github.com/tailscale/wireguard-go/tun"
	"tailscale.com/control/controlclient"
	"tailscale.com/ipn"
	"tailscale.com/ipn/ipnauth"
	"tailscale.com/ipn/ipnlocal"
	"tailscale.com/ipn/store/mem"
	"tailscale.com/net/netns"
	"tailscale.com/net/tsdial"
	"tailscale.com/tsd"
	"tailscale.com/types/logid"
	"tailscale.com/wgengine"
)

var (
	defaultGuestMAC = [6]byte{0x02, 0xca, 0x70, 0x0d, 0x13, 0x37}
	gatewayMAC      = [6]byte{0x02, 0xca, 0x70, 0x0d, 0x00, 0x01}
)

// chanTUN implements wireguard-go's tun.Device backed by an L2 Ethernet bridge.
type chanTUN struct {
	txCh      chan []byte
	evCh      chan tun.Event
	closeCh   chan struct{}
	closeOnce sync.Once

	macMu    sync.RWMutex
	guestMAC [6]byte

	onEthRX func([]byte)
}

func newChanTUN(onEthRX func([]byte)) *chanTUN {
	ev := make(chan tun.Event, 4)
	ev <- tun.EventUp
	return &chanTUN{
		txCh:     make(chan []byte, 256),
		evCh:     ev,
		closeCh:  make(chan struct{}),
		guestMAC: defaultGuestMAC,
		onEthRX:  onEthRX,
	}
}

func (t *chanTUN) getGuestMAC() [6]byte {
	t.macMu.RLock()
	m := t.guestMAC
	t.macMu.RUnlock()
	return m
}

func (t *chanTUN) learnGuestMAC(src []byte) {
	if len(src) != 6 || (src[0]&1) != 0 {
		return
	}
	var m [6]byte
	copy(m[:], src)
	if m == ([6]byte{}) {
		return
	}
	t.macMu.Lock()
	t.guestMAC = m
	t.macMu.Unlock()
}

// PushEthTX accepts a raw L2 Ethernet frame transmitted by Linux eth0.
// ARP requests are answered immediately via proxy-ARP; IPv4/IPv6 payloads
// are forwarded into WireGuard's TUN read queue.
func (t *chanTUN) PushEthTX(frame []byte) {
	if len(frame) < 14 {
		return
	}
	t.learnGuestMAC(frame[6:12])
	ethType := binary.BigEndian.Uint16(frame[12:14])

	switch ethType {
	case 0x0806: // ARP
		if len(frame) < 42 {
			return
		}
		htype := binary.BigEndian.Uint16(frame[14:16])
		ptype := binary.BigEndian.Uint16(frame[16:18])
		oper := binary.BigEndian.Uint16(frame[20:22])
		if htype != 1 || ptype != 0x0800 || oper != 1 {
			return
		}
		// Skip gratuitous / DAD probes where sender IP == target IP.
		if bytes.Equal(frame[28:32], frame[38:42]) {
			return
		}
		reply := make([]byte, 42)
		copy(reply[0:6], frame[6:12])      // dst MAC = guest
		copy(reply[6:12], gatewayMAC[:])   // src MAC = virtual gateway
		binary.BigEndian.PutUint16(reply[12:14], 0x0806)
		binary.BigEndian.PutUint16(reply[14:16], 1)      // Ethernet
		binary.BigEndian.PutUint16(reply[16:18], 0x0800) // IPv4
		reply[18] = 6
		reply[19] = 4
		binary.BigEndian.PutUint16(reply[20:22], 2) // ARP reply
		copy(reply[22:28], gatewayMAC[:])           // sender MAC
		copy(reply[28:32], frame[38:42])            // sender IP = requested target IP
		copy(reply[32:38], frame[22:28])            // target MAC = guest
		copy(reply[38:42], frame[28:32])            // target IP = guest IP
		if t.onEthRX != nil {
			t.onEthRX(reply)
		}

	case 0x0800, 0x86dd: // IPv4 or IPv6
		payload := make([]byte, len(frame)-14)
		copy(payload, frame[14:])
		select {
		case t.txCh <- payload:
		default:
			// Drop if WireGuard is temporarily backed up.
		}
	}
}

func (t *chanTUN) File() *os.File { return nil }

func (t *chanTUN) Read(slab []byte, packets []tun.ReadPacket) (int, error) {
	if len(packets) == 0 {
		return 0, nil
	}
	select {
	case <-t.closeCh:
		return 0, io.EOF
	case pkt := <-t.txCh:
		const off = tun.ReadPacketSpacing
		if off+len(pkt) > len(slab) {
			return 0, nil
		}
		copy(slab[off:], pkt)
		packets[0] = tun.ReadPacket{
			Offset: off,
			Size:   len(pkt),
		}
		return 1, nil
	}
}

func (t *chanTUN) Write(bufs [][]byte, offset int) (int, error) {
	select {
	case <-t.closeCh:
		return 0, io.EOF
	default:
	}
	written := 0
	dstMAC := t.getGuestMAC()
	for _, buf := range bufs {
		if len(buf) <= offset {
			continue
		}
		pkt := buf[offset:]
		if len(pkt) < 1 {
			continue
		}
		var ethType uint16
		switch pkt[0] >> 4 {
		case 4:
			ethType = 0x0800
		case 6:
			ethType = 0x86dd
		default:
			continue
		}
		frame := make([]byte, 14+len(pkt))
		copy(frame[0:6], dstMAC[:])
		copy(frame[6:12], gatewayMAC[:])
		binary.BigEndian.PutUint16(frame[12:14], ethType)
		copy(frame[14:], pkt)
		if t.onEthRX != nil {
			t.onEthRX(frame)
		}
		written++
	}
	return written, nil
}

func (t *chanTUN) MTU() (int, error)        { return 1280, nil }
func (t *chanTUN) Name() (string, error)    { return "catmod0", nil }
func (t *chanTUN) Events() <-chan tun.Event { return t.evCh }
func (t *chanTUN) BatchSize() int           { return 1 }

func (t *chanTUN) Close() error {
	t.closeOnce.Do(func() {
		close(t.closeCh)
		close(t.evCh)
	})
	return nil
}

type jsStateStore struct {
	jsStorage js.Value
}

func (s *jsStateStore) ReadState(id ipn.StateKey) ([]byte, error) {
	v := s.jsStorage.Call("getState", string(id))
	if v.IsNull() || v.IsUndefined() || v.String() == "" {
		return nil, ipn.ErrStateNotExist
	}
	return hex.DecodeString(v.String())
}

func (s *jsStateStore) WriteState(id ipn.StateKey, bs []byte) error {
	s.jsStorage.Call("setState", string(id), hex.EncodeToString(bs))
	return nil
}

type netMapSnapshot struct {
	SelfName       string     `json:"selfName"`
	SelfIPv4       string     `json:"selfIPv4"`
	SelfAddresses  []string   `json:"selfAddresses"`
	MagicDNSSuffix string     `json:"magicDNSSuffix"`
	Peers          []peerInfo `json:"peers"`
}

type peerInfo struct {
	Name   string `json:"name"`
	IPv4   string `json:"ipv4"`
	Online bool   `json:"online"`
}

var stateNames = map[ipn.State]string{
	ipn.NoState:          "NoState",
	ipn.InUseOtherUser:   "InUseOtherUser",
	ipn.NeedsLogin:       "NeedsLogin",
	ipn.NeedsMachineAuth: "NeedsMachineAuth",
	ipn.Stopped:          "Stopped",
	ipn.Starting:         "Starting",
	ipn.Running:          "Running",
}

func invokeIfFn(obj js.Value, name string, args ...any) {
	if obj.IsUndefined() || obj.IsNull() {
		return
	}
	fn := obj.Get(name)
	if fn.Type() == js.TypeFunction {
		fn.Invoke(args...)
	}
}

func newTSBridge(cfg js.Value) map[string]any {
	netns.SetEnabled(false)

	var store ipn.StateStore = new(mem.Store)
	if s := cfg.Get("stateStorage"); !s.IsUndefined() && !s.IsNull() {
		store = &jsStateStore{jsStorage: s}
	}

	controlURL := ipn.DefaultControlURL
	if v := cfg.Get("controlURL"); v.Type() == js.TypeString && strings.TrimSpace(v.String()) != "" {
		controlURL = strings.TrimSpace(v.String())
	}

	authKey := ""
	if v := cfg.Get("authKey"); v.Type() == js.TypeString {
		authKey = strings.TrimSpace(v.String())
	}

	hostname := "catmod-riscv"
	if v := cfg.Get("hostname"); v.Type() == js.TypeString && strings.TrimSpace(v.String()) != "" {
		hostname = strings.TrimSpace(v.String())
	}

	callbacks := cfg
	logf := func(format string, args ...any) {
		msg := fmt.Sprintf(format, args...)
		invokeIfFn(callbacks, "onLog", msg)
	}

	ctun := newChanTUN(func(frame []byte) {
		arr := js.Global().Get("Uint8Array").New(len(frame))
		js.CopyBytesToJS(arr, frame)
		invokeIfFn(callbacks, "onEthRX", arr)
	})

	sys := tsd.NewSystem()
	sys.Set(store)
	dialer := &tsdial.Dialer{Logf: logf}
	dialer.SetBus(sys.Bus.Get())

	eng, err := wgengine.NewUserspaceEngine(logf, wgengine.Config{
		Tun:           ctun,
		Dialer:        dialer,
		SetSubsystem:  sys.Set,
		ControlKnobs:  sys.ControlKnobs(),
		HealthTracker: sys.HealthTracker.Get(),
		ExtraRootCAs:  sys.ExtraRootCAs,
		Metrics:       sys.UserMetricsRegistry(),
		EventBus:      sys.Bus.Get(),
	})
	if err != nil {
		return map[string]any{"error": fmt.Sprintf("wgengine: %v", err)}
	}
	sys.Set(eng)
	sys.Tun.Get().Start()

	privLogID, err := logid.NewPrivateID()
	if err != nil {
		return map[string]any{"error": fmt.Sprintf("logid: %v", err)}
	}
	lb, err := ipnlocal.NewLocalBackend(logf, privLogID.Public(), sys, controlclient.LoginEphemeral)
	if err != nil {
		return map[string]any{"error": fmt.Sprintf("localbackend: %v", err)}
	}

	emitNetMap := func() {
		nm := lb.NetMapWithPeers()
		if nm == nil {
			return
		}
		snap := netMapSnapshot{
			SelfName:       strings.TrimSuffix(nm.SelfName(), "."),
			MagicDNSSuffix: nm.MagicDNSSuffix(),
		}
		for _, pfx := range nm.GetAddresses().All() {
			a := pfx.Addr()
			snap.SelfAddresses = append(snap.SelfAddresses, a.String())
			if snap.SelfIPv4 == "" && a.Is4() {
				snap.SelfIPv4 = a.String()
			}
		}
		for _, p := range nm.Peers {
			name := strings.TrimSuffix(p.Name(), ".")
			if name == "" {
				name = p.Hostinfo().Hostname()
			}
			var ipv4 string
			for _, ap := range p.Addresses().All() {
				if ap.Addr().Is4() {
					ipv4 = ap.Addr().String()
					break
				}
			}
			if ipv4 == "" {
				continue
			}
			online := false
			if o, ok := p.Online().GetOk(); ok {
				online = o
			}
			snap.Peers = append(snap.Peers, peerInfo{
				Name:   name,
				IPv4:   ipv4,
				Online: online,
			})
		}
		if b, err := json.Marshal(snap); err == nil {
			invokeIfFn(callbacks, "onNetMap", string(b))
		}
	}

	lb.SetNotifyCallback(func(n ipn.Notify) {
		defer func() {
			if r := recover(); r != nil {
				invokeIfFn(callbacks, "onError", fmt.Sprint(r))
			}
		}()
		if n.State != nil {
			name := stateNames[*n.State]
			if name == "" {
				name = n.State.String()
			}
			invokeIfFn(callbacks, "onState", name)
			if *n.State == ipn.Running {
				emitNetMap()
			}
		}
		if n.BrowseToURL != nil && *n.BrowseToURL != "" {
			invokeIfFn(callbacks, "onAuthURL", *n.BrowseToURL)
		}
		if n.SelfChange != nil {
			emitNetMap()
		}
		if n.ErrMessage != nil && *n.ErrMessage != "" {
			invokeIfFn(callbacks, "onError", *n.ErrMessage)
		}
	})

	// Suppress unused import check if netip is referenced via nm.GetAddresses()
	var _ netip.Addr

	return map[string]any{
		"start": js.FuncOf(func(_ js.Value, _ []js.Value) any {
			go func() {
				err := lb.Start(ipn.Options{
					UpdatePrefs: &ipn.Prefs{
						ControlURL:  controlURL,
						RouteAll:    false,
						WantRunning: true,
						Hostname:    hostname,
					},
					AuthKey: authKey,
				})
				if err != nil {
					invokeIfFn(callbacks, "onError", fmt.Sprintf("start: %v", err))
				}
			}()
			return nil
		}),
		"login": js.FuncOf(func(_ js.Value, _ []js.Value) any {
			go lb.StartLoginInteractive(context.Background())
			return nil
		}),
		"logout": js.FuncOf(func(_ js.Value, _ []js.Value) any {
			go func() {
				ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
				defer cancel()
				_ = lb.Logout(ctx, ipnauth.Self)
			}()
			return nil
		}),
		"pushEthTX": js.FuncOf(func(_ js.Value, args []js.Value) any {
			if len(args) < 1 {
				return nil
			}
			n := args[0].Get("byteLength").Int()
			if n == 0 {
				return nil
			}
			buf := make([]byte, n)
			js.CopyBytesToGo(buf, args[0])
			ctun.PushEthTX(buf)
			return nil
		}),
	}
}

func main() {
	js.Global().Set("newTSBridge", js.FuncOf(func(_ js.Value, args []js.Value) any {
		if len(args) < 1 {
			return map[string]any{"error": "newTSBridge requires config object"}
		}
		return newTSBridge(args[0])
	}))
	select {}
}

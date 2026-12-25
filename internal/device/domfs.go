package device

import (
	"encoding/base64"
	"encoding/json"
	"fmt"
	"sort"
	"strconv"
	"strings"
	"sync"
)

// Static inode numbers for /dom mounted via virtiofs.
const (
	inoRoot         uint64 = 1
	inoReadme       uint64 = 2
	inoTitle        uint64 = 3
	inoCalm         uint64 = 5
	inoGuestbook    uint64 = 6
	inoThemeDir     uint64 = 10
	inoThemeAccent  uint64 = 11
	inoThemeBg      uint64 = 12
	inoShaderDir    uint64 = 20
	inoShaderPreset uint64 = 21
	inoShaderGlitch uint64 = 22
	inoShaderWarp   uint64 = 23
	inoShaderScan   uint64 = 24
	inoShaderSpeed  uint64 = 25
	inoShaderHue    uint64 = 26
	inoShaderFrag   uint64 = 27
	inoShimejiDir   uint64 = 30
	inoShimejiCount uint64 = 31
	inoWindowsDir   uint64 = 40
	inoAssetsDir    uint64 = 50
	inoFirstWindow  uint64 = 100
	inoFirstAsset   uint64 = 10000
)

const domFSReadme = `catmod.ing /dom (virtiofs)

live mirror of the browser page. writes update the page immediately.

  /dom/title              document.title
  /dom/calm               0 or 1 (reduced motion)
  /dom/guestbook          cat entries, or echo "name: msg" > /dom/guestbook
  /dom/theme/accent       css --accent hex color
  /dom/theme/bg           css --bg hex color
  /dom/shader/preset      seattle | bios | rv64 | acid | crt | calm
  /dom/shader/glitch      0.00 .. 1.00
  /dom/shader/warp        0.00 .. 1.00
  /dom/shader/scanlines   0.00 .. 1.00
  /dom/shader/speed       0.00 .. 1.00
  /dom/shader/hue         0.00 .. 1.00
  /dom/shader/frag.glsl   webgl2 glsl es 3.00 fragment shader
  /dom/shimeji/count      desktop pets (0..32)
  /dom/windows/<name>     live windows (ls, cat, echo > new, rm)
  /dom/assets/<name>      lazy-loaded app blobs (fetched on demand via /dev/dom0)
`

type domAsset struct {
	ino  uint64
	name string
	data []byte
}

type domWindow struct {
	ino     uint64
	name    string
	id      string
	title   string
	body    string
	builtin bool
}

// DOMFS is a live, bidirectional virtual filesystem mirroring the host browser webpage.
type DOMFS struct {
	mu      sync.Mutex
	onEvent func(string)

	title        string
	calm         bool
	guestbook    string
	accent       string
	bg           string
	shaderPreset string
	shaderGlitch float64
	shaderWarp   float64
	shaderScan   float64
	shaderSpeed  float64
	shaderHue    float64
	shaderFrag   string
	shimejiCount int

	nextWinIno uint64
	winByIno   map[uint64]*domWindow
	winByName  map[string]*domWindow

	nextAssetIno uint64
	assetByIno   map[uint64]*domAsset
	assetByName  map[string]*domAsset

	// Per-inode staged write buffers (committed on FUSE_FLUSH / FUSE_RELEASE)
	staged map[uint64][]byte
	dirty  map[uint64]bool
}

// NewDOMFS creates a DOMFS initialized with catmod.ing's default state.
func NewDOMFS(onEvent func(string)) *DOMFS {
	d := &DOMFS{
		onEvent:      onEvent,
		title:        "catmod.ing",
		guestbook:    "# catmod.ing guestbook.txt (syncing...)\n",
		accent:       "#F5A9B8",
		bg:           "#0d0d0f",
		shaderPreset: "seattle",
		shaderGlitch: 0.14,
		shaderWarp:   0.35,
		shaderScan:   0.45,
		shaderSpeed:  0.35,
		shaderHue:    0.0,
		shaderFrag:   "// live fragment shader syncs from browser on boot\n",
		shimejiCount: 2,
		nextWinIno:   inoFirstWindow,
		winByIno:     make(map[uint64]*domWindow),
		winByName:    make(map[string]*domWindow),
		nextAssetIno: inoFirstAsset,
		assetByIno:   make(map[uint64]*domAsset),
		assetByName:  make(map[string]*domAsset),
		staged:       make(map[uint64][]byte),
		dirty:        make(map[uint64]bool),
	}
	return d
}

// PutAsset mounts an immutable binary asset at /dom/assets/<name> for lazy-loaded apps.
func (d *DOMFS) PutAsset(name string, data []byte) {
	if name == "" || strings.Contains(name, "/") {
		return
	}
	cp := make([]byte, len(data))
	copy(cp, data)
	d.mu.Lock()
	defer d.mu.Unlock()
	if existing, ok := d.assetByName[name]; ok {
		existing.data = cp
		return
	}
	a := &domAsset{
		ino:  d.nextAssetIno,
		name: name,
		data: cp,
	}
	d.nextAssetIno++
	d.assetByIno[a.ino] = a
	d.assetByName[name] = a
}

// DOMSyncPayload is pushed from the host browser whenever UI state changes.
type DOMSyncPayload struct {
	Title        *string  `json:"title,omitempty"`
	Calm         *bool    `json:"calm,omitempty"`
	Guestbook    *string  `json:"guestbook,omitempty"`
	Accent       *string  `json:"accent,omitempty"`
	Bg           *string  `json:"bg,omitempty"`
	ShaderPreset *string  `json:"shaderPreset,omitempty"`
	ShaderGlitch *float64 `json:"shaderGlitch,omitempty"`
	ShaderWarp   *float64 `json:"shaderWarp,omitempty"`
	ShaderScan   *float64 `json:"shaderScanlines,omitempty"`
	ShaderSpeed  *float64 `json:"shaderSpeed,omitempty"`
	ShaderHue    *float64 `json:"shaderHue,omitempty"`
	ShaderFrag   *string  `json:"shaderFrag,omitempty"`
	ShimejiCount *int     `json:"shimejiCount,omitempty"`
	Windows      []struct {
		ID      string `json:"id"`
		Name    string `json:"name"`
		Title   string `json:"title"`
		Body    string `json:"body"`
		Builtin bool   `json:"builtin"`
	} `json:"windows,omitempty"`
}

// SyncFromJSON updates the virtual filesystem snapshot from the browser UI.
func (d *DOMFS) SyncFromJSON(raw []byte) error {
	var p DOMSyncPayload
	if err := json.Unmarshal(raw, &p); err != nil {
		return err
	}
	d.mu.Lock()
	defer d.mu.Unlock()

	if p.Title != nil {
		d.title = *p.Title
	}
	if p.Calm != nil {
		d.calm = *p.Calm
	}
	if p.Guestbook != nil {
		d.guestbook = *p.Guestbook
	}
	if p.Accent != nil {
		d.accent = *p.Accent
	}
	if p.Bg != nil {
		d.bg = *p.Bg
	}
	if p.ShaderPreset != nil {
		d.shaderPreset = *p.ShaderPreset
	}
	if p.ShaderGlitch != nil {
		d.shaderGlitch = *p.ShaderGlitch
	}
	if p.ShaderWarp != nil {
		d.shaderWarp = *p.ShaderWarp
	}
	if p.ShaderScan != nil {
		d.shaderScan = *p.ShaderScan
	}
	if p.ShaderSpeed != nil {
		d.shaderSpeed = *p.ShaderSpeed
	}
	if p.ShaderHue != nil {
		d.shaderHue = *p.ShaderHue
	}
	if p.ShaderFrag != nil {
		d.shaderFrag = *p.ShaderFrag
	}
	if p.ShimejiCount != nil {
		d.shimejiCount = *p.ShimejiCount
	}
	if p.Windows != nil {
		seen := make(map[string]bool, len(p.Windows))
		for _, w := range p.Windows {
			name := sanitizeWinName(w.Name)
			if name == "" {
				continue
			}
			seen[name] = true
			if existing, ok := d.winByName[name]; ok {
				existing.id = w.ID
				existing.title = w.Title
				if !d.dirty[existing.ino] {
					existing.body = w.Body
				}
				existing.builtin = w.Builtin
			} else {
				ino := d.nextWinIno
				d.nextWinIno++
				nw := &domWindow{
					ino:     ino,
					name:    name,
					id:      w.ID,
					title:   w.Title,
					body:    w.Body,
					builtin: w.Builtin,
				}
				d.winByName[name] = nw
				d.winByIno[ino] = nw
			}
		}
		for name, w := range d.winByName {
			if !seen[name] && !d.dirty[w.ino] {
				delete(d.winByName, name)
				delete(d.winByIno, w.ino)
			}
		}
	}
	return nil
}

func sanitizeWinName(s string) string {
	s = strings.TrimSpace(s)
	s = strings.ReplaceAll(s, "/", "_")
	if s == "" || s == "." || s == ".." {
		return ""
	}
	return s
}

func (d *DOMFS) emit(obj map[string]any) {
	if d.onEvent == nil {
		return
	}
	b, err := json.Marshal(obj)
	if err == nil {
		d.onEvent(string(b))
	}
}

type fsEntry struct {
	ino   uint64
	name  string
	isDir bool
	mode  uint32
	size  uint64
}

func (d *DOMFS) isDirLocked(ino uint64) bool {
	switch ino {
	case inoRoot, inoThemeDir, inoShaderDir, inoShimejiDir, inoWindowsDir, inoAssetsDir:
		return true
	default:
		return false
	}
}

func (d *DOMFS) readContentLocked(ino uint64) ([]byte, bool) {
	if buf, ok := d.staged[ino]; ok && d.dirty[ino] {
		return buf, true
	}
	switch ino {
	case inoReadme:
		return []byte(domFSReadme), true
	case inoTitle:
		return []byte(d.title + "\n"), true
	case inoCalm:
		if d.calm {
			return []byte("1\n"), true
		}
		return []byte("0\n"), true
	case inoGuestbook:
		if strings.HasSuffix(d.guestbook, "\n") {
			return []byte(d.guestbook), true
		}
		return []byte(d.guestbook + "\n"), true
	case inoThemeAccent:
		return []byte(d.accent + "\n"), true
	case inoThemeBg:
		return []byte(d.bg + "\n"), true
	case inoShaderPreset:
		return []byte(d.shaderPreset + "\n"), true
	case inoShaderGlitch:
		return []byte(fmt.Sprintf("%.2f\n", d.shaderGlitch)), true
	case inoShaderWarp:
		return []byte(fmt.Sprintf("%.2f\n", d.shaderWarp)), true
	case inoShaderScan:
		return []byte(fmt.Sprintf("%.2f\n", d.shaderScan)), true
	case inoShaderSpeed:
		return []byte(fmt.Sprintf("%.2f\n", d.shaderSpeed)), true
	case inoShaderHue:
		return []byte(fmt.Sprintf("%.2f\n", d.shaderHue)), true
	case inoShaderFrag:
		return []byte(d.shaderFrag), true
	case inoShimejiCount:
		return []byte(fmt.Sprintf("%d\n", d.shimejiCount)), true
	default:
		if a, ok := d.assetByIno[ino]; ok {
			return a.data, true
		}
		if w, ok := d.winByIno[ino]; ok {
			if w.body != "" {
				if strings.HasSuffix(w.body, "\n") {
					return []byte(w.body), true
				}
				return []byte(w.body + "\n"), true
			}
			return []byte(fmt.Sprintf("window: %s\nid: %s\n", w.title, w.id)), true
		}
		return nil, false
	}
}

func (d *DOMFS) attrLocked(ino uint64) (fsEntry, bool) {
	if d.isDirLocked(ino) {
		return fsEntry{ino: ino, isDir: true, mode: 0o040755, size: 0}, true
	}
	if ino == inoReadme {
		return fsEntry{ino: ino, isDir: false, mode: 0o100444, size: uint64(len(domFSReadme))}, true
	}
	if a, ok := d.assetByIno[ino]; ok {
		return fsEntry{ino: ino, isDir: false, mode: 0o100444, size: uint64(len(a.data))}, true
	}
	data, ok := d.readContentLocked(ino)
	if !ok {
		return fsEntry{}, false
	}
	return fsEntry{ino: ino, isDir: false, mode: 0o100644, size: uint64(len(data))}, true
}

func (d *DOMFS) listDirLocked(ino uint64) ([]fsEntry, bool) {
	var out []fsEntry
	add := func(name string, childIno uint64) {
		if a, ok := d.attrLocked(childIno); ok {
			a.name = name
			out = append(out, a)
		}
	}
	switch ino {
	case inoRoot:
		add("README", inoReadme)
		add("title", inoTitle)
		add("calm", inoCalm)
		add("guestbook", inoGuestbook)
		add("theme", inoThemeDir)
		add("shader", inoShaderDir)
		add("shimeji", inoShimejiDir)
		add("windows", inoWindowsDir)
		add("assets", inoAssetsDir)
		return out, true
	case inoAssetsDir:
		names := make([]string, 0, len(d.assetByName))
		for name := range d.assetByName {
			names = append(names, name)
		}
		sort.Strings(names)
		for _, name := range names {
			a := d.assetByName[name]
			add(name, a.ino)
		}
		return out, true
	case inoThemeDir:
		add("accent", inoThemeAccent)
		add("bg", inoThemeBg)
		return out, true
	case inoShaderDir:
		add("preset", inoShaderPreset)
		add("glitch", inoShaderGlitch)
		add("warp", inoShaderWarp)
		add("scanlines", inoShaderScan)
		add("speed", inoShaderSpeed)
		add("hue", inoShaderHue)
		add("frag.glsl", inoShaderFrag)
		return out, true
	case inoShimejiDir:
		add("count", inoShimejiCount)
		return out, true
	case inoWindowsDir:
		names := make([]string, 0, len(d.winByName))
		for name := range d.winByName {
			names = append(names, name)
		}
		sort.Strings(names)
		for _, name := range names {
			w := d.winByName[name]
			add(name, w.ino)
		}
		return out, true
	default:
		return nil, false
	}
}

func (d *DOMFS) Lookup(parent uint64, name string) (fsEntry, bool) {
	d.mu.Lock()
	defer d.mu.Unlock()
	entries, ok := d.listDirLocked(parent)
	if !ok {
		return fsEntry{}, false
	}
	for _, e := range entries {
		if e.name == name {
			return e, true
		}
	}
	return fsEntry{}, false
}

func (d *DOMFS) GetAttr(ino uint64) (fsEntry, bool) {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.attrLocked(ino)
}

func (d *DOMFS) ReadDir(ino uint64) ([]fsEntry, bool) {
	d.mu.Lock()
	defer d.mu.Unlock()
	return d.listDirLocked(ino)
}

func (d *DOMFS) Read(ino uint64, offset uint64, maxLen uint32) ([]byte, bool) {
	d.mu.Lock()
	defer d.mu.Unlock()
	data, ok := d.readContentLocked(ino)
	if !ok {
		return nil, false
	}
	if offset >= uint64(len(data)) {
		return nil, true
	}
	end := offset + uint64(maxLen)
	if end > uint64(len(data)) {
		end = uint64(len(data))
	}
	res := make([]byte, end-offset)
	copy(res, data[offset:end])
	return res, true
}

func (d *DOMFS) Truncate(ino uint64, size uint64) (fsEntry, int32) {
	d.mu.Lock()
	defer d.mu.Unlock()
	if ino == inoReadme || d.isDirLocked(ino) {
		return fsEntry{}, -13 // EACCES
	}
	cur, ok := d.readContentLocked(ino)
	if !ok {
		return fsEntry{}, -2 // ENOENT
	}
	if size == 0 {
		d.staged[ino] = []byte{}
	} else if size < uint64(len(cur)) {
		buf := make([]byte, size)
		copy(buf, cur[:size])
		d.staged[ino] = buf
	} else {
		buf := make([]byte, size)
		copy(buf, cur)
		d.staged[ino] = buf
	}
	// Do not mark dirty until an actual Write arrives (prevents O_TRUNC from emitting empty values).
	a, _ := d.attrLocked(ino)
	return a, 0
}

func (d *DOMFS) Write(ino uint64, offset uint64, data []byte) (uint32, int32) {
	d.mu.Lock()
	defer d.mu.Unlock()
	if ino == inoReadme || d.isDirLocked(ino) {
		return 0, -13 // EACCES
	}
	var cur []byte
	if staged, ok := d.staged[ino]; ok {
		cur = staged
	} else {
		var ok bool
		cur, ok = d.readContentLocked(ino)
		if !ok {
			return 0, -2 // ENOENT
		}
		tmp := make([]byte, len(cur))
		copy(tmp, cur)
		cur = tmp
	}
	end := offset + uint64(len(data))
	if end > 512*1024 {
		return 0, -27 // EFBIG
	}
	if end > uint64(len(cur)) {
		grown := make([]byte, end)
		copy(grown, cur)
		cur = grown
	}
	copy(cur[offset:end], data)
	d.staged[ino] = cur
	d.dirty[ino] = true
	return uint32(len(data)), 0
}

func (d *DOMFS) Flush(ino uint64) {
	d.mu.Lock()
	if !d.dirty[ino] {
		d.mu.Unlock()
		return
	}
	raw := d.staged[ino]
	delete(d.staged, ino)
	delete(d.dirty, ino)

	val := strings.TrimSpace(string(raw))
	var ev map[string]any

	switch ino {
	case inoTitle:
		if val != "" {
			d.title = val
			ev = map[string]any{"op": "title", "title": val}
		}
	case inoCalm:
		if val == "" {
			break
		}
		active := val == "1" || strings.EqualFold(val, "true") || strings.EqualFold(val, "on")
		d.calm = active
		if active {
			ev = map[string]any{"op": "calm"}
		} else {
			ev = map[string]any{"op": "shader_preset", "preset": d.shaderPreset}
		}
	case inoGuestbook:
		if val != "" {
			name := "rv64gc"
			msg := val
			if idx := strings.IndexByte(val, ':'); idx > 0 && idx < 28 {
				cand := strings.TrimSpace(val[:idx])
				rest := strings.TrimSpace(val[idx+1:])
				if cand != "" && rest != "" {
					name = cand
					msg = rest
				}
			}
			ev = map[string]any{"op": "guestbook_sign", "name": name, "message": msg}
		}
	case inoThemeAccent:
		if val != "" {
			if !strings.HasPrefix(val, "#") {
				val = "#" + val
			}
			d.accent = val
			ev = map[string]any{"op": "theme", "accent": d.accent, "bg": d.bg}
		}
	case inoThemeBg:
		if val != "" {
			if !strings.HasPrefix(val, "#") {
				val = "#" + val
			}
			d.bg = val
			ev = map[string]any{"op": "theme", "accent": d.accent, "bg": d.bg}
		}
	case inoShaderPreset:
		if val == "kitty" {
			val = "seattle"
		}
		switch val {
		case "seattle", "bios", "rv64", "acid", "crt", "calm":
			d.shaderPreset = val
			ev = map[string]any{"op": "shader_preset", "preset": val}
		}
	case inoShaderGlitch, inoShaderWarp, inoShaderScan, inoShaderSpeed, inoShaderHue:
		if f, err := strconv.ParseFloat(val, 64); err == nil {
			if f < 0 {
				f = 0
			}
			if f > 1 {
				f = 1
			}
			var key string
			switch ino {
			case inoShaderGlitch:
				d.shaderGlitch, key = f, "glitch"
			case inoShaderWarp:
				d.shaderWarp, key = f, "warp"
			case inoShaderScan:
				d.shaderScan, key = f, "scanlines"
			case inoShaderSpeed:
				d.shaderSpeed, key = f, "speed"
			case inoShaderHue:
				d.shaderHue, key = f, "hue"
			}
			ev = map[string]any{"op": "shader", "key": key, "val": f}
		}
	case inoShaderFrag:
		src := string(raw)
		if strings.TrimSpace(src) != "" {
			d.shaderFrag = src
			ev = map[string]any{
				"op":  "shader_frag",
				"b64": base64.StdEncoding.EncodeToString([]byte(src)),
			}
		}
	case inoShimejiCount:
		if n, err := strconv.Atoi(val); err == nil {
			if n < 0 {
				n = 0
			}
			if n > 32 {
				n = 32
			}
			d.shimejiCount = n
			ev = map[string]any{"op": "shimeji", "action": "set", "count": n}
		}
	default:
		if w, ok := d.winByIno[ino]; ok {
			w.body = string(raw)
			ev = map[string]any{
				"op":    "window_upsert",
				"id":    w.id,
				"name":  w.name,
				"title": w.title,
				"b64":   base64.StdEncoding.EncodeToString([]byte(w.body)),
			}
		}
	}
	d.mu.Unlock()

	if ev != nil {
		d.emit(ev)
	}
}

func (d *DOMFS) Create(parent uint64, name string) (fsEntry, int32) {
	d.mu.Lock()
	defer d.mu.Unlock()
	// Allow O_CREAT opening existing writable virtual files (e.g., `cp acid.glsl /dom/shader/frag.glsl`).
	if parent != inoWindowsDir {
		if entries, ok := d.listDirLocked(parent); ok {
			for _, e := range entries {
				if e.name == name && !e.isDir && e.ino != inoReadme {
					d.staged[e.ino] = []byte{}
					return e, 0
				}
			}
		}
		return fsEntry{}, -13 // EACCES
	}
	clean := sanitizeWinName(name)
	if clean == "" {
		return fsEntry{}, -22 // EINVAL
	}
	if existing, ok := d.winByName[clean]; ok {
		d.staged[existing.ino] = []byte{}
		a, _ := d.attrLocked(existing.ino)
		return a, 0
	}
	ino := d.nextWinIno
	d.nextWinIno++
	w := &domWindow{
		ino:   ino,
		name:  clean,
		id:    "vfs-" + clean,
		title: clean,
		body:  "",
	}
	d.winByName[clean] = w
	d.winByIno[ino] = w
	d.staged[ino] = []byte{}
	a, _ := d.attrLocked(ino)
	return a, 0
}

func (d *DOMFS) Unlink(parent uint64, name string) int32 {
	d.mu.Lock()
	if parent != inoWindowsDir {
		d.mu.Unlock()
		return -13 // EACCES
	}
	w, ok := d.winByName[name]
	if !ok {
		d.mu.Unlock()
		return -2 // ENOENT
	}
	id := w.id
	delete(d.winByName, name)
	delete(d.winByIno, w.ino)
	delete(d.staged, w.ino)
	delete(d.dirty, w.ino)
	d.mu.Unlock()

	d.emit(map[string]any{"op": "window_close", "id": id, "name": name})
	return 0
}

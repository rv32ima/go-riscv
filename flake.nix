{
  description = "go-riscv: RV64GC emulator aiming for graphical Linux";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    riscv-tests = {
      url = "git+https://github.com/riscv-software-src/riscv-tests?submodules=1";
      flake = false;
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      riscv-tests,
    }:
    let
      linuxPkgs = nixpkgs.legacyPackages.x86_64-linux;
      rv64Embedded = linuxPkgs.pkgsCross.riscv64-embedded;
      rv64Linux = linuxPkgs.pkgsCross.riscv64;

      riscvTestsPkg = linuxPkgs.stdenv.mkDerivation {
        pname = "riscv-tests-isa";
        version = "0-unstable";
        src = riscv-tests;

        nativeBuildInputs = [
          linuxPkgs.gnumake
          linuxPkgs.which
          rv64Embedded.buildPackages.gcc
        ];

        dontConfigure = true;

        buildPhase = ''
          runHook preBuild
          make -C isa -j$NIX_BUILD_CORES \
            XLEN=64 \
            RISCV_PREFIX=riscv64-none-elf- \
            rv64ui rv64um rv64ua rv64uf rv64ud rv64uc rv64mi rv64si
          runHook postBuild
        '';

        installPhase = ''
          runHook preInstall
          mkdir -p $out/share/riscv-tests/isa
          cp isa/rv64*-p-* isa/rv64*-v-* $out/share/riscv-tests/isa/ || true
          rm -f $out/share/riscv-tests/isa/*.dump $out/share/riscv-tests/isa/*.d
          runHook postInstall
        '';

        dontFixup = true;
      };

      opensbiPkg = rv64Linux.opensbi;

      # Lean RV64GC kernel built from mainline defconfig + simpledrm/virtio built-in,
      # trimming slow unused subsystems (PCI/USB/Btrfs/CAN/NFS/Radeon) for fast boot.
      kernelSrc = linuxPkgs.linux_6_18.src;
      linuxKernelPkg = linuxPkgs.stdenv.mkDerivation {
        pname = "go-riscv-linux";
        version = linuxPkgs.linux_6_18.version;
        src = kernelSrc;

        nativeBuildInputs = [
          linuxPkgs.bc
          linuxPkgs.bison
          linuxPkgs.flex
          linuxPkgs.gnumake
          linuxPkgs.perl
          linuxPkgs.python3
          linuxPkgs.openssl
          rv64Linux.buildPackages.gcc
        ];

        dontConfigure = true;

        buildPhase = ''
          runHook preBuild
          patchShebangs scripts/
          export ARCH=riscv
          export CROSS_COMPILE=riscv64-unknown-linux-gnu-
          make defconfig
          bash scripts/config \
            -e PRINTK \
            -e EARLY_PRINTK \
            -e SERIAL_8250 \
            -e SERIAL_8250_CONSOLE \
            -e SERIAL_OF_PLATFORM \
            -e HVC_RISCV_SBI \
            -e POWER_RESET_SYSCON_POWEROFF \
            -e POWER_RESET_SYSCON \
            -e SYSCON_REBOOT_MODE \
            -e DEVTMPFS \
            -e DEVTMPFS_MOUNT \
            -e TMPFS \
            -e EXT4_FS \
            -e SQUASHFS \
            -e BLK_DEV_INITRD \
            -e UNIX98_PTYS \
            -e VIRTIO \
            -e VIRTIO_MMIO \
            -e VIRTIO_BLK \
            -e VIRTIO_INPUT \
            -e INPUT_EVDEV \
            -e SOUND \
            -e SND \
            -e SND_PCM \
            -e SND_VIRTIO \
            -e DRM \
            -e DRM_SIMPLEDRM \
            -e DRM_FBDEV_EMULATION \
            -e FB \
            -e FRAMEBUFFER_CONSOLE \
            -e VT \
            -e VT_CONSOLE \
            -d DEBUG_INFO \
            -d MODULES \
            -d PCI \
            -d USB_SUPPORT \
            -d BTRFS_FS \
            -d NFS_FS \
            -d CAN \
            -d MMC \
            -d WLAN \
            -d DRM_RADEON \
            -d DRM_NOUVEAU \
            -d DRM_AMDGPU \
            -d IP_VS \
            -d KVM
          make olddefconfig
          make -j$NIX_BUILD_CORES Image
          runHook postBuild
        '';

        installPhase = ''
          runHook preInstall
          mkdir -p $out
          cp arch/riscv/boot/Image $out/Image
          cp .config $out/config
          runHook postInstall
        '';

        dontFixup = true;
      };

      # Ultra-lean RV64GC Linux 6.18 kernel specifically for browser WASM (~1.5 MB gzipped, ~2-4s boot).
      webKernelPkg = linuxPkgs.stdenv.mkDerivation {
        pname = "go-riscv-linux-web";
        version = linuxPkgs.linux_6_18.version;
        src = kernelSrc;

        nativeBuildInputs = [
          linuxPkgs.bc
          linuxPkgs.bison
          linuxPkgs.flex
          linuxPkgs.gnumake
          linuxPkgs.perl
          linuxPkgs.python3
          rv64Linux.buildPackages.gcc
        ];

        dontConfigure = true;

        buildPhase = ''
          runHook preBuild
          patchShebangs scripts/
          export ARCH=riscv
          export CROSS_COMPILE=riscv64-unknown-linux-gnu-
          make tinyconfig
          bash scripts/config \
            -e 64BIT \
            -e ARCH_RV64I \
            -e CMODEL_MEDANY \
            -e MMU \
            -e FPU \
            -e RISCV_ISA_C \
            -e RISCV_ISA_A \
            -e RISCV_ISA_M \
            -e SOC_VIRT \
            -e OF \
            -e OF_EARLY_FLATTREE \
            -e RISCV_SBI \
            -e RISCV_SBI_V01 \
            -e RISCV_INTC \
            -e SIFIVE_PLIC \
            -e RISCV_TIMER \
            -e PRINTK \
            -e EARLY_PRINTK \
            -e TTY \
            -e SERIAL_8250 \
            -e SERIAL_8250_CONSOLE \
            -e SERIAL_OF_PLATFORM \
            -e SERIAL_EARLYCON \
            -e RISCV_SBI_EARLYCON \
            -e HVC_RISCV_SBI \
            -e BINFMT_ELF \
            -e BINFMT_SCRIPT \
            -e BLK_DEV_INITRD \
            -e RD_GZIP \
            -e PROC_FS \
            -e SYSFS \
            -e TMPFS \
            -e DEVTMPFS \
            -e DEVTMPFS_MOUNT \
            -e SHMEM \
            -e UNIX98_PTYS \
            -e MULTIUSER \
            -e FUTEX \
            -e EPOLL \
            -e SIGNALFD \
            -e TIMERFD \
            -e EVENTFD \
            -e POSIX_TIMERS \
            -e SYSVIPC \
            -e ADVISE_SYSCALLS \
            -e POWER_RESET \
            -e POWER_RESET_SYSCON \
            -e POWER_RESET_SYSCON_POWEROFF \
            -e SYSCON_REBOOT_MODE \
            -e CC_OPTIMIZE_FOR_SIZE \
            -e CRYPTO_MANAGER_DISABLE_TESTS \
            -e NO_HZ_IDLE \
            -e HIGH_RES_TIMERS \
            -e VIRTIO \
            -e VIRTIO_MENU \
            -e VIRTIO_MMIO \
            -e FUSE_FS \
            -e VIRTIO_FS \
            -e NET \
            -e INET \
            -e UNIX \
            -e PACKET \
            -e NETDEVICES \
            -e NET_CORE \
            -e VIRTIO_NET \
            -d HZ_PERIODIC \
            -d SMP \
            -d MODULES \
            -d DEBUG_INFO \
            -d BLOCK
          make olddefconfig
          make -j$NIX_BUILD_CORES Image
          runHook postBuild
        '';

        installPhase = ''
          runHook preInstall
          mkdir -p $out
          cp arch/riscv/boot/Image $out/Image
          cp .config $out/config
          runHook postInstall
        '';

        dontFixup = true;
      };

      # Minimal busybox initramfs using the cached riscv64 glibc toolchain closure.
      rv64Busybox = rv64Linux.busybox;
      # Passwordless Dropbear SSH server for the in-browser Tailscale VM:
      # maps any unknown username to root (blank password) so `ssh catmod-riscv` works w zero prompts!
      rv64Dropbear = rv64Linux.dropbear.overrideAttrs (old: {
        postPatch = (old.postPatch or "") + ''
          substituteInPlace src/svr-auth.c \
            --replace-fail 'fill_passwd(username);' \
                           'fill_passwd(username); if (!ses.authstate.pw_name) fill_passwd("root");'
          substituteInPlace src/svr-chansession.c \
            --replace-fail 'login_alloc_entry(chansess->pid, ses.authstate.username,' \
                           'login_alloc_entry(chansess->pid, ses.authstate.pw_name,'
        '';
      });
      initramfsClosure = linuxPkgs.closureInfo { rootPaths = [ rv64Busybox ]; };
      webClosure = linuxPkgs.closureInfo { rootPaths = [ rv64Busybox rv64Dropbear ]; };
      initramfsPkg = linuxPkgs.runCommand "go-riscv-initramfs" {
        nativeBuildInputs = [
          linuxPkgs.cpio
        ];
      } ''
        mkdir -p root/{bin,sbin,etc,proc,sys,dev,tmp,usr/bin,usr/sbin,nix/store}
        while IFS= read -r p; do
          cp -a "$p" "root$p"
        done < ${initramfsClosure}/store-paths

        ln -s ${rv64Busybox}/bin/busybox root/bin/busybox
        for cmd in sh ash ls cat echo mount mkdir ps uname free poweroff reboot dmesg clear sleep fbset hexdump lsblk blkid; do
          ln -s busybox root/bin/$cmd
        done
        cat > root/init << 'EOF'
#!/bin/sh
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
echo ""
echo "=== booted RV64GC Linux on go-riscv!! ==="
uname -a
ls -la /dev/dri /dev/fb* /dev/vd* /dev/input 2>/dev/null || true
exec /bin/sh
EOF
        chmod +x root/init
        mkdir -p $out
        (cd root && find . | cpio -H newc -o) > $out/initramfs.cpio
      '';

      # Declarative Bad Apple!! RLE stream + RV64GC X11 player
      badAppleVideo = linuxPkgs.fetchurl {
        name = "bad-apple.mp4";
        url = "https://archive.org/download/TouhouBadApple/Touhou%20-%20Bad%20Apple.mp4";
        hash = "sha256-C1509mB60VYr2r2MlTF2hfqDuBFxbR26Dc479nGXUtM=";
      };

      badAppleData = linuxPkgs.runCommand "go-riscv-badapple-data" {
        nativeBuildInputs = [
          linuxPkgs.ffmpeg-headless
          linuxPkgs.python3
        ];
      } ''
        mkdir -p $out/share/badapple
        ffmpeg -i ${badAppleVideo} -vf "fps=30,scale=480:360:flags=bicubic,format=gray" -f rawvideo -pix_fmt gray -v error - \
          | python3 ${./guest/badapple/encode.py} 480 360 30 $out/share/badapple/badapple.bin
        ffmpeg -i ${badAppleVideo} -vn -ac 2 -ar 44100 -f s16le -v error $out/share/badapple/badapple.pcm
      '';

      badApplePlayer = rv64Linux.stdenv.mkDerivation {
        pname = "badapple";
        version = "0.2.0";
        src = ./guest/badapple;
        buildInputs = [
          rv64Linux.libx11
          rv64Linux.libxext
          rv64Linux.alsa-lib
        ];
        dontConfigure = true;
        buildPhase = ''
          $CC -O3 -Wall -Wextra -pthread badapple.c -lX11 -lXext -lasound -o badapple
        '';
        installPhase = ''
          mkdir -p $out/bin
          cp badapple $out/bin/badapple
        '';
      };

      # Graphical X11 desktop ext4 disk image (Xorg + modesetting + evdev + twm + xterm + xeyes + xclock + badapple).
      desktopPkgs = [
        rv64Busybox
        rv64Linux.xorg-server
        rv64Linux.xf86-video-fbdev
        rv64Linux.xf86-input-evdev
        rv64Linux.tab-window-manager
        rv64Linux.xterm
        rv64Linux.xeyes
        rv64Linux.xclock
        rv64Linux.xsetroot
        rv64Linux.font-misc-misc
        rv64Linux.font-cursor-misc
        rv64Linux.xkbcomp
        rv64Linux.xkeyboard-config
        badApplePlayer
      ];
      desktopClosure = linuxPkgs.closureInfo { rootPaths = desktopPkgs; };

      desktopDiskPkg = linuxPkgs.runCommand "go-riscv-desktop-disk" {
        nativeBuildInputs = [
          linuxPkgs.e2fsprogs
        ];
      } ''
        mkdir -p root/{bin,sbin,etc/X11,proc,sys,dev/pts,tmp,var/log,root,usr/bin,nix/store}
        chmod 1777 root/tmp

        while IFS= read -r p; do
          cp -a "$p" "root$p"
        done < ${desktopClosure}/store-paths

        ln -s ${rv64Busybox}/bin/busybox root/bin/busybox
        for cmd in sh ash ls cat echo mount umount mkdir ps uname free poweroff reboot dmesg clear sleep grep sed awk chmod ln rm cp mv touch head tail kill true false env stty hostname; do
          ln -s busybox root/bin/$cmd
        done

        for bin in \
          ${rv64Linux.xorg-server}/bin/Xorg \
          ${rv64Linux.tab-window-manager}/bin/twm \
          ${rv64Linux.xterm}/bin/xterm \
          ${rv64Linux.xeyes}/bin/xeyes \
          ${rv64Linux.xclock}/bin/xclock \
          ${rv64Linux.xsetroot}/bin/xsetroot \
          ${rv64Linux.xkbcomp}/bin/xkbcomp \
          ${badApplePlayer}/bin/badapple
        do
          ln -s "$bin" "root/usr/bin/$(basename "$bin")"
        done

        mkdir -p root/usr/share/badapple
        cp ${badAppleData}/share/badapple/badapple.bin root/usr/share/badapple/badapple.bin
        cp ${badAppleData}/share/badapple/badapple.pcm root/usr/share/badapple/badapple.pcm

        cat > root/etc/passwd << 'EOF'
root:x:0:0:root:/root:/bin/sh
EOF
        cat > root/etc/group << 'EOF'
root:x:0:
EOF
        cat > root/etc/hosts << 'EOF'
127.0.0.1 localhost go-riscv
EOF

        cat > root/etc/X11/xorg.conf << EOF
Section "Files"
    ModulePath "${rv64Linux.xorg-server}/lib/xorg/modules"
    ModulePath "${rv64Linux.xf86-video-fbdev}/lib/xorg/modules"
    ModulePath "${rv64Linux.xf86-input-evdev}/lib/xorg/modules"
    FontPath "${rv64Linux.font-misc-misc}/lib/X11/fonts/misc"
    FontPath "${rv64Linux.font-cursor-misc}/lib/X11/fonts/misc"
EndSection

Section "ServerFlags"
    Option "AutoAddDevices" "false"
    Option "AutoEnableDevices" "false"
    Option "DontVTSwitch" "true"
EndSection

Section "Module"
    Disable "glx"
EndSection

Section "Device"
    Identifier "SimpleDRM"
    Driver "modesetting"
    Option "kmsdev" "/dev/dri/card0"
    Option "AccelMethod" "none"
    Option "ShadowFB" "true"
EndSection

Section "Screen"
    Identifier "Screen0"
    Device "SimpleDRM"
    DefaultDepth 24
EndSection

Section "InputDevice"
    Identifier "Keyboard0"
    Driver "evdev"
    Option "Device" "/dev/input/event0"
    Option "XkbRules" "evdev"
    Option "XkbModel" "pc105"
    Option "XkbLayout" "us"
EndSection

Section "InputDevice"
    Identifier "Tablet0"
    Driver "evdev"
    Option "Device" "/dev/input/event1"
EndSection

Section "ServerLayout"
    Identifier "Layout0"
    Screen 0 "Screen0"
    InputDevice "Keyboard0" "CoreKeyboard"
    InputDevice "Tablet0" "CorePointer"
EndSection
EOF

        cat > root/root/.twmrc << 'EOF'
RandomPlacement
NoGrabServer
RestartPreviousState
DecorateTransients
TitleFont "fixed"
ResizeFont "fixed"
MenuFont "fixed"
IconFont "fixed"
IconManagerFont "fixed"
Color
{
    BorderColor "#ff79c6"
    DefaultBackground "#282a36"
    DefaultForeground "#f8f8f2"
    TitleBackground "#6272a4"
    TitleForeground "#f8f8f2"
    MenuBackground "#282a36"
    MenuForeground "#f8f8f2"
    MenuTitleBackground "#bd93f9"
    MenuTitleForeground "#282a36"
}
Button1 = : root : f.menu "defops"
menu "defops"
{
    "go-riscv RV64GC" f.title
    "Bad Apple!!"     f.exec "badapple &"
    "xterm"           f.exec "xterm &"
    "xeyes"           f.exec "xeyes &"
    "xclock"          f.exec "xclock &"
    ""                f.nop
    "Restart twm"     f.restart
    "Poweroff"        f.exec "poweroff -f &"
}
EOF

        cat > root/init << EOF
#!/bin/sh
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
export HOME=/root
export DISPLAY=:0
export TERM=xterm

mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
mkdir -p /dev/pts
mount -t devpts devpts /dev/pts
mount -t tmpfs tmpfs /tmp
chmod 1777 /tmp
hostname go-riscv

echo ""
echo "=== go-riscv RV64GC Graphical Linux ==="
uname -a

if [ -e /dev/fb0 ]; then
  echo "Starting Xorg on /dev/fb0..."
  Xorg :0 -config /etc/X11/xorg.conf -xkbdir ${rv64Linux.xkeyboard-config}/share/X11/xkb -noreset -nolisten tcp -logfile /var/log/Xorg.0.log vt1 &
  sleep 2
  xsetroot -solid "#1e1e2e" -cursor_name left_ptr || true
  twm &
  xclock -geometry 140x140+640+20 &
  xeyes -geometry 140x100+640+180 &
  badapple &
  xterm -geometry 72x10+20+420 -bg "#1e1e2e" -fg "#cdd6f4" -T "go-riscv RV64GC" -e /bin/sh -c 'echo "hi from RV64GC Linux running on go-riscv!! :3"; uname -a; exec /bin/sh' &
fi

exec /bin/sh
EOF
        chmod +x root/init

        mkdir -p $out
        mkfs.ext4 -d root -L go-riscv-root -F $out/rootfs.ext4 448M
      '';

      # Lean browser WASM bundle (fw_dynamic.bin + Image.gz + web-initramfs.cpio.gz)
      # with /bin/dom, /bin/wannacry, /bin/killswitch, and /bin/neofetch wired to /dev/ttyS1.
      webBundlePkg = linuxPkgs.runCommand "go-riscv-web-bundle" {
        nativeBuildInputs = [
          linuxPkgs.cpio
          linuxPkgs.gzip
        ];
      } ''
        mkdir -p root/{bin,sbin,etc/dropbear,proc,sys,dev/pts,tmp,root,usr/bin,usr/sbin,usr/share/shaders,nix/store}
        chmod 1777 root/tmp

        while IFS= read -r p; do
          cp -a "$p" "root$p"
        done < ${webClosure}/store-paths

        # Strip non-runtime glibc/gcc bloat (locales, gconv, static archives, headers)
        # so the browser initramfs stays lean!
        chmod -R u+w root/nix/store
        rm -rf \
          root/nix/store/*/share/i18n \
          root/nix/store/*/share/locale \
          root/nix/store/*/share/doc \
          root/nix/store/*/share/man \
          root/nix/store/*/lib/gconv \
          root/nix/store/*/lib/locale \
          root/nix/store/*/lib/gcc \
          root/nix/store/*/include \
          root/nix/store/*/lib/*.a \
          root/nix/store/*/lib/*.o \
          root/nix/store/*/bin/localedef \
          root/nix/store/*/bin/iconv \
          root/nix/store/*/bin/gencat \
          root/nix/store/*/bin/zdump \
          root/nix/store/*glibc*/sbin

        ln -s ${rv64Busybox}/bin/busybox root/bin/busybox
        for cmd in sh ash ls cat echo mount mkdir ps uname free poweroff reboot dmesg clear sleep grep sed awk head tail vi less top setsid cttyhack env hostname id wc tr cut printf base64 stty rm cp mv touch chmod find pwd true false readlink sort uniq basename ip ifconfig route ping nc wget httpd nslookup arp; do
          ln -s busybox root/bin/$cmd
        done
        for bin in dropbear dropbearkey dbclient ssh scp; do
          if [ -e "${rv64Dropbear}/bin/$bin" ]; then
            ln -s "${rv64Dropbear}/bin/$bin" "root/bin/$bin"
          elif [ -e "${rv64Dropbear}/sbin/$bin" ]; then
            ln -s "${rv64Dropbear}/sbin/$bin" "root/sbin/$bin"
          fi
        done

        cat > root/etc/passwd << 'EOF'
root::0:0:root:/root:/bin/sh
EOF
        cat > root/etc/group << 'EOF'
root:x:0:
EOF
        cat > root/etc/shells << 'EOF'
/bin/sh
/bin/ash
EOF
        cat > root/etc/nsswitch.conf << 'EOF'
passwd: files
group: files
EOF
        cat > root/etc/profile << 'EOF'
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
export HOME=/root
export PS1='root@catmod.ing:\w# '
export TERM="''${TERM:-xterm-256color}"
EOF
        cat > root/etc/dropbear/banner << 'EOF'
  /\_/\   catmod.ing // RV64GC Linux 6.18 (in-browser WASM)
 ( o.o )  mounted live browser DOM via virtiofs at /dom :3
  > ^ <   try: ls /dom  |  rave  |  matrix  |  neofetch

EOF

        cat > root/usr/share/shaders/acid.glsl << 'EOF'
#version 300 es
precision highp float;
uniform vec2 u_res;
uniform float u_time;
uniform vec2 u_mouse;
uniform float u_glitch;
out vec4 fragColor;
void main() {
  vec2 uv = (gl_FragCoord.xy - 0.5 * u_res) / min(u_res.x, u_res.y);
  float t = u_time * 0.7;
  float r = length(uv);
  float a = atan(uv.y, uv.x);
  float w = sin(r * 18.0 - t * 4.0 + sin(a * 5.0 + t)) * 0.5 + 0.5;
  vec3 pink = vec3(0.96, 0.66, 0.72);
  vec3 cyan = vec3(0.36, 0.81, 0.98);
  vec3 col = mix(vec3(0.05, 0.05, 0.07), mix(pink, cyan, w), smoothstep(0.15, 0.95, w) * 0.55);
  col += 0.12 * sin(gl_FragCoord.y * 1.5 + t * 8.0) * u_glitch;
  fragColor = vec4(col, 1.0);
}
EOF

        cat > root/usr/share/shaders/wannacry.glsl << 'EOF'
#version 300 es
precision highp float;
uniform vec2 u_res;
uniform float u_time;
uniform vec2 u_mouse;
uniform float u_glitch;
out vec4 fragColor;

float hash(vec2 p) {
  return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}

float pattern(vec2 uv, float t) {
  vec2 p = uv - 0.5;
  p.x *= u_res.x / u_res.y;
  float r = length(p);
  float a = atan(p.y, p.x);
  // Warped danger tunnel + broken grid
  float tunnel = sin(10.0 / (r + 0.08) - t * 6.5 + sin(a * 6.0 - t * 2.0) * 1.4);
  float gridX = smoothstep(0.92, 1.0, abs(sin(p.x * 26.0 + sin(p.y * 8.0 + t * 5.0))));
  float gridY = smoothstep(0.92, 1.0, abs(sin(p.y * 26.0 - t * 4.0)));
  return clamp(tunnel * 0.45 + 0.45 + (gridX + gridY) * 0.55, 0.0, 1.0);
}

void main() {
  vec2 uv = gl_FragCoord.xy / u_res;
  float t = u_time;

  // Violent horizontal VHS tear bands
  float row = floor(uv.y * 38.0 + floor(t * 11.0));
  float jitter = step(0.74, hash(vec2(row, floor(t * 16.0))));
  float shift = jitter * (hash(vec2(row, t)) - 0.5) * (0.14 + 0.12 * u_glitch);
  uv.x += shift;

  // Chromatic aberration RGB split
  float ca = 0.012 + 0.014 * sin(t * 9.0) * sin(t * 3.7) + abs(shift) * 0.45;
  float rCh = pattern(uv + vec2(ca, 0.0), t);
  float gCh = pattern(uv, t);
  float bCh = pattern(uv - vec2(ca, 0.0), t);

  vec3 crimson = vec3(0.98, 0.08, 0.24);
  vec3 hotpink = vec3(1.00, 0.22, 0.62);
  vec3 cyber   = vec3(0.22, 0.92, 1.00);

  vec3 col = vec3(0.06, 0.01, 0.025);
  col += crimson * rCh * 0.58;
  col += hotpink * gCh * 0.22;
  col += cyber   * bCh * 0.24 * (0.4 + 0.6 * jitter);

  // Diagonal hazard strobe near edges
  vec2 c = uv - 0.5;
  float edge = smoothstep(0.32, 0.72, length(c));
  float stripe = step(0.5, fract((uv.x + uv.y) * 14.0 - t * 1.8));
  col += crimson * edge * stripe * 0.22 * (0.5 + 0.5 * sin(t * 8.0));

  // CRT scanlines + film static
  float scan = sin(gl_FragCoord.y * 3.14159) * 0.5 + 0.5;
  col *= 1.0 - 0.28 * scan;
  col += (hash(gl_FragCoord.xy + fract(t) * 97.0) - 0.5) * 0.09;

  fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
}
EOF

        cat > root/usr/share/shaders/rave.glsl << 'EOF'
#version 300 es
precision highp float;
uniform vec2 u_res;
uniform float u_time;
uniform vec2 u_mouse;
uniform float u_hue;
out vec4 fragColor;

vec3 pal(float t) {
  vec3 a = vec3(0.55, 0.48, 0.62);
  vec3 b = vec3(0.45, 0.42, 0.38);
  vec3 c = vec3(1.0, 1.0, 1.0);
  vec3 d = vec3(0.00, 0.33, 0.67);
  return a + b * cos(6.28318 * (c * t + d));
}

void main() {
  vec2 uv = (gl_FragCoord.xy - 0.5 * u_res) / min(u_res.x, u_res.y);
  vec2 m = (u_mouse - 0.5) * 0.5;
  uv -= m * 0.4;
  float t = u_time * 1.15;
  float a = atan(uv.y, uv.x);
  float r = length(uv);
  // 8-fold kaleidoscope fold
  float seg = 3.14159265 / 4.0;
  a = abs(mod(a + t * 0.35, seg * 2.0) - seg);
  vec2 p = vec2(cos(a), sin(a)) * r;
  float v = sin(p.x * 16.0 - t * 4.0) + cos(p.y * 16.0 + t * 3.0) + sin((p.x + p.y) * 12.0 - t * 5.0);
  v = v * 0.33 + 0.5;
  vec3 col = pal(v * 0.8 + r * 0.6 - t * 0.25 + u_hue) * (0.28 + 0.32 * smoothstep(0.1, 0.9, v));
  col *= exp(-r * 0.35) + 0.25;
  fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
}
EOF

        cat > root/usr/share/shaders/matrix.glsl << 'EOF'
#version 300 es
precision highp float;
uniform vec2 u_res;
uniform float u_time;
out vec4 fragColor;

float hash(vec2 p) {
  return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

void main() {
  vec2 uv = gl_FragCoord.xy / u_res;
  float cols = 64.0;
  float colId = floor(uv.x * cols);
  float speed = 0.25 + hash(vec2(colId, 1.3)) * 0.65;
  float offset = hash(vec2(colId, 7.1));
  float y = fract(uv.y + u_time * speed + offset);
  float trail = pow(1.0 - y, 6.0);
  float head = smoothstep(0.04, 0.0, y);
  float cell = step(0.3, hash(vec2(colId, floor(uv.y * 42.0 + floor(u_time * 8.0 * speed)))));
  vec3 col = vec3(0.01, 0.03, 0.02);
  col += vec3(0.05, 0.85, 0.38) * trail * (0.35 + 0.65 * cell) * 0.55;
  col += vec3(0.75, 1.0, 0.85) * head * 0.55;
  col *= 0.88 + 0.12 * sin(gl_FragCoord.y * 3.14159);
  fragColor = vec4(col, 1.0);
}
EOF

        cat > root/bin/dom << 'EOF'
#!/bin/sh
# Bridge commands to host browser DOM + WebGL2 shaders via /dev/ttyS1
DEV=/dev/ttyS1
cmd="$1"
shift 2>/dev/null || true

case "$cmd" in
  theme)
    accent="''${1:-#F5A9B8}"
    bg="''${2:-#0d0d0f}"
    case "$accent" in \#*) ;; *) accent="#$accent" ;; esac
    case "$bg" in \#*) ;; *) bg="#$bg" ;; esac
    printf '{"op":"theme","accent":"%s","bg":"%s"}\n' "$accent" "$bg" > "$DEV"
    echo "dom: theme updated -> accent=$accent bg=$bg"
    ;;
  shader)
    key="$1"
    val="$2"
    if [ -z "$key" ] || [ -z "$val" ]; then
      echo "usage: dom shader <glitch|warp|scanlines|speed|hue|preset> <value>"
      exit 1
    fi
    if [ "$key" = "preset" ]; then
      printf '{"op":"shader_preset","preset":"%s"}\n' "$val" > "$DEV"
    else
      printf '{"op":"shader","key":"%s","val":%s}\n' "$key" "$val" > "$DEV"
    fi
    echo "dom: shader $key=$val"
    ;;
  frag)
    file="$1"
    if [ ! -f "$file" ]; then
      echo "usage: dom frag <path/to/shader.glsl> (try /usr/share/shaders/acid.glsl)"
      exit 1
    fi
    b64=$(base64 < "$file" | tr -d '\n')
    printf '{"op":"shader_frag","b64":"%s"}\n' "$b64" > "$DEV"
    echo "dom: hot-reloaded fragment shader from $file!"
    ;;
  shimeji)
    sub="''${1:-add}"
    n="''${2:-3}"
    printf '{"op":"shimeji","action":"%s","count":%s}\n' "$sub" "$n" > "$DEV"
    echo "dom: shimeji $sub ($n)"
    ;;
  win)
    title="''${1:-linux.txt}"
    shift 2>/dev/null || true
    body="$*"
    b64=$(printf '%s' "$body" | base64 | tr -d '\n')
    printf '{"op":"window","title":"%s","b64":"%s"}\n' "$title" "$b64" > "$DEV"
    echo "dom: spawned window [$title]"
    ;;
  alert)
    title="''${1:-System Message}"
    shift 2>/dev/null || true
    body="$*"
    b64=$(printf '%s' "$body" | base64 | tr -d '\n')
    printf '{"op":"alert","title":"%s","b64":"%s"}\n' "$title" "$b64" > "$DEV"
    ;;
  title)
    t="$*"
    printf '{"op":"title","title":"%s"}\n' "$t" > "$DEV"
    echo "dom: title -> $t"
    ;;
  calm)
    printf '{"op":"calm"}\n' > "$DEV"
    echo "dom: restored calm state :3"
    ;;
  *)
    echo "dom - control the live catmod.ing webpage from RV64GC Linux!!"
    echo "  dom theme <#accent> [#bg]          re-theme CSS colors"
    echo "  dom shader <glitch|warp|scanlines|speed|hue> <0..1>"
    echo "  dom shader preset <kitty|acid|crt|calm>"
    echo "  dom frag /usr/share/shaders/acid.glsl  hot-reload live WebGL2 shader"
    echo "  dom shimeji <add|multiply|clear> [n]   spawn desktop kitties/puppies"
    echo "  dom win <title> <body...>          spawn a real HTML window"
    echo "  dom alert <title> <body...>        pop a retro alert dialog"
    echo "  dom title <text>                   rename the webpage"
    echo "  dom calm                           reset chaos"
    echo "  wannacry / killswitch              >w<"
    ;;
esac
EOF
        chmod +x root/bin/dom

        cat > root/bin/wannacry << 'EOF'
#!/bin/sh
printf '\033[38;2;255;60;95m[*] virtiofs: dom mounted rw at /dom (FOPEN_DIRECT_IO)\033[0m\n'
printf '[*] checking DNS killswitch iuqerfsodp9ifjaposdfjhgosurijfaewrwergwea.com -> NXDOMAIN\n'
sleep 1
printf '\033[38;2;255;180;70m[!] guest uid 0 has rw access to /dom/shader/frag.glsl and /dom/windows/\033[0m\n'
printf '\033[38;2;255;42;85m[!] writing payload to /dom/shader/frag.glsl and /dom/wannacry\033[0m\n'

cat /usr/share/shaders/wannacry.glsl > /dom/shader/frag.glsl
echo 0.95 > /dom/shader/glitch
echo '#ff2a55' > /dom/theme/accent
echo '#150308' > /dom/theme/bg
echo 'Wana Decrypt0r 2.0 // catmod.ing' > /dom/title
echo 1 > /dom/wannacry
echo 12 > /dom/shimeji/count

printf '[+] /dom/wannacry = 1\n'
printf '\033[38;2;91;206;250m[i] run `killswitch` or `echo 0 > /dom/wannacry` to restore host state\033[0m\n'
EOF
        chmod +x root/bin/wannacry

        cat > root/bin/killswitch << 'EOF'
#!/bin/sh
printf '\033[38;2;91;206;250m[*] registering sinkhole iuqerfsodp9ifjaposdfjhgosurijfaewrwergwea.com ($10.69)...\033[0m\n'
printf ';; ->>HEADER<<- opcode: QUERY, status: NOERROR\n'
printf ';; ANSWER SECTION:\n'
printf 'iuqerfsodp9ifjaposdfjhgosurijfaewrwergwea.com. 300 IN A 100.64.0.1\n'
echo 0 > /dom/wannacry
echo kitty > /dom/shader/preset
echo 0.14 > /dom/shader/glitch
echo '#F5A9B8' > /dom/theme/accent
echo '#0d0d0f' > /dom/theme/bg
echo 'catmod.ing' > /dom/title
echo 2 > /dom/shimeji/count
printf '\033[38;2;80;250;123m[+] sinkhole active — /dom/wannacry cleared and host state restored.\033[0m\n'
EOF
        chmod +x root/bin/killswitch

        cat > root/bin/rave << 'EOF'
#!/bin/sh
printf '\033[38;2;245;169;184m[*] launching /dom virtiofs rave demo (kaleidoscope + palette cycle)!!\033[0m\n'
cat /usr/share/shaders/rave.glsl > /dom/shader/frag.glsl
echo 0.85 > /dom/shader/speed
echo 10 > /dom/shimeji/count
echo 'catmod.ing // RAVE MODE' > /dom/title
for col in '#ff79c6' '#5bcefa' '#bd93f9' '#50fa7b' '#ffb86c' '#F5A9B8'; do
  echo "$col" > /dom/theme/accent
  sleep 1
done
echo 'catmod.ing' > /dom/title
printf '\033[38;2;91;206;250m[+] rave cycle done!! (run `echo kitty > /dom/shader/preset` anytime to reset)\033[0m\n'
EOF
        chmod +x root/bin/rave

        cat > root/bin/matrix << 'EOF'
#!/bin/sh
printf '\033[38;2;80;250;123m[*] entering the matrix via /dom/shader/frag.glsl...\033[0m\n'
cat /usr/share/shaders/matrix.glsl > /dom/shader/frag.glsl
echo '#00ff88' > /dom/theme/accent
echo '#020b05' > /dom/theme/bg
echo 'catmod.ing // matrix' > /dom/title
printf '\033[38;2;80;250;123m[+] follow the white kitty :3 (run `killswitch` to restore pink)\033[0m\n'
EOF
        chmod +x root/bin/matrix

        cat > root/bin/ts-up << 'EOF'
#!/bin/sh
# Configure eth0 with the IPv4 address assigned by the in-browser Tailscale WireGuard engine.
ipaddr="$1"
dns="''${2:-100.100.100.100}"
if [ -z "$ipaddr" ]; then
  echo "usage: ts-up <100.x.y.z> [dns-ip]"
  exit 1
fi
ip link set lo up 2>/dev/null || true
ip addr flush dev eth0 2>/dev/null || true
ip addr add "$ipaddr/32" dev eth0
ip link set eth0 up
ip route replace 100.64.0.0/10 dev eth0
ip route replace default dev eth0
printf 'nameserver %s\n' "$dns" > /etc/resolv.conf
printf '\033[38;2;80;250;123m[tailscale] eth0 UP -> %s (MagicDNS %s)!!\033[0m\n' "$ipaddr" "$dns"
EOF
        chmod +x root/bin/ts-up

        cat > root/bin/neofetch << 'EOF'
#!/bin/sh
printf '\033[38;2;91;206;250m  /\\_/\\  \033[0m  root@catmod.ing\n'
printf '\033[38;2;245;169;184m ( o.o ) \033[0m  ----------------\n'
printf '\033[38;2;255;255;255m  > ^ <  \033[0m  os:     Linux %s (%s)\n' "$(uname -r)" "$(uname -m)"
printf '\033[38;2;245;169;184m /|   |\\ \033[0m  cpu:    go-riscv RV64GC (WASM2WASM JIT)\n'
printf '\033[38;2;91;206;250m(_|   |_) \033[0m domfs:  virtiofs mounted at /dom :3\n'
EOF
        chmod +x root/bin/neofetch

        cat > root/sbin/tabd << 'EOF'
#!/bin/sh
# Zero-fork live filesystem + command tab-completion daemon over /dev/ttyS1 (0% idle CPU).
while IFS= read -r req; do
  case "$req" in
    R\|*)
      rest="''${req#R|}"
      rows="''${rest%%|*}"
      cols="''${rest#*|}"
      stty -F /dev/ttyS0 rows "$rows" cols "$cols" 2>/dev/null || true
      ;;
    C\|*)
      rest="''${req#C|}"
      mode="''${rest%%|*}"
      tok="''${rest#*|}"
      cwd=$(readlink /proc/1/cwd 2>/dev/null)
      cd "''${cwd:-/}" 2>/dev/null || cd /
      printf '{"op":"complete","mode":"%s","token":"%s","matches":[' "$mode" "$tok"
      n=0
      seen="|"
      if [ "$mode" = "cmd" ]; then
        for f in /bin/"$tok"* /usr/bin/"$tok"* /sbin/"$tok"*; do
          [ -e "$f" ] || continue
          b="''${f##*/}"
          case "$seen" in *"|$b|"*) continue ;; esac
          seen="$seen$b|"
          [ $n -gt 0 ] && printf ','
          printf '"%s"' "$b"
          n=$((n + 1))
          [ $n -ge 48 ] && break
        done
        for bi in cd exit export unset alias type exec eval read set pwd; do
          case "$bi" in
            "$tok"*)
              case "$seen" in *"|$bi|"*) continue ;; esac
              seen="$seen$bi|"
              [ $n -gt 0 ] && printf ','
              printf '"%s"' "$bi"
              n=$((n + 1))
              ;;
          esac
        done
      else
        for f in "$tok"*; do
          [ -e "$f" ] || [ -L "$f" ] || continue
          case "$f" in *\"*|*\\*) continue ;; esac
          [ -d "$f" ] && f="$f/"
          [ $n -gt 0 ] && printf ','
          printf '"%s"' "$f"
          n=$((n + 1))
          [ $n -ge 48 ] && break
        done
      fi
      printf ']}\n'
      ;;
  esac
done
EOF
        chmod +x root/sbin/tabd

        cat > root/init << 'EOF'
#!/bin/sh
export PATH=/bin:/sbin:/usr/bin:/usr/sbin
export HOME=/root
export TERM=xterm-256color
export PS1='root@catmod.ing:\w# '
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev 2>/dev/null || true
mkdir -p /dev/pts /dom /etc/dropbear
mount -t devpts devpts /dev/pts 2>/dev/null || true
mount -t virtiofs dom /dom 2>/dev/null || true
ip link set lo up 2>/dev/null || true
ip link set eth0 up 2>/dev/null || true
hostname catmod.ing
stty rows 24 cols 80 2>/dev/null || true
stty -F /dev/ttyS1 -echo -onlcr 2>/dev/null || true
/sbin/tabd </dev/ttyS1 >/dev/ttyS1 2>/dev/null &
(
  if [ ! -f /etc/dropbear/dropbear_ed25519_host_key ]; then
    dropbearkey -t ed25519 -f /etc/dropbear/dropbear_ed25519_host_key >/dev/null 2>&1 || true
  fi
  dropbear -B -R -b /etc/dropbear/banner -r /etc/dropbear/dropbear_ed25519_host_key -p 22 >/dev/null 2>&1 || true
) &

clear 2>/dev/null || true
neofetch
echo ""
echo "welcome to real RV64GC Linux 6.18 running inside your browser!!"
echo "the live webpage is mounted via virtiofs at /dom (press Tab to autocomplete!) — try:"
echo "  ls /dom /dom/shader /dom/windows"
echo "  echo '#bd93f9' > /dom/theme/accent"
echo "  cat /usr/share/shaders/acid.glsl > /dom/shader/frag.glsl"
echo "  echo 'hi from linux!!' > /dom/windows/note.txt"
echo ""
while true; do
  setsid sh -c 'exec </dev/ttyS0 >/dev/ttyS0 2>&1; exec /bin/sh'
done
EOF
        chmod +x root/init

        mkdir -p $out
        cp ${opensbiPkg}/share/opensbi/lp64/generic/firmware/fw_dynamic.bin $out/fw_dynamic.bin
        gzip -9 -c ${webKernelPkg}/Image > $out/Image.gz
        (cd root && find . | cpio -H newc -o | gzip -9) > $out/web-initramfs.cpio.gz
        ls -lh $out
      '';

      forEachSystem =
        f:
        nixpkgs.lib.genAttrs
          [
            "aarch64-darwin"
            "x86_64-linux"
            "aarch64-linux"
          ]
          (system: f nixpkgs.legacyPackages.${system});
    in
    {
      packages = forEachSystem (pkgs: {
        riscv-tests = riscvTestsPkg;
        opensbi = opensbiPkg;
        linux = linuxKernelPkg;
        web-linux = webKernelPkg;
        initramfs = initramfsPkg;
        desktop-disk = desktopDiskPkg;
        web-bundle = webBundlePkg;
      });

      devShells = forEachSystem (pkgs: {
        default = pkgs.mkShell {
          packages = [
            pkgs.go
            pkgs.gopls
            pkgs.dtc
          ];
          RISCV_TESTS_DIR = "${riscvTestsPkg}/share/riscv-tests/isa";
        };
      });
    };
}

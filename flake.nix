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

      # Minimal busybox initramfs using the cached riscv64 glibc toolchain closure.
      rv64Busybox = rv64Linux.busybox;
      initramfsClosure = linuxPkgs.closureInfo { rootPaths = [ rv64Busybox ]; };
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
        initramfs = initramfsPkg;
        desktop-disk = desktopDiskPkg;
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

#!/bin/bash
# Build the XNU loader as a freestanding AArch64 UEFI application.
set -e
cd "$(dirname "$0")"
# the iPhone's identity for XNU, from the device tree of the builder's own IPSW (not in the repository)
[ -f identity.h ] || ./mkidentity.sh

TARGET="${1:-${HAKIOS_PLATFORM:-mona}}"
platform_flags=()
case "$TARGET" in
  mona) platform_flags+=(-DHAKIOS_PLATFORM_MONA=1) ;;
  auto) ;;
  qemu) ;;
  redwood) ;;
  *) echo "build.sh: unsupported target/HAKIOS_PLATFORM: $TARGET" >&2; exit 1 ;;
esac
case "${HAKIOS_DIAGNOSTICS:-none}" in
  none) ;;
  splash)
    [ "$TARGET" = mona ] || { echo "splash diagnostics require mona" >&2; exit 1; }
    platform_flags+=(-DHAKIOS_MONA_SPLASH_DIAGNOSTICS=1)
    ;;
  usb-probe)
    [ "$TARGET" = mona ] || { echo "USB probe requires mona" >&2; exit 1; }
    platform_flags+=(-DHAKIOS_MONA_USB_PROBE=1)
    ;;
  *) echo "build.sh: unsupported HAKIOS_DIAGNOSTICS: $HAKIOS_DIAGNOSTICS" >&2; exit 1 ;;
esac

clang "${platform_flags[@]}" --target=aarch64-unknown-windows -ffreestanding -fno-builtin -fno-stack-protector -fshort-wchar \
  -mgeneral-regs-only -O1 -Wall -Wextra -Wno-unused-parameter -c loader.c -o loader.obj
# /base: UEFI loads an image at its preferred address when that is free. The PE default (0x140000000)
# is in the middle of the phone's largest block of RAM, which XNU needs in one piece.
lld-link /subsystem:efi_application /entry:efi_main /nodefaultlib /base:0xA1000000 /out:loader.efi loader.obj
ls -la loader.efi

# Moto G Stylus 2025 T-Mobile (mona)

Experimental source port in progress. Temporary Moto RAM-boot diagnostics have
reached DXE driver dispatch; the complete UEFI USB probe still stalls. A working
Moto ROM has not been achieved. The POCO packaging defaults in `mkxnuimg.py` must not be used for this
phone. The loader component alone is not an Android boot image or a ROM.

Verified on an unlocked, rooted XT2517-1 running Android 15 build
`V2VAS35.29-49-1`:

| Item | Live evidence |
| --- | --- |
| SoC | SM6475, `parrot` |
| GICv3 distributor | `0x17200000` |
| GICv3 redistributors | `0x17260000` |
| PSCI | `arm,psci-1.0`, method `smc` |
| GPU model | `Adreno710v1` |
| Touch | Goodix input; enabled FDT node `goodix,gt9916P` on SPI at `0x00a8c000` |
| Selected panel | `tm_nt37706_667_1220p_dsc_vdo_120hz_v1` |
| Display modes | 1220 x 2712 at 60/90/120 Hz |
| Current slot / DTB / DTBO indexes | A / 1 / 0 |

`platform_mona` in `xnuloader/loader.c` selects the verified GIC and PSCI values
explicitly. It takes the display from GOP and initially exposes only the current
CPU. It does not enable the POCO-specific watchdog or charger calls, or assume
that any of the POCO's peripheral drivers work on this board.

Build just the experimental loader component on Linux:

```sh
# An open-kernel test identity; cannot boot iOS user space.
PLACEHOLDER=1 xnuloader/mkidentity.sh
HAKIOS_PLATFORM=mona xnuloader/build.sh
```

For the iOS identity, run `xnuloader/mkidentity.sh` without PLACEHOLDER, using the
IPSW path documented upstream. That supplies identity properties; it does not
implement the Moto hardware port.

The default `HAKIOS_PLATFORM=auto` behavior remains for existing POCO/QEMU builds.
Build a separate auto loader before running QEMU: a mona loader uses physical
registers different from QEMU's.

Moto UEFI/boot-shim integration and Android v4 packaging now build. Staged reset
probes have exercised copied-FD execution, CPU/stack/cache setup, MMU setup,
platform HOB initialization, FV decompression, DXE image loading and driver
dispatch. Remaining work includes the driver-startup stall, USB channel, XNU
hardware boot and board-specific driver bring-up. The generic `platform_mona` definition does not itself implement touch,
GPU, storage, audio, radios, charging, cameras or stylus operation under XNU.

The outer `hackios-mona` workspace holds the live capture manifests, source
patches, experimental `mona-uefi-port` package, and build logs. Captured firmware,
live device trees and Apple files are local build inputs, not part of this source
directory.

# Moto G Stylus 2025 T-Mobile (mona)

XNU and the iOS 16.5 user space run on this phone, started with `fastboot boot`. What works is in the
[main README](../../README.md), the history in [CHANGELOG.md](../../CHANGELOG.md). The POCO packaging defaults in
`mkxnuimg.py` must not be used for this phone. The loader component alone is not an Android boot image or a ROM.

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

`platform_mona` in `xnuloader/loader.c` selects the verified GIC and PSCI values explicitly and takes the display from
GOP. mona's hardware is driven by the files in `xnu/files/`; what differs from the POCO is chosen there at run time.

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

Not in this repository yet, and needed for an image that starts: the UEFI port for mona, the boot shim, the script that
packs the Android v4 boot image, and a few small kernel changes. Firmware, live device trees and Apple's files are inputs
for a build on your own machine, and are not part of the sources.

Boot arguments of the cellular part: `modem=1 modem_no_nav=1 dt_baseband=1 mdm_cc=1 sbx=2 mdm_ims=1 umi_rtpok=1 mic=4`.
`userland/stage-cc.sh` puts what CommCenter and the calls need into the system image.

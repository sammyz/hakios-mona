# HakiOS on the Moto G Stylus 2025 (`mona`)

This is a separate version of [HakiOS](https://github.com/oosexgang/hakios-xnu-kernel) for one phone: the Motorola
Moto G Stylus 2025 (XT2517-1, codename `mona`, Snapdragon 6 Gen 3 / SM6475 "parrot", Adreno 710). HakiOS runs Apple's
open-source XNU kernel, with its own boot loader and drivers, on an Android phone and starts the iOS 16.5 user space on it.

HakiOS is the work of oosexgang and the HakiOS authors. This repository adds the changes for mona on top of their
history. Their README is kept as [README.original.md](README.original.md) (also in
[Chinese](README.zh.md) and [Ukrainian](README.uk.md)); it describes the POCO X5 Pro 5G, not this phone.

What changed and when: **[CHANGELOG.md](CHANGELOG.md)**.

> A research project, not a ROM. Do not rely on it for calls, least of all emergency calls. Nothing is flashed: images
> are started with `fastboot boot`, live in RAM, and a reboot brings Android back.

## Branches

| Branch | What it is |
|---|---|
| `mona` | This phone's port: the branch to use |
| `mona-metal` | `mona` plus Metal on the Adreno 710. Work in progress: flicker and lag |
| `legacy-hackios` | The original's branch that `mona` started from (at `2404c652`), unchanged |
| `common` | The original's main branch, unchanged |

## Status on mona (2026-12-21)

| Part | State |
|---|---|
| Home screen, apps, touch, all three buttons | Works |
| GPU (OpenGL ES through Mesa), frames shown directly by the display hardware at 120 Hz | Works |
| Wi-Fi | Works |
| Bluetooth, AirPods | Works. Sound breaks up while Wi-Fi is on 2.4 GHz; use 5 GHz |
| Speakers | Work |
| Mobile data | Works |
| Texts | Work |
| Calls: earpiece, microphone, Speaker button | Work. No echo cancelling: on the speaker, the microphone is turned down while the other side speaks |
| Ringing for an incoming call | Works. 27 of iOS's ringtones fit in the image; the others stay silent |
| Vibration | Works (start with `haptic=5`). A long one stops after a second, rests for a second and goes on |
| Metal | In progress, on `mona-metal` |
| Charging under this kernel | Not done; charge in Android |
| Camera, GPS, NFC, fingerprint, rotation, sleep | Not started |
| Keeping data across a reboot | Not in this version |

## Building

There is no ready image here, and **this repository alone does not yet make one that starts on mona**. The kernel
changes (`xnu/`), the loader (`xnuloader/`) and the programs (`userland/`) are here. The phone's UEFI port, its boot
shim and the script that packs the boot image are not yet, nor are a few small kernel changes. For the general steps see
[README.original.md](README.original.md), and for what is particular to this phone
[devices/mona/README.md](devices/mona/README.md).

Two values in the sources are placeholders, because the real ones belong to one phone: the loader's USB serial number
(`xnuloader/loader.c`) and the Bluetooth address (`xnu/files/bsd/dev/hakios.bt.c`). Put your own phone's address in
before you use Bluetooth, or two phones built from here will have the same one.

## What is not in here

No file of iOS: you take those from Apple's IPSW yourself. No firmware, IMEI, calibration or other data of mona's modem:
the kernel reads them from the phone's own storage at each start, into memory only. The SIM-lock check is the modem's
own and is not touched. The EVS voice codec for calls comes from 3GPP and is not covered by this repository's licences.

The history taken over from the original holds some of the POCO's UEFI binaries (`devices/poco-x5-pro/`).

## Licences and thanks

The licences are the original's: the kernel changes under the APSL 2.0 ([LICENSE.APSL](LICENSE.APSL)), the rest as
[LICENSE](LICENSE), [NOTICE](NOTICE) and [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) say. Not affiliated with
Apple or Motorola.

Thanks to oosexgang and the HakiOS authors, and to the ports this one learned from: the Redmi K40
(xiongnemo/hakios-alioth, with Otávio Henrique's call audio), the Mi 10, coachz, Garnet (JosephMontfort),
superboyyy's hakios-arm64e-dada and UniXNU/QcomBaseband; to Linux, Mesa/freedreno, LineageOS and Motorola's kernel
sources. Port by sammyz, with Claude and agy. Each commit names what it builds on.

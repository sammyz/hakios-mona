# Changelog

Changes for the Moto G Stylus 2025 (`mona`) on top of HakiOS at `2404c652` (branch `legacy-hackios`). Newest first.
The commit messages have the causes, the measurements and the credits. There are no numbered releases yet.

## 2026-12-21: vibration

### Added
- A driver for this phone's vibration motor, on the PM8350B power chip (`haptic=5`): iOS's taps and vibrations are felt.
  A long vibration stops after a second, rests for a second and goes on.

## 2026-12-21: cellular

### Added
- The modem starts from the phone's own storage, with nothing uploaded, and registers with a network. The SIM, the
  network's name and the signal bars show in iOS.
- Mobile data (IPA 5.2).
- Texts and calls, through Apple's own CommCenter and a bridge to mona's modem.
- Call sound on the earpiece, and the built-in microphone (WCD937x codec).
- The Speaker button on the call screen.
- Ringtones (27 of them; the image has no room for all).

### Fixed
- The other side of a call heard only noise: the voice encoder's mode was never set.
- Incoming calls did not ring: iOS's ringtone files, "Opening" among them, were not on the phone.
- The modem crashed after 15 to 30 MB of data.
- No signal bars on LTE alone.
- CommCenter and callservicesd did not start when their job files could be written by the group.

## 2026-12-14: display, touch and search

### Added
- Frames go straight from iOS to the display hardware, without a copy by the CPU (`fb_scanout=1`).
- `ui_lite=1`: Reduce Transparency, for less GPU work.
- `bt_diag` and `bt_flush`: tools for Bluetooth sound dropouts.

### Fixed
- Touch lag: reports now come 9 ms apart, not 88 ms.
- Home screen flicker and corrupted icons on the Adreno 710.
- SpringBoard's own animations ran at 30 frames a second; they now follow the 120 Hz panel.
- Every Spotlight search crashed `searchd`.
- A program could ask for a volume that got around the speakers' limit.

### Known
- AirPods sound breaks up while the phone's Wi-Fi is on 2.4 GHz.

### On `mona-metal` only
- Metal for the Adreno 710, imported from the Garnet port. It brings flicker and lag; not for everyday use.

## 2026-12-13: first version for mona

- The port up to this day in one commit: display, touch, buttons, Wi-Fi, Bluetooth with AirPods sound, speakers, and
  the CPU's speed control.

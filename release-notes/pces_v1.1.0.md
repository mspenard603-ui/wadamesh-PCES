A build of this fork for the LilyGo T-Deck only, tagged `pces_v1.1.0`. It is wadamesh beta_106 with
PCES route finding and the PCES firmware updater added. It is not an official wadamesh release.
It replaces the earlier `pces_1` release.

- **Tag.** The tag doesn't start with `beta_`, so the device treats the build as a dev build:
  About doesn't offer to "update" to an official beta (which would remove PCES), and no build
  pings or reports go to wadamesh's servers. To go back to official wadamesh, flash an official
  build.
- **Flashing.** `wadamesh-tdeck.bin` at 0x10000, for example
  `py -m esptool --chip esp32s3 --port COMx write_flash 0x10000 wadamesh-tdeck.bin`, or
  `wadamesh-tdeck-merged.bin` at 0x0 for a blank board.
- **New in it.**
  - **Firmware update** (PCES page, then **Firmware update**): sends a `.mota` from `/OTA` on
    the SD card to one PCES repeater over the mesh, paced and never flooded; resumes after a
    restart of either end; install only on confirmation; **Abort on the repeater**; a session
    log in `/OTA/ota_log.csv`.
    - After the install it confirms the new image itself with admin logins (an ESP32 repeater
      keeps it only after one within the hour), with a toast when that worked or when nothing
      answered; then it sets the repeater's clock and asks its version, which it checks against
      the file's (another version means the install failed or rolled back).
    - `ota install` allows 30 s for the repeater's answer: an ESP32 repeater (Station G3,
      Heltec V3) checks and decodes the whole image before it answers.
    - Codec 3 deltas (detools sequential with LZMA, ESP32 repeaters on PCES v1.1.3 and later)
      pass the file checks; a repeater that can't apply one refuses the manifest.
  - **Find best route** lists favourites only.
- **Tested on air** (2026-12-07, a SenseCAP Solar repeater, direct and over one relay): updates
  both ways, power cycles of both ends mid-transfer, the default 6 windows an hour, a delta for
  the wrong base image refused before staging, and an abort. Not tested on air: ESP32
  repeaters, two or more relays, an answer arriving after its timeout, the confirming logins and
  clock after the install, and codec 3 (host tests only).
- **Saved sessions.** A firmware-update session saved by the first `pces_1` build (7 December)
  isn't resumed; one saved by a later `pces_1` build is.

### Screenshots

Find best route, from the wadamesh simulator at the T-Deck's 320x240 with its demo PCES station.

| Choose a favourite as the target | The target and its route now | The server is asked |
|:---:|:---:|:---:|
| ![Target picker](https://raw.githubusercontent.com/mspenard603-ui/wadamesh-PCES/82b45178679c9bb97f5982f652e1eb8c0959811e/docs/pces/pces-1-pick.png) | ![Target chosen](https://raw.githubusercontent.com/mspenard603-ui/wadamesh-PCES/82b45178679c9bb97f5982f652e1eb8c0959811e/docs/pces/pces-2-target.png) | ![Asking the server](https://raw.githubusercontent.com/mspenard603-ui/wadamesh-PCES/82b45178679c9bb97f5982f652e1eb8c0959811e/docs/pces/pces-3-running.png) |
| **The best route, installed** | **Its score** | **Contacts show the score** |
| ![Route installed](https://raw.githubusercontent.com/mspenard603-ui/wadamesh-PCES/82b45178679c9bb97f5982f652e1eb8c0959811e/docs/pces/pces-4-installed.png) | ![The score](https://raw.githubusercontent.com/mspenard603-ui/wadamesh-PCES/82b45178679c9bb97f5982f652e1eb8c0959811e/docs/pces/pces-5-answer.png) | ![PCES badge in Contacts](https://raw.githubusercontent.com/mspenard603-ui/wadamesh-PCES/82b45178679c9bb97f5982f652e1eb8c0959811e/docs/pces/pces-6-contacts.png) |

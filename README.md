# S/PDIF recoder to WAV on SD card for Raspberry Pi Pico series

<img src="doc/pico_spdif_recorder_v1.2_front.jpg" width="320" /> <img src="doc/pico_spdif_recorder_v1.3_inside.jpg" width="320" /> 


[![Build](https://github.com/elehobica/pico_spdif_recorder/actions/workflows/build-binaries.yml/badge.svg)](https://github.com/elehobica/pico_spdif_recorder/actions/workflows/build-binaries.yml)

## Overview
* Hi-Res recorder from S/PDIF input to WAV files on microSD card
* Bit resolution: 16bit or 24bit (2ch)
* Sampling frequency: 44.1 KHz, 48.0 KHz, 88.2 KHz, 96.0 KHz, and 176.4 KHz, 192.0 KHz with microSD card by SDIO and recommended card (see [Card recommendation](#card-recommendation-for-hi-res-recording); input above the supported frequency is treated as no signal)
* Recording only, no monitoring or playback functions

## Supported Board and Peripheral Devices
* Raspberry Pi Pico or Raspberry Pi Pico W (rp2040)
* Raspberry Pi Pico 2 or Raspberry Pi Pico 2 W (rp2350)
* S/PDIF Coaxial or TOSLINK Rx module (DLR2180 or equivalent)
* microSD cards (recommend SD-XC, V30 cards)

## Pin Assignment & Connection

![Circuit Diagram](doc/pico_spdif_recorder_circuit.png)

Note:
* The diagram shows the wiring for both SPI and SDIO of microSD card. For SPI only, see [SPI wiring](#spi-wiring): connect GP4 / GP5 directly and leave GP8-11 unconnected

### S/PDIF Rx
| Pico Pin # | GPIO | Function | Connection |
----|----|----|----
| 20 | GP15 | DATA | from S/PDIF data |

Note:
* For Coaxial input or switchable inputs between Coaxial and TOSLINK, refer to [pico_spdif_rx](https://github.com/elehobica/pico_spdif_rx/)

### microSD card
microSD card is accessed by SPI or SDIO (4-bit SD bus) depending on the wiring, which is detected by the firmware at boot.

| Interface | Wiring | Sampling frequency |
----|----|----
| SPI | GP2-5 | up to 96.0 KHz |
| SDIO | GP2, GP3 and GP8-11 (and GP4, GP5 through resistors) | up to 192.0 KHz |

#### SPI wiring

| Pico Pin # | Pin Name | Function | microSD Pin Name | microSD Pin # |
----|----|----|----|----
|  3 | GND | GND | VSS | 6 |
|  4 | GP2 | SPI0_SCK | CLK | 5 |
|  5 | GP3 | SPI0_TX | CMD | 3 |
|  6 | GP4 | SPI0_RX | DAT0 | 7 |
|  7 | GP5 | SPI0_CSn | CD/DAT3 | 2 |
| 36 | 3V3(OUT) | 3.3V | VDD | 4 |

Note:
* As for the wire length between Pico and SD card, short wiring as possible is desired, otherwise errors such as Mount error and Write fail will occur. This applies to both SPI and SDIO.
* Leave GP8-11 unconnected if SDIO is not wired, because the firmware also tries SDIO when the card can't be mounted by SPI

#### SDIO (4-bit SD bus) wiring (optional, faster)
The firmware uses 4-bit SD bus instead of SPI if DAT0-3 are additionally wired to GP8-11 as below. GP4 and GP5 are connected through series resistors instead of directly, so that the same board works by both SPI and SDIO. GND and 3V3(OUT) are the same as the SPI wiring.

| Pico Pin # | Pin Name | Function | microSD Pin Name | microSD Pin # | Note |
----|----|----|----|----|----
|  3 | GND | GND | VSS | 6 |
|  4 | GP2 | CLK | CLK | 5 | |
|  5 | GP3 | CMD | CMD | 3 | |
| 11 | GP8 | DAT0 | DAT0 | 7 | also to GP4 through 330 Ohm |
| 12 | GP9 | DAT1 | DAT1 | 8 | |
| 14 | GP10 | DAT2 | DAT2 | 1 | |
| 15 | GP11 | DAT3 | CD/DAT3 | 2 | also to GP5 through 330 Ohm |

Note:
* The firmware detects this wiring at boot by checking that GP4 / GP5 are connected to GP8 / GP11 (without card and without pull-ups) and uses SDIO. On other boards it tries SPI first and then SDIO, so a board with only the SDIO wiring (GP4 / GP5 not wired) also works by SDIO
* CMD and DAT0-3 use the internal pull-ups of Pico. External pull-ups (10 - 100 kOhm) are optional
* Place the series resistors to GP4 / GP5 near the branch point
* A card accessed by SPI (e.g. by older firmware) stays in SPI mode until power off. The firmware then falls back to SPI; turn the power off and on to use SDIO
* The interface in use and the supported maximum sampling frequency are shown at boot and by `h` command of the serial interface

### Button/Switch (Optional)
| Pico Pin # | GPIO | Function | Connection |
----|----|----|----
| 9 | GP6 | Input | 16bit/24bit switch (BIT_RES) |
| 10 | GP7 | Input | Start/Stop button |

## How to build with docker image
* Builds the firmware inside [pico-sdk-dev-docker:sdk-2.3.0](https://hub.docker.com/r/elehobica/pico-sdk-dev-docker) (same image used by CI). Requires Docker; no local Pico SDK setup is needed.
* `build_docker.sh` at the project root drives the container build.
```
$ git clone -b main https://github.com/elehobica/pico_spdif_recorder.git
$ cd pico_spdif_recorder
$ git submodule update -i
$ ./build_docker.sh           # build both targets (default)
$ ./build_docker.sh pico      # build only Pico / Pico W      -> build/pico_spdif_recorder.uf2
$ ./build_docker.sh pico2     # build only Pico 2 / Pico 2 W  -> build2/pico_spdif_recorder.uf2
```
* Outputs: `build/pico_spdif_recorder.uf2` (Pico / Pico W), `build2/pico_spdif_recorder.uf2` (Pico 2 / Pico 2 W)
* `./build_docker.sh -d` makes a debug build with test commands on the serial interface (e.g. `p` to preset a large first file of recording to test the forced split at 4 GB without recording for a long time). It is for development only, not for release. The output folders are the same as the release build.
* Download "*.uf2" on RPI-RP2 or RP2350 drive

## How to build in local
* See ["Getting started with Raspberry Pi Pico"](https://datasheets.raspberrypi.org/pico/getting-started-with-pico.pdf)
* Put "pico-sdk", "pico-examples" and "pico-extras" on the same level with this project folder.
* Set environmental variables for PICO_SDK_PATH, PICO_EXTRAS_PATH and PICO_EXAMPLES_PATH
* Confirmed with Pico SDK 2.3.0
```
> git clone -b 2.3.0 https://github.com/raspberrypi/pico-sdk.git
> cd pico-sdk
> git submodule update -i
> cd ..
> git clone -b sdk-2.3.0 https://github.com/raspberrypi/pico-examples.git
>
> git clone -b sdk-2.3.0 https://github.com/raspberrypi/pico-extras.git
> 
> git clone -b main https://github.com/elehobica/pico_spdif_recorder.git
> cd pico_spdif_recorder
> git submodule update -i
> cd ..
```
### Windows
* Build is confirmed in Developer Command Prompt for VS 2022 and Visual Studio Code on Windows environment
* Confirmed with cmake-3.27.2-windows-x86_64 and gcc-arm-none-eabi-10.3-2021.10-win32
* Lanuch "Developer Command Prompt for VS 2022"
```
> cd pico_spdif_recorder
> mkdir build && cd build
> cmake -G "NMake Makefiles" ..  ; (for Raspberry Pi Pico 1 series)
> cmake -G "NMake Makefiles" -DPICO_PLATFORM=rp2350 -DPICO_BOARD=pico2 ..  ; (for Raspberry Pi Pico 2)
> nmake
```
* Put "*.uf2" on RPI-RP2 or RP2350 drive
### Linux
* Build is confirmed with [pico-sdk-dev-docker:sdk-2.3.0](https://hub.docker.com/r/elehobica/pico-sdk-dev-docker)
* Confirmed with cmake-3.22.1 and arm-none-eabi-gcc (15:10.3-2021.07-4) 10.3.1
```
$ cd pico_spdif_recorder
$ mkdir build && cd build
$ cmake ..  # (for Raspberry Pi Pico 1 series)
$ cmake -DPICO_PLATFORM=rp2350 -DPICO_BOARD=pico2 ..  # (for Raspberry Pi Pico 2)
$ make -j4
```
* Download "*.uf2" on RPI-RP2 or RP2350 drive

## Serial command interface
* Serial interface is available from USB port of Raspberry Pi Pico.

| Key | Function | Persistence |
----|----|----
| Space | Recording Start Standby / Recording Stop | |
| r | Resolution change 16bit/24bit (default: 16bit) | Set by BIT_RES switch at power-on |
| s | Manual split | |
| b | Auto blank split on/off (default: on) | Stored to flash (deferred until recording is stopped) |
| f | RF64 WAV support on/off (default: off, only while not recording) | Stored to flash |
| v | Verbose for monitoring messages | |
| w | Configure Wi-Fi (for Raspberry Pi Pico W only) | Stored to flash when Wi-Fi connection succeeds |
| h | Help | |

### Recording folder and file names
* A new folder is created in the root directory at every power-on, and all files of the session are recorded in it.
  * Folder name is a 3-digit (or more) number following the existing ones: `001`, `002`, ..., `999`, `1000`, ...
  * If the last folder is empty (no file, or only WAV files of header size or less left by power-off during standby, and the log file with only the line written at boot), it is deleted and recreated with the same number instead of creating a new one.
* WAV file: `<folder>/<folder>_record_<suffix>.wav` (e.g. `004/004_record_001.wav`). The suffix starts from 1 at every power-on.
* Log file: `<folder>/log_<folder>.txt` (e.g. `004/log_004.txt`), starting with a line of version, board and card written at boot

### Recording start/stop/split features
* Standby recording start while silence and auto start when sound detected
* Auto stop and standby restart when long blank detected
* Auto split of WAV file when short blank detected
* Manual immediate split of WAV file without gap

### WAV file size and RF64
* Standard WAV (RIFF) file is limited to 4 GB because of its 32-bit size fields. (about 2 hours 4 minutes in 24bit 96.0 KHz, about 1 hour 2 minutes in 24bit 192.0 KHz)
* RF64 WAV support off (default): WAV file is split immediately without gap before reaching 4 GB.
* RF64 WAV support on: WAV file is not split by its size, and it is finalized as RF64 ([EBU Tech 3306](https://tech.ebu.ch/publications/tech3306)) only if it exceeds 4 GB.
  * WAV file of 4 GB or less is standard WAV (RIFF) with 80 bytes header including `JUNK` chunk reserved for `ds64` chunk of RF64.
    Most of software read it correctly, but software assuming fixed 44 bytes header may fail.
  * RF64 WAV file can be read by RF64-aware software such as Audacity, ffmpeg, SoX and foobar2000.
  * RF64 is available only on exFAT card. On FAT32 card, WAV file is split before reaching 4 GB as same as off (warning is shown in help and log)
    because FAT32 file system limits file size to 4 GB.
  * [WAV Tagger Tool](#wav-tagger-tool) supports both of them.

### LED indicator
* Steady ON: Stand-by (ready to start recording).
* Slow blink (0.5 s ON / 0.5 s OFF): Recording is on-going.
* Fast blink (0.1 s ON / 0.1 s OFF): Background file processes to close previous file and prepare next file are on-going. During this term, no command requests can be accepted.
* Heartbeat (50 ms pulse once per second): Wi-Fi / NTP connection is in progress (Raspberry Pi Pico W / Pico 2 W only).
* Repeated burst of N blinks (0.2 s each) with a pause: indicating errors. The number of blinks identifies the error (see log on serial console).

## microSD card
### Card recommendation for Hi-Res recording
* The most severe situation for bandwidth is to start suceeeding track recording when previous long-time track more than 20 minutes has to be closed.
* With following recommended microSD cards, recording in 24bit 96.0 KHz will be stable as far as experimentally confirmed.
* 176.4 KHz and 192.0 KHz (microSD card by SDIO only) are supported only with Samsung PRO Plus 256GB and Kioxia Exceria G2 256GB below. Other cards are not supported for them: audio gaps were observed with a lower grade card, whose write latency sometimes exceeded the buffer margin (about 79 ms at 192.0 KHz).
* Format micorSD card in exFAT with [official SD Card Formatter](https://www.sdcard.org/downloads/formatter/) before usage. 

| # | Vendor | Product Name | Part Number | Comment |
----|----|----|----|----
| 1 | Samsung | PRO Plus 256GB | MB-MD256SA | 24bit/96KHz is stable. 24bit/192KHz (SDIO) is stable. |
| 1 | Kioxia | Exceria G2 256GB | LMEX2L256GG2 | 24bit/96KHz is stable. 24bit/192KHz (SDIO) is stable. |
| 3 | SanDisk | Extreme PRO 256GB | SDSQXCD-256G-GN6MA | 24bit/96KHz is stable. 176.4KHz / 192KHz are not supported (less margin than the above two). |
| 3 | SanDisk | Ultra Go 128GB | SDSQUGN-128G-GN6MN | 24bit/96KHz is expected to be stable (24bit/192KHz (SDIO) with 4 GB split had no error, with the same margin as Extreme PRO). 176.4KHz / 192KHz are not supported. |

<img src="doc/samsung-pro-plus-256gb.jpg" width="80" /> <img src="doc/kioxia_exceria_g2_256g.jpg" width="80" /> <img src="doc/sandisk-extreme-pro-256gb.jpg" width="80" /> <img src="doc/sandisk-ultra-go-128gb.png" width="80" />

### Number of files in a folder
* Opening or creating a file takes longer as the number of files in the directory increases, because the directory is searched linearly, and it gradually reduces the margin against audio gaps.
  Deleted files also keep making the search longer until the directory is newly created (or the card is formatted).
* Because files are recorded in a new folder for each power-on, the search is kept short without formatting the card.
  The folder is set as the current directory, so the root directory is not searched while recording even if many files (or deleted files) are left in it.
* As a guideline, keep the number of files recorded in a single power-on session (in a folder) 200 or less. Beyond that, audio gaps may occur at WAV file split (auto blank split, manual split and split at 4 GB) because the search in the folder becomes longer.
  If more files are expected in continuous operation, it is recommended to power off and on at a convenient time, so that a new folder is created automatically.

### File timestamp
* File timestamp is synchronized to NTP if using Raspberry Pi Pico W and connected to Wi-Fi.
* Otherwise, timestamp starts from 0:00 a.m. Jan. 1st, 2024 (UTC+0).
* exFAT format (thus, > 64GB SD-XC cards) is recommended to reflect timezone.
* In case of FAT32 format, timestamp cannot reflect timezone, therefore, it's always shown as UTC+0 time.

### Card trouble shooting
* In case of card mount error or fundamental access errors, please confirm with [FatFs test](lib/pico_fatfs_customized/test). It accesses the card by SPI only, so it doesn't work on a board with only the SDIO wiring, and the power must be turned off and on after it to use SDIO again

## WAV Tagger Tool
The [wav_tagger](wav_tagger/) directory contains a Python tool for post-processing recorded WAV files. It automatically merges or splits WAV files based on album metadata (YAML format) and adds ID3v2.3 tags with UTF-8 encoding. This tool is particularly useful for organizing WAV files recorded with the auto blank split feature.

For detailed usage and installation instructions, see [wav_tagger/README.md](wav_tagger/README.md).

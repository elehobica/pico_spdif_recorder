# Change Log
All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](http://keepachangelog.com/)
and this project adheres to [Semantic Versioning](http://semver.org/).

## [Unreleased]
### Added
* Add microSD access by 4-bit SD bus (SDIO) with PIO and DMA on the board with DAT0-3 also wired to GP8-11, detected at boot without card or pull-ups, with High Speed mode (up to 50 MHz) if the card supports it and sampling timing calibrated at mount (SPI is used on the board without the wiring, or if the card is still in SPI mode after SPI firmware until power cycle; a board with only the SDIO wiring is also supported)
### Changed
* Accept S/PDIF input up to 192.0 KHz when the microSD card is accessed by SDIO (up to 96.0 KHz by SPI as before), supported only with the recommended cards confirmed for it
* Show version, board and card info in help ('h' command) as well as at boot
* Keep WAV files on exFAT contiguous so that no FAT chain is written in periodic sync and finalize: the WAV header is written at the first write of audio data instead of when the file is prepared, and the log file gets its first line (version, board and card) at boot
* Shorten finalize of a WAV file split at 4 GB during recording (about 9 sec before) by not seeking back to its end before closing it
* Update pico_spdif_rx to keep its DMA channels and PIO state machine claimed while S/PDIF receiving is started, and to cancel its pending restart when stopped
* Introduce FatFs R0.16 with patch 1 and 2 (previously R0.15) by updating pico_fatfs

## [1.1.0] - 2026-10-21
### Added
* Add periodic `f_sync` of WAV file every 64 MB on core0 to write exFAT FAT chain gradually instead of at once in finalize (configurable by `PERIODIC_SYNC_MBYTES` or `-s` option of `build_docker.sh`, 0 to disable)
* Add RF64 WAV support for WAV file over 4 GB on exFAT card as `CFG_SUPPORT_RF64_WAV` (default: off, toggled by `f` command)
  * WAV file of 4 GB or less is kept as standard WAV (RIFF) with `JUNK` chunk, and converted to RF64 at finalize only if it exceeds 4 GB
  * WAV file is split before reaching 4 GB as before when RF64 WAV support is off or the card is FAT32
* Add RF64 WAV and `JUNK` chunk support to wav_tagger (`wav_io.py`), and copy audio data in blocks to handle huge WAV files
### Changed
* Ignore S/PDIF input above 96 KHz (176.4 KHz and 192.0 KHz) as no signal by `spdif_rx_set_max_samp_freq()` of updated pico_spdif_rx
* Record files in a new folder created at every power-on (`001`, `002`, ...) to keep the directory search short without formatting the card (the last folder is recreated if empty)
  * The folder is set as the current directory to open files without searching the root directory
  * WAV file name is changed to `<folder>/<folder>_record_<suffix>.wav` with the suffix starting from 1 at every power-on, and log file name to `<folder>/log_<folder>.txt`
  * `last_suffix.txt` is no longer used
* Sort WAV files in natural order in wav_tagger (e.g. `record_999.wav` before `record_1000.wav`)
### Removed
* Remove `c` command (clear WAV file suffix) because the suffix starts from 1 in a new folder at every power-on
### Fixed
* Fix audio gap at the beginning of next file after splitting large WAV file (e.g. at 4 GB limit) caused by long FATFS blocking in finalize
* Fix audio gap and pre-roll corruption at recording start by preparing the first WAV file at standby start
* Fix FATFS work area declared as local variable of mount function, which kept being referred to after mount
* Fix WAV data size not aligned to sample frame when trailing blank is truncated
* Fix audio gaps around WAV file split (e.g. at 4 GB limit) when many files exist in the directory, by writing log file on core0 with the file kept open instead of opening log file and suffix info file on core1 at the split
* Fix writing to WAV file which failed to be created (e.g. `f_open` error), and stop recording (or standby) with error LED indication instead

## [1.0.7] - 2026-10-17
### Changed
* Support pico-sdk 2.3.0
* Support persistence for auto blank split function as `CFG_AUTO_BLANK_SPLIT`
* Move firmware version from flash parameter to constant `APP_VERSION` in `src/version.h`
### Fixed
* Reject Wi-Fi configuration command while recording to avoid flash programming during recording

## [1.0.6] - 2026-06-08
### Added
* Add `build_docker.sh` for Docker-based local build (mirrors CI workflow)
* Add Wi-Fi / NTP connecting heartbeat LED pattern on Pico W / Pico 2 W (50 ms pulse per second)
### Changed
* Stand-by LED is now steady ON (previously OFF)
* Refactor Wi-Fi connect to async polling so LED can be driven safely from the main thread
### Fixed
* Avoid redundant Wi-Fi connect retries on successful connection

## [1.0.5] - 2026-03-21
### Added
* Add wav_tagger environment as a helper tool for generated wav file post-processing
### Changed
* Replace set-version action with composite script
### Fixed
* Revise PIN_SWITCH_24BIT switch capture timing to avoid initial mis-judgment

## [1.0.4] - 2025-06-14
### Added
* Add adaptive blank level detection
* Add Raspberry Pi Pico 2 series boards
* Add GiHub Actions for build and release
### Changed
* Use pico_flash_param submodule
* Support pico-sdk 2.1.1 (previously 1.5.1)
* Log only when recording done on log file
### Fixed
* Add workaround for mount fail case of Samsung PRO Plus card

## [1.0.1] - 2024-03-30
### Added
* Support Raspberry Pi Pico W to reflect timestamp from NTP
* Store Wi-Fi configuration in user flash (Pico W only)
* Show errors by LED blink
* Have a little blank time before emerging sound at start (PRE_START_SEC)
### Changed
* Introduce FatFs R0.15 (previously R0.14b)
* Confirm bandwidth situation and revise card recommendation (Samsung PRO Plus 256GB is the best currently)
### Fixed
* Fix bug for seek position in case of large size file when closing file

## [1.0.0] - 2024-02-12
* Initial release
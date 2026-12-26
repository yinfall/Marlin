# Virtual Storage v1 (experimental)

The MCU owns print state. The server provides one read-only directory and answers offset reads. The existing SD/USB drivers, FAT filesystem, M20 listing and host serial protocol stay independent. The block driver exposes a synchronous boolean readBlock, and MULTI_VOLUME selects between SD and USB. A file-level reader avoids both synchronous FAT cache misses over the link and sharing a live Linux volume with a second filesystem driver.

## Build and control

Enable SDSUPPORT and VIRTUAL_STORAGE. Configure a dedicated VIRTUAL_STORAGE_SERIAL_PORT and VIRTUAL_STORAGE_BAUDRATE (250000, 8N1 — exact 0.00% clock match on both F1C100s `6,250,000 / 25` and STM32F401 `42M / 16 / 10.5`). Leave VIRTUAL_STORAGE_ENCODER disabled until the board header supplies verified VIRTUAL_STORAGE_EN1_PIN, VIRTUAL_STORAGE_EN2_PIN and VIRTUAL_STORAGE_ENC_PIN. It samples active-low inputs in idle, with four transitions per step by default. The STM32 binding uses a standalone HardwareSerial so file contents never enter the host emergency parser. The client uses 4096 bytes of lookahead plus framing and metadata. This option targets boards with sufficient free RAM.

For compile testing only, use a disposable copy of the default configs, BOARD_CREALITY_V24S1_301F4, SERIAL_PORT 1, SDSUPPORT, FAN_SOFT_PWM and PlatformIO environment STM32F401RC_creality. Compare disabled, enabled, and enabled with POWER_LOSS_RECOVERY. These are build checks only. No machine settings or encoder wiring have been verified.

- M23 vs:/example.gcode selects a remote file. Selection completes asynchronously. Wait for the file-selected message or issue a plain M24 immediately. M25 cancels a pending start. Use M524 to abort a pending selection or a running or paused remote job.
- M26 S<byte> repositions the open stream and drops unread bytes and partial lines. As with SD, seeking does not flush previously queued commands. M27 reports the consumed position. M27 C shows the virtual filename.
- The queue preserves incomplete lines separately from host slots and commits through the existing parser and ring. Only a confirmed size boundary finishes the job. Link failure stops fetching, exits waits and requests the native abort path. Reconnect requires a new selection.
- Local media insertion, removal, recovery save and recovery purge must not affect a virtual job or destroy a previous local record. Remote power-loss recovery, remote M32 subcalls, nested directories, uploads and remote M20 browsing are outside v1.

## Ender-3 S1 F401 integration build

Paired screen Linux firmware repository: `https://github.com/yinfall/ender3s1-screen-linux` (branch `marlin-virtual-storage`).

Run `python buildroot/tests/virtual-storage/build_s1.py` from the Marlin root with PlatformIO installed in that Python environment. It downloads and checksums the [Marlin S1 F4 configuration](https://github.com/MarlinFirmware/Configurations/tree/d87024602c33cc8511d8d5a6e4a3b3de1e3b20b1/config/examples/Creality/Ender-3%20S1/STM32F4), builds a temporary source copy, then writes the binary (`s1-f401-integration.bin`) and the two effective configuration headers to `.pio/s1-virtual-storage/`. The build does not upload automatically; flash it via SD card (`STM32F4_UPDATE/<8.3-name>.bin`) or one-click OTA from the paired Linux screen (`POST /api/firmware/upload` + `ActFlashMcu`).

Key integration overrides in `build_s1.py`:
- Replaces Jyers DWIN and LCD-only tramming/sorting with `VIRTUAL_STORAGE` on USART2 (`PA2`/`PA3`, 250000 baud, `RX_BUFFER_SIZE 2048`, with `Marlin::kill()` fault forwarding via `0xE1`) and rotary encoder on EXP3 (`PB15`, `PB12`, `PB14`, 4 pulses/detent).
- Enables stable Marlin 2.1.3 high-speed motion: `INPUT_SHAPING_X`/`Y` (`M593`, defaults `X=45 Hz` / `Y=35 Hz`, `SHAPING_MIN_FREQ 20.0`, `SHAPING_MAX_STEPRATE 24000`), `SMOOTH_LIN_ADVANCE` (includes `INPUT_SHAPING_E_SYNC`), `BLOCK_BUFFER_SIZE 32`, `BUFSIZE 8`, `S_CURVE_ACCELERATION` disabled, and raised ceilings (`DEFAULT_MAX_ACCELERATION {4000, 3000, 200, 5000}`, `DEFAULT_ACCELERATION 2000`, `DEFAULT_TRAVEL_ACCELERATION 2500`, `DEFAULT_RETRACT_ACCELERATION 1500`, `DEFAULT_EJERK 10.0`).
- Preserves upstream bed origin (`X_MIN_POS 0`, `Y_MIN_POS 0`); bed-origin alignment is handled in the slicer machine profile. After first flash, restore/calibrate EEPROM (`M502`, `M851`, `M301`, `M304`, `M593`, heated `G28` + `G29`, `M500`).

With park-on-pause enabled, the screen confirms a waiting M125 directly. It must not dismiss an unrelated filament prompt. Host interaction may still be needed for filament changes.

For a future supervised check, `buildroot/tests/virtual-storage/markers.gcode` contains only comments and M118 messages. The expected output is VS-000 through VS-255, once each and in order. It spans multiple prefetch windows and has an unterminated final line. Use a host log to check for gaps or duplicates. This checks the file path only. Native pause, end-of-print and cancellation routines can have other machine effects.

## Serial framing

Each frame starts and ends with 7E. Escape 7E and 7D with 7D followed by the original byte XOR 20 (all hexadecimal). The unescaped, little-endian frame has version 01, one opcode, a 32-bit server session, a 32-bit sequence, a 32-bit offset or cursor, 0–512 payload bytes and CRC16 over everything preceding the CRC. Use polynomial 1021, initial FFFF, no reflection or final XOR. The frame boundary supplies the length.

| Code | Exchange |
| --- | --- |
| 01 | READY, sequence zero, repeated every 500 ms until HELLO |
| 02 | MCU HELLO, response is a NUL-terminated device name followed by volume ID 1 and a NUL-terminated label |
| 03 | PING, empty response |
| 41 | LIST from cursor zero, one filename per response, increment cursor until empty |
| 42 | OPEN with a single filename, response is a uint32 file size |
| 43 | READ at the requested offset, exactly min(512, remaining) bytes |
| 44 | CLOSE, releases the current handle |
| 7F | Storage failure, never EOF |
| C1 | EVENT every 100 ms when available, 56 bytes (+ optional trailing `sd_name` up to 39 bytes): state, percent, signed knob delta, button bits (bit0 click, bit1 long press >=650 ms), nozzle/bed temp (0.1 °C) & target (°C), XYZ position (0.01 mm), Z-offset (0.01 mm), feedrate/flow %, fan PWM (0–255), status flags, elapsed seconds, `cmd_sdpos`, `pos_e` (0.01 mm), `flags2` (bit0 `sd_mounted`, bit1 `local_sd_job`, bit2 `link_paused`, bit3 `rel_e`, bit4 `rel_xyz`), `sd_entry_idx`, `sd_entry_count`, `sd_entry_size`, `job_filesize` |
| 81 | CONTROL response to EVENT: 1+filename start, 2 pause, 3 resume, 4 cancel, 5+gcode inject (<=63 B), 6/7 hotend/bed °C (i16), 8 fan PWM (u8), 9/10 feedrate/flow % (u16), 11 babystep Z (i16, 0.01 mm), 12 leveling enable (u8), 13 cooldown, 14 user confirm, 15 quickstop, 16 E-stop, 17 `ActSdList` (+u16 start index), 18 `ActStartLocal` (+DOS/path name), 19 `ActStartAt` (+u32 byte offset + virtual filename for PLR resume), 20 `ActFlashMcu` (+virtual firmware path `fw/<name>.bin` copied to `STM32F4_UPDATE/` & reboot) |
| E1 | FAULT_MSG one-way emergency frame sent synchronously inside `Marlin::kill()` before `cli()`, carrying ASCII halt reason (up to 96 B, e.g. `Probing Failed`, `Heating Failed: E1`); displayed on screen and logged to `/mnt/cache/marlin_fault.log` |

State values 0–7 are idle, opening, selected, printing, paused, finishing, busy and error. A normal reply echoes opcode, session, sequence and offset. Only one request is in flight. The server caches its last reply, including control actions. Retries reuse the sequence after 200 ms, at most three times. Missing TX capacity for 800 ms also faults. The server drops abandoned sessions after three seconds. CRC protects against corruption. It provides no authentication.

## Probe waits and diagnostics

During long `safe_delay()` calls the foreground loop pumps UART every 10 ms and retains the 50 ms thermal service interval. The pump reuses the last telemetry snapshot without encoder input or directory entries. Only the normal idle task consumes controls. A queued control blocks a new EVENT until it is consumed.

EVENT with byte 45 equal to FF can carry a diagnostic suffix instead of a filename. Byte 56 is D4. Little-endian uint32 fields at offsets 57, 61, 65 and 69 carry maximum service gap in milliseconds, MCU receive errors, MCU retry attempts and link pauses since MCU startup. Byte 73 is the last known pause cause (0 none, 1 link, 2 screen/web, 3 filament change, 4 runout, 5 M25). These counters have a different lifetime from the Linux UART server counters. When byte 45 is a directory index, offsets 48 and 52 instead hold file size and packed FAT modification date/time (date in high 16 bits).

A D5 marker at offset 74 extends D4 without changing the 96-byte EVENT limit. Bytes 75–78 hold the last link pause failure (0 none, 1 new session, 2 rejected request, 3 stalled UART, 4 missing reply), unescaped bytes sent, frame length excluding delimiters, and parser command letter. Little-endian fields at 79, 81 and 85 are the command number (u16), MCU uptime in ms (u32) and committed file offset (u32). Offsets 89, 91 and 93 hold maximum service gaps in ms (u16, saturated) observed with G28 or G29 selected or at a BL24CXX byte boundary. These measurements can overlap and do not measure total command duration.

The S1 uses a 256-byte TX ring. A delayed service call with space to write continues the same frame. A continuously full ring still faults after 800 ms. The BL24CXX driver pumps the transport after each completed byte transaction, outside the I2C exchange. While a virtual job is disconnected, queue input stays suspended until OPEN and seek complete. The local TF file is never used as a fallback.

## Host tests

From the Marlin root under Linux or WSL, with gcc, g++, libutil and sanitizer support, run:

    bash buildroot/tests/virtual-storage/loopback.sh ../ender3s1_F1C100s_screen

To include the LVGL UI, set LVGL_SOURCE to the absolute path of an LVGL v9.2.2 checkout. MARLIN_TEST_FRAME optionally names a raw 272×480 XRGB8888 output file. Tests use a PTY and a temporary file, with no printer or physical UART. They cover discovery, file enumeration, read retry, duplicate replies, seek, EOF, file mutation, server loss, stalled TX, rediscovery and symlink rejection. UI tests also exercise selection confirmation and pause, resume and cancellation replies.

Hardware acceptance still requires UART throughput and overrun measurements under planner load, cache low water marks, RAM peak, encoder polarity, independent reboots, real SD insertion and removal and recovery-file retention. Do not infer hardware readiness from the host tests.

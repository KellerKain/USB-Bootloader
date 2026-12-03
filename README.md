# ECGR 4101 Lab 3: USB Bootloader

A USB CDC bootloader for the NUCLEO-L496ZG-P. The bootloader receives a new application image from a Python script over USB, writes it to flash, and jumps to it when the USER button is pressed.

**Demo video:** https://www.youtube.com/watch?v=0hbYX5GZXPU

## Repository layout

| Folder | Contents |
|---|---|
| `Bootloader/` | CubeMX/CMake bootloader project, linked at `0x08000000` (64 KB) |
| `Application/` | CubeMX/CMake blink application, linked at `0x08010000` (960 KB) |
| `Python_Sender/` | `send_firmware.py`, the host-side sender |
| `Firmware/` | Prebuilt images: `firmware_v1.bin` (slow blink) and `firmware_v2.bin` (fast blink) |

## How it works

### Update-mode trigger
After reset, the bootloader starts USB and waits. The board shows up as a virtual COM port. A transfer starts when the PC sends the 4-byte image size. Pressing USER instead launches the installed application.

### Receiving and writing flash
1. The bootloader checks the size, erases all 480 application pages (pages 32 to 511), and replies `R`.
2. The image arrives in packets (see the protocol below). Bytes are collected into 8-byte double words and programmed starting at `0x08010000`. The last double word is padded with `0xFF`.
3. Flash is unlocked before erasing and locked again when the transfer finishes.

### Jump to the application
Pressing USER (B1) makes the bootloader:
1. check that the app's stack pointer and reset vector look valid
2. shut down USB, the clocks and the interrupts
3. set `SCB->VTOR = 0x08010000`, load the app's initial MSP, and branch to its reset handler

The jump is blocked while a transfer is running, or if the last transfer didn't finish.

### Python protocol (Bonus C: reliable transfer)
```
PC    -> board : image size (uint32, little-endian)
board -> PC    : 'R'  erase done
PC    -> board : packet = seq (uint16) | len (uint16) | data (<= 256 bytes) | crc32 (uint32)
board -> PC    : 'A'  chunk OK and programmed     'N'  chunk rejected
                 ... repeat for each chunk ...
board -> PC    : 'K'  image complete              'E'  flash error
```
- The bootloader checks each packet's CRC-32, sequence number and length **before** writing anything to flash. A rejected chunk never reaches flash, so it is safe to resend.
- The script resends a chunk on `N`, or if no reply arrives within 1 s, up to 5 tries.
- If the PC resends a chunk that was already programmed (because its ACK was lost), the bootloader ACKs it again without rewriting it.
- If a packet stops arriving halfway, the bootloader discards the partial packet after 100 ms so the resend starts clean.
- USB already checks its own packets with a CRC. This protocol covers problems above that layer, such as host write failures, stalls, and buffering bugs.

### LEDs
| LED | Meaning |
|---|---|
| LD1 (green) | App heartbeat: 500 ms (v1) or 100 ms (v2) |
| LD2 (blue) | Bootloader: transfer complete |
| LD3 (red) | Bootloader: erase or program error |

## Setup

Python packages:
```bash
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

Both USB cables must be connected: ST-LINK for programming, and USB OTG for the bootloader's COM port.

## Building

Build from the STM32 / CMake panel in VS Code, or from a terminal:
```bash
cd Bootloader
cmake --preset Debug
cmake --build build/Debug
```

For the application, set `#define FAST_BLINK 0` (v1, slow) or `1` (v2, fast) in `Application/Core/Src/main.c`, then build the same way. The image is written to `Application/build/Debug/ECGR4101_Lab3_Application.bin`. Copy it to `Firmware/firmware_v1.bin` or `firmware_v2.bin` so that `send_firmware.py 1` / `2` uses it.

## Flashing over ST-LINK (one time)

`STM32_Programmer_CLI` comes with the STM32Cube VS Code extension and isn't on PATH by default.

```bash
# Bootloader (only writes the first 64 KB, so the app is left alone)
STM32_Programmer_CLI -c port=SWD -w Bootloader/build/Debug/ECGR4101_Lab3_Bootloader.elf -v -rst

# Starting application: a raw .bin needs the address 0x08010000
STM32_Programmer_CLI -c port=SWD -w Firmware/firmware_v1.bin 0x08010000 -v -rst
```

## Updating firmware over USB

1. Press **RESET** (black). The bootloader starts and its COM port appears.
2. Send an image:
   ```bash
   .venv\Scripts\python Python_Sender\send_firmware.py 2
   ```
3. Press **USER** (blue) to launch the application.

More options:
```bash
.venv\Scripts\python Python_Sender\send_firmware.py 1                    # slow-blink image
.venv\Scripts\python Python_Sender\send_firmware.py path\to\app.bin      # any .bin
.venv\Scripts\python Python_Sender\send_firmware.py 2 --port COM7        # skip port auto-detect
.venv\Scripts\python Python_Sender\send_firmware.py 2 --corrupt-chunk 10 # demo a NAK + retry
```

Expected output for the `--corrupt-chunk` demo:
```
Erasing application flash... done (10.6 s)
Chunk 10: NAK on attempt 1/5
Programmed in 1.6 s, 1 retries.
Update complete. Press the blue USER button to start the application.
```

> Don't type into the bootloader's COM port with a terminal program like PuTTY. The bootloader treats any 4 bytes as a size header and erases the app.

## Verifying flash (optional)
Read the app region back and compare it with the `.bin`:
```bash
STM32_Programmer_CLI -c port=SWD mode=HOTPLUG -u 0x08010000 13752 C:\path\to\readback.bin
```

"""Send an application image to the STM32 USB CDC bootloader.

Protocol (must match Bootloader/Core/Src/main.c):
    PC  -> board : 4-byte little-endian image size
    board -> PC  : 'R' once the application flash region is erased
    PC  -> board : raw .bin bytes
    board -> PC  : 'K' when every byte is programmed ('E' on any error)

Usage:
    python send_firmware.py 1                 # Firmware/firmware_v1.bin (slow blink)
    python send_firmware.py 2                 # Firmware/firmware_v2.bin (fast blink)
    python send_firmware.py path/to/app.bin   # any image
    python send_firmware.py 2 --port COM5     # skip auto-detection
"""

import argparse
import struct
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

# USB IDs the CubeMX CDC device enumerates with (STMicroelectronics Virtual COM Port).
# The ST-LINK's own VCP uses the same vendor ID but a different product ID.
BOOTLOADER_VID = 0x0483
BOOTLOADER_PID = 0x5740

APP_MAX_SIZE = 960 * 1024
CHUNK_SIZE = 64          # one USB full-speed bulk packet
ERASE_TIMEOUT_S = 30     # 480 page erases take roughly 10-12 s
DONE_TIMEOUT_S = 10

STATUS_READY = b"R"
STATUS_DONE = b"K"
STATUS_ERROR = b"E"

FIRMWARE_DIR = Path(__file__).resolve().parent.parent / "Firmware"


def resolve_image(arg: str) -> Path:
    if arg in ("1", "2"):
        return FIRMWARE_DIR / f"firmware_v{arg}.bin"
    return Path(arg)


def find_port() -> str:
    matches = [p for p in list_ports.comports()
               if p.vid == BOOTLOADER_VID and p.pid == BOOTLOADER_PID]
    if len(matches) == 1:
        return matches[0].device
    if not matches:
        print("Bootloader COM port not found. Is the board running the bootloader")
        print("with the USB OTG (user USB) port connected? Available ports:")
    else:
        print("Several bootloader ports found; pick one with --port:")
    for p in list_ports.comports():
        print(f"  {p.device}: {p.description} [{p.hwid}]")
    sys.exit(1)


def wait_for_status(ser: serial.Serial, timeout_s: float) -> bytes:
    ser.timeout = timeout_s
    reply = ser.read(1)
    if not reply:
        raise TimeoutError
    return reply


def main() -> int:
    parser = argparse.ArgumentParser(description="Send firmware to the USB bootloader")
    parser.add_argument("image", help="1, 2, or a path to a .bin file")
    parser.add_argument("--port", help="serial port, e.g. COM5 (default: auto-detect)")
    args = parser.parse_args()

    image_path = resolve_image(args.image)
    if not image_path.is_file():
        print(f"Image not found: {image_path}")
        return 1

    firmware = image_path.read_bytes()
    size = len(firmware)
    if size == 0 or size > APP_MAX_SIZE:
        print(f"Invalid image size: {size} bytes (max {APP_MAX_SIZE})")
        return 1

    port = args.port or find_port()
    print(f"Image : {image_path.name} ({size} bytes)")
    print(f"Port  : {port}")

    with serial.Serial(port, 115200, timeout=1, write_timeout=5) as ser:
        ser.reset_input_buffer()

        # 1. Size header, then wait for the erase to finish
        ser.write(struct.pack("<I", size))
        print("Erasing application flash...", end="", flush=True)
        start = time.monotonic()
        try:
            reply = wait_for_status(ser, ERASE_TIMEOUT_S)
        except TimeoutError:
            print("\nNo reply from bootloader. Press RESET on the board and try again.")
            return 1
        if reply != STATUS_READY:
            print(f"\nBootloader rejected the transfer (reply {reply!r}).")
            return 1
        print(f" done ({time.monotonic() - start:.1f} s)")

        # 2. Stream the image. The bootloader NAKs USB packets while it is
        #    programming, so writes block naturally instead of overrunning it.
        start = time.monotonic()
        for offset in range(0, size, CHUNK_SIZE):
            ser.write(firmware[offset:offset + CHUNK_SIZE])
            sent = min(offset + CHUNK_SIZE, size)
            print(f"\rSent {sent}/{size} bytes", end="", flush=True)
        ser.flush()

        # 3. Wait for the final status
        try:
            reply = wait_for_status(ser, DONE_TIMEOUT_S)
        except TimeoutError:
            print("\nNo completion reply from bootloader.")
            return 1
        if reply != STATUS_DONE:
            print(f"\nBootloader reported an error while programming (reply {reply!r}).")
            return 1
        print(f"\nProgrammed in {time.monotonic() - start:.1f} s.")

    print("Update complete. Press the blue USER button to start the application.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

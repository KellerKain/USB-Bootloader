"""Send an application image to the STM32 USB CDC bootloader.

Protocol (must match Bootloader/Core/Src/main.c):
    PC  -> board : 4-byte little-endian image size
    board -> PC  : 'R' once the application flash region is erased
    PC  -> board : packets of  seq(2) | len(2) | data(<=256) | crc32(4)
    board -> PC  : 'A' (good, programmed) or 'N' (bad, resend) per packet
    board -> PC  : 'K' after the last packet ('E' on a flash error)

Each packet is resent (up to MAX_TRIES times) on 'N' or if no reply
arrives within ACK_TIMEOUT_S.

Usage:
    python send_firmware.py 1                 # Firmware/firmware_v1.bin (slow blink)
    python send_firmware.py 2                 # Firmware/firmware_v2.bin (fast blink)
    python send_firmware.py path/to/app.bin   # any image
    python send_firmware.py 2 --port COM5     # skip auto-detection
    python send_firmware.py 2 --corrupt-chunk 10   # test: break chunk 10 once
"""

import argparse
import struct
import sys
import time
import zlib
from pathlib import Path

import serial
from serial.tools import list_ports

# USB IDs the CubeMX CDC device enumerates with (STMicroelectronics Virtual COM Port).
# The ST-LINK's own VCP uses the same vendor ID but a different product ID.
BOOTLOADER_VID = 0x0483
BOOTLOADER_PID = 0x5740

APP_MAX_SIZE = 960 * 1024
CHUNK_SIZE = 256         # must match CHUNK_MAX in the bootloader
ERASE_TIMEOUT_S = 30     # 480 page erases take roughly 10-12 s
ACK_TIMEOUT_S = 1        # longer than the bootloader's 100 ms idle timeout
MAX_TRIES = 5
DONE_TIMEOUT_S = 10

STATUS_READY = b"R"
STATUS_DONE = b"K"
STATUS_ERROR = b"E"
STATUS_ACK = b"A"
STATUS_NAK = b"N"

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


def build_packet(seq: int, data: bytes) -> bytes:
    header = struct.pack("<HH", seq, len(data))
    crc = zlib.crc32(header + data)
    return header + data + struct.pack("<I", crc)


def main() -> int:
    parser = argparse.ArgumentParser(description="Send firmware to the USB bootloader")
    parser.add_argument("image", help="1, 2, or a path to a .bin file")
    parser.add_argument("--port", help="serial port, e.g. COM5 (default: auto-detect)")
    parser.add_argument("--corrupt-chunk", type=int, metavar="N",
                        help="test: flip a bit in chunk N on its first send")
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

        # 2. Send the image one packet at a time and wait for an ACK
        start = time.monotonic()
        retries = 0
        for seq, offset in enumerate(range(0, size, CHUNK_SIZE)):
            packet = build_packet(seq, firmware[offset:offset + CHUNK_SIZE])

            for attempt in range(1, MAX_TRIES + 1):
                to_send = packet
                if seq == args.corrupt_chunk and attempt == 1:
                    corrupted = bytearray(packet)
                    corrupted[4] ^= 0x01        # first data byte
                    to_send = bytes(corrupted)

                ser.reset_input_buffer()        # drop any stale reply
                ser.write(to_send)
                try:
                    reply = wait_for_status(ser, ACK_TIMEOUT_S)
                except TimeoutError:
                    reply = None

                if reply == STATUS_ACK:
                    break
                if reply == STATUS_ERROR:
                    print(f"\nBootloader reported a flash error on chunk {seq}.")
                    return 1
                retries += 1
                reason = "NAK" if reply == STATUS_NAK else "timeout"
                print(f"\nChunk {seq}: {reason} on attempt {attempt}/{MAX_TRIES}")
            else:
                print(f"\nChunk {seq} failed {MAX_TRIES} times, giving up.")
                return 1

            sent = min(offset + CHUNK_SIZE, size)
            print(f"\rSent {sent}/{size} bytes", end="", flush=True)

        # 3. Wait for the final status
        try:
            reply = wait_for_status(ser, DONE_TIMEOUT_S)
        except TimeoutError:
            print("\nNo completion reply from bootloader.")
            return 1
        if reply != STATUS_DONE:
            print(f"\nBootloader reported an error while programming (reply {reply!r}).")
            return 1
        print(f"\nProgrammed in {time.monotonic() - start:.1f} s, {retries} retries.")

    print("Update complete. Press the blue USER button to start the application.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

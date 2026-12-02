import argparse
import struct
import sys
import time
import zlib
import serial

CHUNK_MAX = 256
MAX_RETRIES = 5

BL_STATUS_READY = b"R"
BL_STATUS_DONE  = b"K"
BL_STATUS_ERROR = b"E"
BL_STATUS_ACK   = b"A"
BL_STATUS_NAK   = b"N"


def read_status(ser: serial.Serial, timeout: float = 1.0) -> bytes:
    """Read a single status byte from the bootloader within timeout."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        data = ser.read(1)
        if data:
            return data
    return b""


def send_firmware(port: str, baudrate: int, bin_path: str, corrupt_test: bool = False) -> None:
    with open(bin_path, "rb") as f:
        firmware = bytearray(f.read())

    image_size = len(firmware)
    if image_size == 0:
        raise ValueError("Firmware file is empty.")

    # Compute whole-image IEEE 802.3 CRC-32 over the raw .bin bytes
    image_crc = zlib.crc32(firmware) & 0xFFFFFFFF
    print(f"Loaded {bin_path}: {image_size} bytes | Image CRC32: 0x{image_crc:08X}")

    # Optional test flag: flip a bit in the payload AFTER computing image_crc
    # so packet CRCs still pass, testing the bootloader's final flash read-back check
    if corrupt_test:
        print("WARNING: --corrupt-test enabled, flipping 1 bit in payload...")
        firmware[0] ^= 0x01

    with serial.Serial(port, baudrate=baudrate, timeout=0.1) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        # 1. Send 8-byte little-endian header: [image_size (4B)][image_crc32 (4B)]
        header = struct.pack("<II", image_size, image_crc)
        ser.write(header)
        ser.flush()

        # 2. Wait for 'R' (flash erase of 480 pages can take several seconds)
        print("Erasing application flash...")
        status = read_status(ser, timeout=15.0)
        if status != BL_STATUS_READY:
            raise RuntimeError(f"Expected 'R' after header, got {status!r}")
        print("Bootloader ready ('R'). Sending packets...")

        # 3. Send firmware in chunks of up to 256 bytes
        seq = 0
        offset = 0
        while offset < image_size:
            chunk = bytes(firmware[offset : offset + CHUNK_MAX])
            pkt_header = struct.pack("<HH", seq, len(chunk))
            pkt_crc = zlib.crc32(pkt_header + chunk) & 0xFFFFFFFF
            packet = pkt_header + chunk + struct.pack("<I", pkt_crc)

            for attempt in range(1, MAX_RETRIES + 1):
                ser.write(packet)
                ser.flush()

                reply = read_status(ser, timeout=1.0)
                if reply == BL_STATUS_ACK:
                    break
                elif reply == BL_STATUS_ERROR:
                    raise RuntimeError(f"Bootloader reported fatal flash error ('E') on seq {seq}")
                else:
                    print(f"  Chunk {seq} failed (reply={reply!r}), retry {attempt}/{MAX_RETRIES}...")
                    time.sleep(0.12)  # Exceed PKT_IDLE_TIMEOUT_MS (100 ms) so MCU resets partial buffer
            else:
                raise RuntimeError(f"Failed to send chunk {seq} after {MAX_RETRIES} retries.")

            offset += len(chunk)
            seq = (seq + 1) & 0xFFFF

            if seq % 32 == 0 or offset == image_size:
                pct = (offset * 100) // image_size
                print(f"  Progress: {offset}/{image_size} bytes ({pct}%)")

        # 4. Read final whole-image flash verification result ('K' or 'E')
        print("Verifying full image CRC in flash...")
        final_status = read_status(ser, timeout=5.0)
        if final_status == BL_STATUS_DONE:
            print("SUCCESS ('K'): Firmware programmed and whole-image CRC-32 verified!")
        elif final_status == BL_STATUS_ERROR:
            raise RuntimeError("VERIFICATION FAILED ('E'): Flash CRC-32 mismatch or metadata write failed!")
        else:
            raise RuntimeError(f"Unexpected final status from bootloader: {final_status!r}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Send firmware to STM32 USB CDC bootloader.")
    parser.add_argument("port", help="Serial port (e.g. COM5 or /dev/ttyACM0)")
    parser.add_argument("bin_file", help="Path to compiled firmware .bin file")
    parser.add_argument("-b", "--baudrate", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument(
        "--corrupt-test",
        action="store_true",
        help="Flip 1 bit after computing whole-image CRC to verify bootloader rejects bad flash",
    )
    args = parser.parse_args()

    try:
        send_firmware(args.port, args.baudrate, args.bin_file, args.corrupt_test)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        sys.exit(1)

import serial
import time
import struct
import sys
from pathlib import Path

PORT = "/dev/cu.usbmodem205D396F45431"
BAUD_RATE = 115200
CHUNK_SIZE = 64

# Select firmware version
if len(sys.argv) != 2 or sys.argv[1] not in ["1", "2"]:
    print("Usage: python3 send_firmware.py <1 or 2>")
    sys.exit(1)

version = sys.argv[1]

FIRMWARE_PATH = (
    Path(__file__).resolve().parent.parent
    / "Firmware"
    / f"firmware_v{version}.bin"
)

print(f"Installing firmware version {version}.0")

# Read the firmware binary
firmware = FIRMWARE_PATH.read_bytes()
firmware_size = len(firmware)

print(f"Firmware size: {firmware_size} bytes")

# Connect to STM32
ser = serial.Serial(PORT, BAUD_RATE, timeout=5, write_timeout=15)
time.sleep(2)

# Send the 4-byte firmware size
ser.write(struct.pack("<I", firmware_size))
ser.flush()

print("Waiting for flash erase...")
time.sleep(10)

# Send firmware in chunks
for i in range(0, firmware_size, CHUNK_SIZE):
    chunk = firmware[i:i + CHUNK_SIZE]

    ser.write(chunk)
    ser.flush()

    time.sleep(0.02)

    sent = min(i + CHUNK_SIZE, firmware_size)
    print(f"\rSent {sent}/{firmware_size} bytes", end="")

ser.flush()

print("\nWaiting for STM32 to finish programming...")
time.sleep(15)

ser.close()
print("Firmware transmission complete.")
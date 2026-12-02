import serial
import time
import struct

ser = serial.Serial(
    "/dev/cu.usbmodem205D396F45431",
    115200,
    timeout=1
)

time.sleep(2)

data = b"Hello STM32"

# Send the size of the data
ser.write(struct.pack("<I", len(data)))

time.sleep(0.5)

# Send the actual data
ser.write(data)

print("Sent", len(data), "bytes")

ser.close()
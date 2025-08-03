import serial
import time
ser = serial.Serial('/dev/ttyAMA0', 115200, timeout=1)
ser.write(b'ping\n')
time.sleep(0.5)
print("Received:", ser.read(ser.in_waiting).decode())
ser.close()

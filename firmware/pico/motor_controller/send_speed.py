#!/usr/bin/env python3
# send_speed.py

# Bench-test helper for the byte-protocol firmware.
# Sends speed packets (0x80, speed, checksum) at 10 Hz, prints the telemetry coming back,
# and sends stop packets at the end.

# Usage: python3 send_speed.py PORT SPEED_PERCENT [SECONDS]
#	PORT           serial device, for example /dev/ttyAMA2
#	SPEED_PERCENT  -100 to 100
#	SECONDS        run time, default 3

import sys
import time

import serial

PKT_SYNC = 0x80
BAUD = 115200
SEND_PERIOD = 0.1


def packet(speed):
	b = speed & 0xFF
	return bytes([PKT_SYNC, b, PKT_SYNC ^ b])


def main():
	if len(sys.argv) < 3:
		print("usage: send_speed.py PORT SPEED_PERCENT [SECONDS]")
		return 1
	port = sys.argv[1]
	speed = int(sys.argv[2])
	seconds = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
	if not -100 <= speed <= 100:
		print("speed must be between -100 and 100")
		return 1

	ser = serial.serial_for_url(port, BAUD, timeout=0)
	buf = b""
	end = time.time() + seconds
	next_send = 0.0
	try:
		while time.time() < end:
			now = time.time()
			if now >= next_send:
				ser.write(packet(speed))
				next_send = now + SEND_PERIOD
			buf += ser.read(256)
			while b"\n" in buf:
				line, buf = buf.split(b"\n", 1)
				print(line.decode(errors="replace").rstrip())
			time.sleep(0.005)
	except KeyboardInterrupt:
		pass
	finally:
		for _ in range(3):
			ser.write(packet(0))
			time.sleep(0.02)
		ser.close()
	return 0


if __name__ == "__main__":
	sys.exit(main())

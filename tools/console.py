"""Send console commands to the C firmware over USB and print the replies.

  python tools/console.py s        status snapshot
  python tools/console.py r r r    three raw IR readings
"""
import sys
import time

import serial
from serial.tools import list_ports


def find_port():
    for p in list_ports.comports():
        if p.vid == 0x2E8A:
            return p.device
    return None


def main(cmds):
    port = None
    for _ in range(20):                       # the car may still be rebooting
        port = find_port()
        if port:
            break
        time.sleep(0.5)
    if not port:
        print("car not found on USB")
        return 1
    with serial.Serial(port, 115200, timeout=0.3) as s:
        s.dtr = True
        time.sleep(0.5)
        s.reset_input_buffer()
        for c in cmds:
            s.write(c.encode())
            time.sleep(0.4)
            print(s.read(4096).decode(errors="replace"), end="")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:] or ["s"]))

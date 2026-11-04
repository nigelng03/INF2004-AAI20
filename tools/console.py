"""Send console commands to the C firmware over USB and print the replies.

  python tools/console.py s        status snapshot
  python tools/console.py r r r    three raw IR readings
  python tools/console.py b        the last barcode capture (thick bars found,
                                   decoded letter)
  python tools/console.py dump     save the last barcode capture's readings
                                   (one per wheel count) to dump_<time>.txt
  python tools/console.py watch    keep printing what the car says (barcode
                                   reads, state changes...) until Ctrl+C
  python tools/console.py t watch  barcode test drive: the car (IDLE) drives
                                   35 cm straight ahead and stops, then the
                                   result is shown. THE CAR MOVES.
  python tools/console.py capture  record the 3 IR sensors and the wheel
                                   counts for 8 s (every 4 ms) and save them
                                   to capture_<time>.txt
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


def capture(s):
    """Record 8 s of IR samples on the car and save them to a text file."""
    print("Recording for 8 seconds - push the car over the barcode NOW",
          flush=True)
    s.reset_input_buffer()
    s.write(b"c")
    lines = []
    text = ""
    deadline = time.time() + 30
    while time.time() < deadline:
        text += s.read(4096).decode(errors="replace")
        if "CAPTURE END" in text:
            break
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 5 and all(p.lstrip("-").isdigit() for p in parts):
            lines.append(line)
    if not lines:
        print("no samples received - is the new firmware on the car?")
        return
    name = time.strftime("capture_%H%M%S.txt")
    with open(name, "w") as f:
        f.write("ms edge center outer counts\n")
        f.write("\n".join(lines) + "\n")
    outer = [int(l.split()[3]) for l in lines]
    edge = [int(l.split()[1]) for l in lines]
    print(f"saved {len(lines)} samples to {name}")
    print(f"  edge  min {min(edge)} max {max(edge)}")
    print(f"  outer min {min(outer)} max {max(outer)}")


def dump(s):
    """Save the last barcode capture's readings to a text file."""
    s.reset_input_buffer()
    s.write(b"d")
    text = ""
    deadline = time.time() + 10
    while time.time() < deadline:
        text += s.read(4096).decode(errors="replace")
        if "DUMP END" in text:
            break
    values = []
    for line in text.splitlines():
        if line.startswith("DUMP"):
            continue
        values += [int(p) for p in line.split() if p.isdigit()]
    if not values:
        print("no barcode captured yet")
        return
    name = time.strftime("dump_%H%M%S.txt")
    with open(name, "w") as f:
        f.write(" ".join(str(v) for v in values) + "\n")
    print(f"saved {len(values)} readings to {name}")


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
            if c == "capture":
                capture(s)
                continue
            if c == "dump":
                dump(s)
                continue
            if c == "watch":
                print("watching the car's messages - press Ctrl+C to stop")
                try:
                    while True:
                        text = s.read(4096).decode(errors="replace")
                        if text:
                            print(text, end="", flush=True)
                except KeyboardInterrupt:
                    print()
                continue
            s.write(c.encode())
            time.sleep(0.4)
            print(s.read(4096).decode(errors="replace"), end="")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:] or ["s"]))

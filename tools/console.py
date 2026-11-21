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
  python tools/console.py imu      record the IMU tilt for 3 s (every 20 ms):
                                   pitch, roll and one-wheel lift, shown live
                                   and saved to imu_<time>.txt. Roll one wheel
                                   over the ramp while it records.
  python tools/console.py imu 8    the same for 8 s (up to 15)
  python tools/console.py scan     obstacle scan test: the car (IDLE) sweeps
                                   the ultrasonic -45..+45 deg and prints each
                                   reading and the profile (no driving)
  python tools/console.py servo 30 turn the ultrasonic to 30 deg LEFT (servo
                                   -30 = right, servo 0 = straight); slow,
                                   limited to +-45, car must be IDLE
  python tools/console.py turn 90  turn the car 90 deg LEFT on the spot (turn -90
                                   = right, turn 360 = a full circle) with the
                                   turn the barcode and obstacle code use; to
                                   check the track width. Car must be IDLE.
  python tools/console.py imulog   save the tilt the car recorded during its
                                   last test drive (GP20 + GP21, no USB
                                   needed during the drive) to imu_<time>.txt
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


def imu_read(s, seconds, live):
    """Collect IMU capture rows until IMU CAPTURE END.

    seconds: send 'x' (stop) after this long; None = never (a log dump).
    """
    rows, other, text = [], [], ""
    started = time.time()
    deadline = started + 40
    stopped = seconds is None
    shown = 0
    while time.time() < deadline:
        if not stopped and time.time() - started >= seconds:
            s.write(b"x")
            stopped = True
        text += s.read(4096).decode(errors="replace")
        lines = text.split("\n")
        text = lines.pop()                    # keep a half-received line
        done = False
        for line in lines:
            line = line.strip()
            parts = line.split()
            if len(parts) == 6 and all(p.lstrip("-").isdigit() for p in parts):
                rows.append([int(p) for p in parts])
                if live and len(rows) - shown >= 10:   # every 0.2 s
                    shown = len(rows)
                    ms, pitch, roll, lift, _, steady = rows[-1]
                    print(f"  {ms / 1000:4.1f} s  roll {roll / 10:5.1f} deg"
                          f"  lift {lift / 10:5.1f} mm"
                          f"{'' if steady else '  (shaking)'}", flush=True)
            elif "IMU CAPTURE END" in line:
                done = True
            elif line and not line.startswith("IMU "):
                other.append(line)
                print("  car: " + line, flush=True)
        if done:
            break
    return rows, other


def imu_save(rows, other):
    if not rows:
        print("no samples received - is the new firmware on the car?")
        return
    name = time.strftime("imu_%H%M%S.txt")
    with open(name, "w") as f:
        f.write("ms pitch_x10 roll_x10 lift_x10mm counts steady\n")
        for r in rows:
            f.write(" ".join(str(v) for v in r) + "\n")
        for line in other:
            f.write("# " + line + "\n")
    lifts = [r[3] for r in rows]
    print(f"saved {len(rows)} samples to {name}")
    print(f"  highest lift {max(lifts) / 10:.1f} mm, "
          f"lowest {min(lifts) / 10:.1f} mm, "
          f"wheels moved {rows[-1][4]} counts")


def imu_capture(s, seconds):
    """Record the IMU tilt live for some seconds and save it to a file."""
    print(f"Recording for {seconds} s - roll ONE wheel over the ramp NOW",
          flush=True)
    s.reset_input_buffer()
    s.write(b"i")
    imu_save(*imu_read(s, seconds, True))


def imu_log(s):
    """Save the tilt the car recorded during its last test drive."""
    s.reset_input_buffer()
    s.write(b"j")
    rows, other = imu_read(s, None, False)
    if not rows:
        print("no test drive recorded since the car was switched on")
        return
    imu_save(rows, other)


def scan(s):
    """Obstacle scan test: the car sweeps the ultrasonic, no driving."""
    print("Scanning -45..+45 deg (about 10 s) - keep the obstacle still",
          flush=True)
    s.reset_input_buffer()
    s.write(b"o")
    text = ""
    deadline = time.time() + 40
    while time.time() < deadline:
        chunk = s.read(4096).decode(errors="replace")
        if chunk:
            print(chunk, end="", flush=True)
        text += chunk
        if "SCAN END" in text:
            break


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
        skip = False
        for i, c in enumerate(cmds):
            if skip:                          # the seconds after "imu"
                skip = False
                continue
            if c == "capture":
                capture(s)
                continue
            if c == "dump":
                dump(s)
                continue
            if c == "imu":
                seconds = 3
                if i + 1 < len(cmds) and cmds[i + 1].isdigit():
                    seconds = int(cmds[i + 1])
                    skip = True
                imu_capture(s, seconds)
                continue
            if c == "servo":
                angle = cmds[i + 1] if i + 1 < len(cmds) else "0"
                skip = i + 1 < len(cmds)
                s.reset_input_buffer()
                s.write(f"v{int(angle)}\n".encode())
                text = ""
                deadline = time.time() + 10
                while time.time() < deadline and "SERVO END" not in text:
                    text += s.read(4096).decode(errors="replace")
                print(text.replace("SERVO END", "").strip())
                continue
            if c == "turn":
                angle = cmds[i + 1] if i + 1 < len(cmds) else "90"
                skip = i + 1 < len(cmds)
                s.reset_input_buffer()
                s.write(f"u{int(angle)}\n".encode())
                text = ""
                deadline = time.time() + 20
                while time.time() < deadline and "TURN END" not in text:
                    text += s.read(4096).decode(errors="replace")
                print(text.replace("TURN END", "").strip())
                continue
            if c == "scan":
                scan(s)
                continue
            if c == "imulog":
                imu_log(s)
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

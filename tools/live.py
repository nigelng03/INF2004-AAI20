"""Live wireless view of the car over WiFi/MQTT: no USB cable needed.

  python tools/live.py              broker on this laptop (127.0.0.1)
  python tools/live.py <broker-ip>  broker elsewhere

Needs: the broker running (tools/start_broker.cmd), the car built with
subsystems/buddy1_wifi_telemetry/wifi_secrets.h, and paho-mqtt.

Shows the car's state, raw IR sensors, line, speeds, tilt and obstacle
distance (20 times a second), the latest events, and every barcode capture.
Everything is also saved under logs/<date_time>/:
  live.csv                  every live frame (IR raw, line, speeds, tilt...)
  events.txt                every event and state change
  barcode_<n>_<letter>.txt  each barcode capture, one reading per encoder
                            count (same format as "console.py dump")
  barcode_<n>_raw.csv       the same capture, every 2 ms sample with both
                            wheel counts (to check the turn correction)

Keys (Windows): g = START   space / x = STOP   q = quit
"""
import collections
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import decode_frames as df  # noqa: E402

try:
    import msvcrt                       # Windows: read keys without Enter
except ImportError:
    msvcrt = None

BAR_WIDTH = 30
LOG_LINES = 10
STALE_S = 1.0


class Car:
    """Everything received so far (written by the MQTT thread)."""

    def __init__(self, log_dir):
        self.lock = threading.Lock()
        self.online = None
        self.live = None
        self.live_time = 0.0
        self.telemetry = None
        self.heartbeat = None
        self.events = collections.deque(maxlen=LOG_LINES)
        self.captures = {}              # capture number -> {part: samples}
        self.raw_parts = {}             # capture number -> {part: samples}
        self.last_capture = None
        self.frames = 0
        self.log_dir = log_dir
        os.makedirs(log_dir, exist_ok=True)
        self.csv = open(os.path.join(log_dir, "live.csv"), "w", buffering=1)
        self.csv.write("pc_time,seq,state,ir_edge,ir_center,ir_outer,line_error,"
                       "line_lost,crossing,barcode_busy,speed_left,speed_right,"
                       "distance_mm,roll_deg,lift_mm,steady,obstacle_cm\n")
        self.event_file = open(os.path.join(log_dir, "events.txt"), "w", buffering=1)
        self.last_state = None
        self.reads = collections.deque(maxlen=6)     # recent barcode results

    def note(self, text):
        stamp = time.strftime("%H:%M:%S")
        self.events.appendleft(f"{stamp}  {text}")
        self.event_file.write(f"{stamp}  {text}\n")

    def on_live(self, f):
        self.live, self.live_time = f, time.time()
        self.frames += 1
        self.csv.write(",".join(str(v) for v in (
            f"{self.live_time:.3f}", f["seq"], f["state"], f["ir_edge"], f["ir_center"],
            f["ir_outer"], f["line_error"], int(f["line_lost"]), int(f["crossing"]),
            int(f["barcode_busy"]), f["speed_left_mm_s"], f["speed_right_mm_s"],
            f["distance_mm"], f["roll_deg"], f["lift_mm"], int(f["steady"]),
            "" if f["obstacle_cm"] is None else f["obstacle_cm"])) + "\n")
        if f["state"] != self.last_state:
            self.note(f"state {self.last_state or '-'} -> {f['state']}")
            self.last_state = f["state"]

    def on_event(self, e):
        details = {k: v for k, v in e.items() if k not in ("type", "payload")}
        if e["type"] == "BARCODE":
            text = (f"BARCODE read '{e['text']}' -> {e['command']}" if e.get("valid")
                    else "BARCODE seen but NOT decoded")
            self.reads.appendleft(f"{e['text']} ({time.strftime('%H:%M:%S')})"
                                  if e.get("valid") else f"? ({time.strftime('%H:%M:%S')})")
        elif e["type"] == "HUMP":
            text = (f"HUMP {e['peak_mm']} mm high, {e['length_mm']} mm long"
                    + (" (one wheel)" if e["one_wheel"] else ""))
        elif e["type"] == "OBSTACLE":
            text = (f"OBSTACLE {e['closest_cm']} cm, {e['width_cm']} cm wide,"
                    f" go {e['bypass_side']}")
        else:
            text = e["type"] + (" " + str(details) if details else "")
        self.note(text)

    def on_barcode_part(self, p):
        parts = self.captures.setdefault(p["capture"], {})
        parts[p["part"]] = p
        if len(parts) == p["parts"]:
            samples = []
            for index in range(p["parts"]):
                samples += parts[index]["samples"]
            samples = samples[:p["count"]]
            del self.captures[p["capture"]]
            letter = p["letter"] if p["letter"] not in (None, " ") else "none"
            path = os.path.join(self.log_dir,
                                f"barcode_{time.strftime('%H%M%S')}_{p['capture']:02d}_{letter}.txt")
            with open(path, "w") as out:
                out.write(" ".join(str(v) for v in samples) + "\n")
            dark = max(samples) if samples else 0
            light = min(samples) if samples else 0
            self.last_capture = (f"#{p['capture']}: {len(samples)} readings"
                                 f" ({len(samples) * 0.31:.0f} mm), white {light} black {dark},"
                                 f" {p['strong_peaks']} dark peaks, letter {letter}")
            self.note("capture saved: " + os.path.basename(path))

    def on_raw_part(self, p):
        if p["part"] == 0:
            self.raw_parts[p["capture"]] = {}
        parts = self.raw_parts.setdefault(p["capture"], {})
        parts[p["part"]] = p["samples"]
        if len(parts) == p["parts"]:
            del self.raw_parts[p["capture"]]
            samples = []
            for index in range(p["parts"]):
                samples += parts[index]
            samples = samples[:p["total"]]
            path = os.path.join(self.log_dir,
                                f"barcode_{time.strftime('%H%M%S')}_{p['capture']:02d}_raw.csv")
            left = right = 0
            with open(path, "w") as out:
                out.write("value,left,right\n")
                for value, d_left, d_right in samples:
                    left += d_left
                    right += d_right
                    out.write(f"{value},{left},{right}\n")
            self.note(f"raw capture saved: {os.path.basename(path)} ({len(samples)} samples)")


def bar(value, high, width=BAR_WIDTH):
    filled = max(0, min(width, round(width * value / high)))
    return "#" * filled + "." * (width - filled)


def centre_bar(value, high, width=BAR_WIDTH):
    half = width // 2
    pos = max(0, min(width - 1, half + round(half * value / high)))
    cells = ["."] * width
    cells[half] = "|"
    cells[pos] = "O"
    return "".join(cells)


def draw(car, broker):
    lines = []
    now = time.time()
    with car.lock:
        f, t, hb = car.live, car.telemetry, car.heartbeat
        age = now - car.live_time if f else None
        online = {None: "waiting", True: "ONLINE", False: "OFFLINE"}[car.online]
        link = f"car {online}"
        if hb:
            link += f"   uptime {hb['uptime_s']} s   WiFi {hb['rssi_dbm']} dBm"
        if age is not None:
            link += f"   live {'OK' if age < STALE_S else f'STALE {age:.0f} s'}"
        lines.append(f"ROBOCAR LIVE   broker {broker}   {link}")
        lines.append(f"logging to {car.log_dir}   ({car.frames} frames)")
        lines.append("")
        lines.append("BARCODES READ: " + ("   ".join(car.reads) if car.reads
                                          else "none yet")
                     + "   (? = seen, letter not read)")
        lines.append("")
        if t:
            faults = ", ".join(x for x in t["faults"] if x not in ("WIFI_LOST", "MQTT_LOST"))
            lines.append(f"STATE {t['state']:<12} stop reason {t['stop_reason']:<14}"
                         f" next turn {t['pending_nav']}")
            lines.append(f"last barcode {t['last_barcode'] or '-'}   highest hump"
                         f" {t['highest_hump_mm']} mm   distance {t['distance_cm']} cm"
                         f"   faults {faults or 'none'}")
        else:
            lines.append("STATE (no telemetry yet)")
            lines.append("")
        lines.append("")
        if f:
            lines.append(f"IR right  {f['ir_edge']:5d} {bar(f['ir_edge'], 4095)}   (high = black)")
            lines.append(f"IR middle {f['ir_center']:5d} {bar(f['ir_center'], 4095)}")
            lines.append(f"IR barcode{f['ir_outer']:5d} {bar(f['ir_outer'], 4095)}"
                         + ("   CAPTURING" if f["barcode_busy"] else ""))
            lines.append(f"line error {f['line_error']:+3d}  {centre_bar(-f['line_error'], 15)}"
                         + ("  LOST" if f["line_lost"] else "")
                         + ("  CROSSING" if f["crossing"] else ""))
            lines.append(f"speed L {f['speed_left_mm_s']:5d}  R {f['speed_right_mm_s']:5d} mm/s")
            lines.append(f"roll {f['roll_deg']:+5.1f} deg   one-wheel lift {f['lift_mm']:4.1f} mm"
                         + ("" if f["steady"] else "   (shaking)"))
            lines.append("obstacle " + ("none" if f["obstacle_cm"] is None
                                         else f"{f['obstacle_cm']} cm"))
        else:
            lines += ["(no live data yet: is the car on WiFi and the broker running?)"] + [""] * 6
        lines.append("")
        lines.append("last barcode capture: " + (car.last_capture or "none yet"))
        lines.append("")
        lines.append("EVENTS (newest first)")
        events = list(car.events)
    lines += events + [""] * (LOG_LINES - len(events))
    lines.append("")
    lines.append("keys: g = START   space/x = STOP   q = quit" if msvcrt
                 else "Ctrl+C to quit")
    sys.stdout.write("\x1b[H" + "\n".join(line[:110].ljust(110) for line in lines) + "\x1b[J")
    sys.stdout.flush()


def main():
    import paho.mqtt.client as mqtt

    broker = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
    root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs")
    car = Car(os.path.join(root, time.strftime("%Y%m%d_%H%M%S")))
    command_topic = ["robocar/robocar-01/c"]

    def on_message(_c, _u, msg):
        kind = msg.topic.rsplit("/", 1)[-1]
        command_topic[0] = msg.topic.rsplit("/", 1)[0] + "/c"
        try:
            with car.lock:
                if kind == "f":
                    car.on_live(df.live_frame(msg.payload))
                elif kind == "t":
                    car.telemetry = df.telemetry(msg.payload)
                elif kind == "hb":
                    car.heartbeat = df.heartbeat(msg.payload)
                elif kind == "e":
                    car.on_event(df.event(msg.payload))
                elif kind == "bc":
                    car.on_barcode_part(df.barcode_part(msg.payload))
                elif kind == "br":
                    car.on_raw_part(df.barcode_raw_part(msg.payload))
                elif kind == "s":
                    car.online = msg.payload == b"\x01"
                    car.note("car " + ("online" if car.online else "OFFLINE"))
        except (ValueError, IndexError, KeyError) as error:
            with car.lock:
                car.note(f"bad {kind} message: {error}")

    try:                                      # paho-mqtt 2.x
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:                    # paho-mqtt 1.x
        client = mqtt.Client()
    client.on_message = on_message
    try:
        client.connect(broker)
    except OSError as error:
        print(f"cannot reach the broker at {broker}: {error}")
        print("start it first: double-click tools/start_broker.cmd")
        return 1
    client.subscribe("robocar/#")
    client.loop_start()

    os.system("")                             # Windows: enable ANSI colours/cursor
    sys.stdout.write("\x1b[2J\x1b[?25l")
    try:
        while True:
            draw(car, broker)
            if msvcrt and msvcrt.kbhit():
                key = msvcrt.getwch().lower()
                if key == "q":
                    break
                if key == "g":
                    client.publish(command_topic[0], df.command(["START"]), qos=1)
                    with car.lock:
                        car.note("sent START")
                elif key in (" ", "x"):
                    client.publish(command_topic[0], df.command(["STOP"]), qos=1)
                    with car.lock:
                        car.note("sent STOP")
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\x1b[?25h\n")
        client.loop_stop()
        print(f"saved to {car.log_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

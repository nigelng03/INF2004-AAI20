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
import math
import re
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


BAR_WIDTH = 24
LOG_LINES = 8
STALE_S = 1.0
WIDTH = 100
REFRESH_S = 0.2
READ_PAIR_S = 15.0                  # a message and a recording of one read
ACTIONS = {"L": "LEFT", "R": "RIGHT", "S": "STRAIGHT", "U": "UTURN"}
LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZ"


def parse_letters(text):
    """Key k: 'M L, Q L, X R' (letter then L/R/S/U, any spacing) ->
    (26-char table for the car, None) or (None, why not)."""
    chars = [c for c in text.upper() if c.isalpha()]
    if not chars:
        return None, "type pairs: letter then L/R/S/U, e.g.  M L, Q L, X R"
    if len(chars) % 2:
        return None, f"'{chars[-1]}' needs an instruction (L/R/S/U)"
    table = ["-"] * len(LETTERS)
    for letter, action in zip(chars[0::2], chars[1::2]):
        if action not in ACTIONS:
            return None, f"{letter} {action}: the instruction must be L, R, S or U"
        i = LETTERS.index(letter)
        if table[i] not in ("-", action):
            return None, f"{letter} is given two instructions"
        table[i] = action
    return "".join(table), None


def describe(table):
    """26-char table -> 'LEFT M Q   RIGHT X   UTURN B' (actions with letters)."""
    groups = []
    for code, name in ACTIONS.items():
        letters = [l for l, a in zip(LETTERS, table) if a == code]
        if letters:
            groups.append(f"{name} {' '.join(letters)}")
    return "   ".join(groups) or "no letters act"


# ANSI colours (Windows Terminal / VS Code terminal).
BOLD, DIM, RESET = "\x1b[1m", "\x1b[2m", "\x1b[0m"
GREEN, YELLOW, RED, CYAN, MAGENTA = ("\x1b[32m", "\x1b[33m", "\x1b[31m", "\x1b[36m",
                                     "\x1b[35m")
STATE_COLOURS = {"FOLLOW": GREEN, "IDLE": YELLOW, "LOST": CYAN, "AVOID": MAGENTA,
                 "STOPPED": RED, "CALIBRATING": CYAN}
ANSI = re.compile(r"\x1b\[[0-9;]*m")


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
                       "distance_mm,roll_deg,lift_mm,steady,obstacle_cm,mag_x,mag_y\n")
        self.event_file = open(os.path.join(log_dir, "events.txt"), "w", buffering=1)
        self.last_state = None
        self.reads = collections.deque(maxlen=6)     # recent barcode results
        self.last_read = None                        # (text, time)
        self.read_letter = None                      # last letter shown,
        self.read_at = 0.0                           # and when (pc time)
        self.last_hump = None                        # (text, time)
        self.last_obstacle = None                    # (text, time)
        self.letters = None                          # letters the car uses
        self.letters_sent = None                     # letters sent this session
        self.entry = None                            # key k: letters typed so far
        self.entry_error = ""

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
            "" if f["obstacle_cm"] is None else f["obstacle_cm"],
            f["mag_x"], f["mag_y"])) + "\n")
        if f["state"] != self.last_state:
            self.note(f"state {self.last_state or '-'} -> {f['state']}")
            self.last_state = f["state"]

    def on_event(self, e):
        details = {k: v for k, v in e.items() if k not in ("type", "payload")}
        if e["type"] == "BARCODE":
            text = (f"BARCODE read '{e['text']}' -> {e['command']}" if e.get("valid")
                    else "BARCODE seen but NOT decoded")
            letter = e["text"] if e.get("valid") else "?"
            # Already shown from the recording (its message came first)?
            if not (letter == self.read_letter and time.time() - self.read_at < READ_PAIR_S):
                self.reads.appendleft(letter)
            self.read_letter, self.read_at = letter, time.time()
            self.last_read = ((f"{e['text']}  ->  {e['command']}" if e.get("valid")
                               else "seen, letter NOT read"), time.strftime("%H:%M:%S"))
        elif e["type"] == "HUMP":
            text = (f"HUMP {e['peak_mm']} mm high, {e['length_mm']} mm long"
                    + (" (one wheel)" if e["one_wheel"] else ""))
            self.last_hump = (f"{e['peak_mm']} mm high, {e['length_mm']} mm long"
                              + (" (one wheel)" if e["one_wheel"] else ""),
                              time.strftime("%H:%M:%S"))
        elif e["type"] == "OBSTACLE":
            text = (f"OBSTACLE {e['closest_cm']} cm, {e['width_cm']} cm wide,"
                    f" go {e['bypass_side']}")
            self.last_obstacle = (f"{e['closest_cm']} cm away, {e['width_cm']} cm wide,"
                                  f" go {e['bypass_side']}", time.strftime("%H:%M:%S"))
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
            # The recording carries the car's result too: show it if the
            # car's BARCODE message did not arrive (it can be lost on a weak
            # link, 17 Nov).
            if letter != "none" and not (letter == self.read_letter
                                         and time.time() - self.read_at < READ_PAIR_S):
                self.reads.appendleft(letter)
                self.read_letter, self.read_at = letter, time.time()
                self.last_read = (f"{letter}  (from the recording)", time.strftime("%H:%M:%S"))
                self.note(f"BARCODE read '{letter}' (from the recording)")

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


def visible(text):
    return len(ANSI.sub("", text))


def fit(text, width=WIDTH):
    """Pad (or cut) a line to the screen width, ignoring colour codes."""
    if visible(text) > width:
        text = ANSI.sub("", text)[:width]
    return text + " " * (width - visible(text)) + RESET


def section(title):
    return (f"{DIM}-- {RESET}{BOLD}{title}{RESET} "
            f"{DIM}{'-' * (WIDTH - len(title) - 4)}{RESET}")


def stamp(item):
    if not item:
        return f"{DIM}none yet{RESET}"
    return f"{BOLD}{item[0]}{RESET}  {DIM}({item[1]}){RESET}"


def draw(car, broker):
    lines = []
    now = time.time()
    with car.lock:
        f, t, hb = car.live, car.telemetry, car.heartbeat
        age = now - car.live_time if f else None

        # Header: connection.
        online = {None: f"{YELLOW}waiting{RESET}", True: f"{GREEN}ONLINE{RESET}",
                  False: f"{RED}OFFLINE{RESET}"}[car.online]
        if age is None:
            live = ""
        elif age < STALE_S:
            live = f"{GREEN}live OK{RESET}"
        else:
            live = f"{RED}live STALE {age:.0f} s{RESET}"
        wifi = f"WiFi {hb['rssi_dbm']} dBm   up {hb['uptime_s']} s" if hb else ""
        lines.append(f"{BOLD}ROBOCAR LIVE{RESET}   car {online}   {live}   {wifi}"
                     f"   {DIM}{time.strftime('%H:%M:%S')}{RESET}")

        # State.
        if t:
            colour = STATE_COLOURS.get(t["state"], "")
            faults = ", ".join(x for x in t["faults"] if x not in ("WIFI_LOST", "MQTT_LOST"))
            stop = t["stop_reason"] if t["state"] == "STOPPED" else "-"
            lines.append(f"STATE  {colour}{BOLD}{t['state']:<9}{RESET}   stop reason {stop:<13}"
                         f" next turn {t['pending_nav']:<8} faults {faults or 'none'}")
        else:
            lines.append(f"STATE  {DIM}(no telemetry yet){RESET}")

        # Line following and motion.
        lines.append(section("LINE / MOTION"))
        if f:
            flags = ((f"  {CYAN}LOST{RESET}" if f["line_lost"] else "")
                     + (f"  {YELLOW}CROSSING{RESET}" if f["crossing"] else ""))
            lines.append(f"  right  {f['ir_edge']:4d} {bar(f['ir_edge'], 4095)}   "
                         f"middle {f['ir_center']:4d} {bar(f['ir_center'], 4095)}")
            lines.append(f"  error {f['line_error']:+3d} "
                         f"{centre_bar(-f['line_error'], 15)}{flags}")
            compass = math.degrees(math.atan2(f["mag_x"], -f["mag_y"])) % 360
            lines.append(f"  speed  L {f['speed_left_mm_s']:4d}  R {f['speed_right_mm_s']:4d} mm/s"
                         f"     distance {t['distance_cm'] if t else '-'} cm"
                         f"     compass {compass:3.0f} deg (raw)")
        else:
            lines += [f"  {DIM}(no live data: car on WiFi? broker running?){RESET}", "", ""]

        # Barcode.
        lines.append(section("BARCODE"))
        if f:
            reading = f"   {YELLOW}{BOLD}READING BARCODE{RESET}" if f["barcode_busy"] else ""
            lines.append(f"  sensor {f['ir_outer']:4d} {bar(f['ir_outer'], 4095)}{reading}")
        else:
            lines.append("")
        if car.letters and len(car.letters) == len(LETTERS):
            waiting = (f"   {YELLOW}(sent, waiting for the car){RESET}"
                       if car.letters_sent and car.letters_sent != car.letters else "")
            lines.append(f"  letters:   {BOLD}{describe(car.letters)}{RESET}"
                         f"   {DIM}(k to change){RESET}{waiting}")
        else:
            lines.append(f"  letters:   {DIM}(car has not reported them yet){RESET}")
        lines.append(f"  last read: {stamp(car.last_read)}")
        lines.append(f"  recent:    {'  '.join(car.reads) if car.reads else '-'}"
                     f"   {DIM}(newest first, ? = not read){RESET}")

        # Hump / ramp.
        lines.append(section("HUMP / RAMP HEIGHT"))
        if f:
            shaking = f"  {DIM}(shaking){RESET}" if not f["steady"] else ""
            lines.append(f"  now:     lift {BOLD}{f['lift_mm']:4.1f} mm{RESET}"
                         f"   roll {f['roll_deg']:+5.1f} deg{shaking}")
        else:
            lines.append("")
        lines.append(f"  last:    {stamp(car.last_hump)}")
        lines.append(f"  highest this run: {BOLD}{t['highest_hump_mm'] if t else '-'} mm{RESET}")

        # Obstacle.
        lines.append(section("OBSTACLE"))
        if not f:
            ahead = "-"
        elif f["obstacle_cm"] is None:
            ahead = "nothing"
        else:
            ahead = f"{f['obstacle_cm']} cm"
        lines.append(f"  ahead:     {BOLD}{ahead}{RESET}")
        lines.append(f"  last scan: {stamp(car.last_obstacle)}")

        # Events.
        lines.append(section("EVENTS (newest first)"))
        events = ["  " + e for e in car.events]
        log_dir, frames = "logs/" + os.path.basename(car.log_dir), car.frames
    lines += events + [""] * (LOG_LINES - len(events))
    if msvcrt and car.entry is not None:
        table, why = parse_letters(car.entry)
        lines.append(f"{YELLOW}{BOLD}SET LETTERS{RESET} letter + L/R/S/U, e.g. M L, Q L, X R"
                     f"   (Enter = send, Esc = cancel, unlisted letters do nothing)")
        lines.append(f"  > {BOLD}{car.entry}{RESET}_")
        lines.append(f"  = {GREEN}{describe(table)}{RESET}" if table else
                     f"  {RED if car.entry_error else DIM}{car.entry_error or why}{RESET}")
    elif msvcrt:
        lines.append(f"{DIM}keys: g START  space STOP  l/r/u turn test (idle)  "
                     f"k set letters  q quit   "
                     f"saving to {log_dir} ({frames} frames){RESET}")
    else:
        lines.append(f"{DIM}Ctrl+C to quit   saving to {log_dir}{RESET}")
    sys.stdout.write("\x1b[H" + "\n".join(fit(line) for line in lines) + "\x1b[J")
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
                elif kind == "m":
                    car.letters = msg.payload.decode("ascii", "replace")
                    if len(car.letters) == len(LETTERS):
                        car.note("car letters: " + describe(car.letters))
                elif kind == "map":
                    pass                      # our own request (retained)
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

    def send_letters(letters):
        # Retained: the broker gives them to the car again after it restarts.
        topic = command_topic[0].rsplit("/", 1)[0] + "/map"
        client.publish(topic, letters.encode("ascii"), qos=1, retain=True)

    def on_connect(*_args):
        # (Re)subscribe on every connection: after a broker restart paho
        # reconnects by itself but forgets the subscription (17 Nov).
        client.subscribe("robocar/#")
        if car.letters_sent:                  # a new broker has lost them
            send_letters(car.letters_sent)

    client.on_connect = on_connect
    try:
        client.connect(broker)
    except OSError as error:
        print(f"cannot reach the broker at {broker}: {error}")
        print("start it first: double-click tools/start_broker.cmd")
        return 1
    client.loop_start()

    os.system("")                             # Windows: enable ANSI colours/cursor
    sys.stdout.write("\x1b[2J\x1b[?25l")
    try:
        while True:
            draw(car, broker)
            if msvcrt and msvcrt.kbhit():
                key = msvcrt.getwch()
                if car.entry is not None:
                    with car.lock:
                        if key == "\x1b":                   # Esc
                            car.entry = None
                        elif key == "\x08":                 # Backspace
                            car.entry, car.entry_error = car.entry[:-1], ""
                        elif key == "\r":                   # Enter
                            table, why = parse_letters(car.entry)
                            car.entry_error = why or ""
                            if table:
                                car.letters_sent = table
                                send_letters(table)
                                car.note("sent letters: " + describe(table))
                                car.entry = None
                        elif (key.isalpha() or key in " ,") and len(car.entry) < 120:
                            car.entry, car.entry_error = car.entry + key.upper(), ""
                    time.sleep(REFRESH_S)
                    continue
                key = key.lower()
                if key == "q":
                    break
                if key == "g":
                    client.publish(command_topic[0], df.command(["START"]), qos=1)
                    with car.lock:
                        car.note("sent START")
                elif key in ("l", "r", "u"):
                    nav = {"l": "LEFT", "r": "RIGHT", "u": "UTURN"}[key]
                    client.publish(command_topic[0], df.command(["NAV", nav]), qos=1)
                    with car.lock:
                        car.note(f"sent TURN TEST {nav} (car must be IDLE)")
                elif key == "k":
                    with car.lock:
                        car.entry, car.entry_error = "", ""
                elif key in (" ", "x"):
                    client.publish(command_topic[0], df.command(["STOP"]), qos=1)
                    with car.lock:
                        car.note("sent STOP")
            time.sleep(REFRESH_S)
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\x1b[?25h\n")
        client.loop_stop()
        print(f"saved to {car.log_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

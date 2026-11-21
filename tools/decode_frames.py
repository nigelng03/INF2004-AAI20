"""Decode the car's binary MQTT frames on the PC (format: subsystems/buddy1_wifi_telemetry/frame.h).

  python tools/decode_frames.py t  <hex>     telemetry frame (14 bytes)
  python tools/decode_frames.py hb <hex>     heartbeat (4 bytes)
  python tools/decode_frames.py e  <hex>     event (4 bytes)
  python tools/decode_frames.py f  <hex>     live frame (16 bytes)
  python tools/decode_frames.py bc <hex>     barcode capture part
  python tools/decode_frames.py c  START|STOP|SPEED <mm/s>|NAV LEFT ...   -> command byte

Live view (needs paho-mqtt):  python tools/decode_frames.py live <broker-ip>
"""
import sys

STATES = ["IDLE", "CALIBRATING", "FOLLOW", "LOST", "AVOID", "STOPPED"]
STOPS = ["NONE", "USER", "LINE_LOST", "PICKED_UP", "STALL", "COLLISION", "BARCODE", "BYPASS_FAILED"]
NAVS = ["NONE", "LEFT", "RIGHT", "STRAIGHT", "UTURN", "STOP"]
FAULTS = ["MOTOR_STALL", "ENCODER", "IMU", "NO_ECHO", "WIFI_LOST", "MQTT_LOST", "LINE_LOST", "OFF_TRACK"]
EVENTS = ["NONE", "BARCODE", "HUMP", "COLLISION", "REMOTE_CMD", "JUNCTION",
          "TEST_DRIVE", "OBSTACLE", "SCAN_TEST", "SERVO_TEST"]
CODE39 = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. *$/+%"
COMMANDS = {"START": 1, "STOP": 2, "SPEED": 3, "NAV": 4}


class Bits:
    def __init__(self, data):
        self.data, self.pos = data, 0

    def get(self, n, signed=False):
        v = 0
        for _ in range(n):
            byte, bit = divmod(self.pos, 8)
            v = (v << 1) | ((self.data[byte] >> (7 - bit)) & 1)
            self.pos += 1
        if signed and v & (1 << (n - 1)):
            v -= 1 << n
        return v


def name(table, i):
    return table[i] if i < len(table) else str(i)


def telemetry(data):
    b = Bits(data)
    if b.get(3) != 1:
        raise ValueError("unknown frame version")
    t = {"seq": b.get(8), "state": name(STATES, b.get(3)), "stop_reason": name(STOPS, b.get(3)),
         "pending_nav": name(NAVS, b.get(3))}
    f = b.get(8)
    t["faults"] = [FAULTS[i] for i in range(8) if f & (1 << i)]
    t["speed_left_mm_s"], t["speed_right_mm_s"] = b.get(11, True), b.get(11, True)
    t["distance_cm"] = b.get(16)
    t["line_error"] = b.get(5, True)
    t["line_lost"], t["crossing"], t["off_track"] = bool(b.get(1)), bool(b.get(1)), bool(b.get(1))
    o = b.get(9)
    t["obstacle_cm"] = None if o == 511 else o
    t["pitch_deg"] = b.get(8, True) / 2
    s = b.get(6)
    t["last_barcode"] = CODE39[s] if s < len(CODE39) else None
    t["highest_hump_mm"] = b.get(8)
    return t


def heartbeat(data):
    b = Bits(data)
    b.get(3)
    return {"uptime_s": b.get(21), "rssi_dbm": b.get(8, True)}


def event(data):
    b = Bits(data)
    kind = b.get(4)
    payload = b.get(28)
    e = {"type": name(EVENTS, kind), "payload": hex(payload)}
    if kind == 1:                                   # barcode_result_t (LSB-first bit-field)
        c0, length, valid = payload & 0x3F, (payload >> 18) & 3, (payload >> 23) & 1
        e.update(valid=bool(valid), text=CODE39[c0] if valid and length else None,
                 command=name(NAVS, (payload >> 20) & 7))
    elif kind == 2:                                 # hump_result_t
        e.update(peak_mm=payload & 0xFF, length_mm=((payload >> 8) & 0xFF) * 4,
                 max_tilt_deg=(payload >> 16) & 0x3F,
                 one_wheel=bool((payload >> 23) & 1))
    elif kind == 7:                                 # obstacle_profile_t
        left_blocked, right_blocked = (payload >> 26) & 1, (payload >> 27) & 1
        e.update(valid=bool((payload >> 25) & 1), closest_cm=payload & 0x7F,
                 width_cm=(payload >> 7) & 0x7F,
                 left_edge_deg=((payload >> 14) & 0x1F) * 5 - 45,
                 right_edge_deg=((payload >> 19) & 0x1F) * 5 - 45,
                 left_blocked=bool(left_blocked), right_blocked=bool(right_blocked),
                 bypass_side="NONE (no room)" if left_blocked and right_blocked
                 else ("LEFT" if (payload >> 24) & 1 else "RIGHT"))
    return e


def live_frame(data):
    """LIVE frame, topic .../f (frame.h)."""
    b = Bits(data)
    if b.get(3) != 1:
        raise ValueError("unknown frame version")
    f = {"seq": b.get(8), "state": name(STATES, b.get(3)),
         "ir_edge": b.get(12), "ir_center": b.get(12), "ir_outer": b.get(12),
         "line_error": b.get(5, True)}
    f["line_lost"], f["crossing"], f["barcode_busy"] = (bool(b.get(1)), bool(b.get(1)),
                                                        bool(b.get(1)))
    f["speed_left_mm_s"], f["speed_right_mm_s"] = b.get(11, True), b.get(11, True)
    f["distance_mm"] = b.get(16)
    f["roll_deg"] = b.get(10, True) / 10
    f["lift_mm"] = b.get(9) / 10
    f["steady"] = bool(b.get(1))
    o = b.get(9)
    f["obstacle_cm"] = None if o == 511 else o
    if len(data) >= 19:                            # compass (2026-11-17)
        f["mag_x"], f["mag_y"] = b.get(12, True), b.get(12, True)
    else:
        f["mag_x"] = f["mag_y"] = 0
    return f


def barcode_part(data):
    """BARCODE CAPTURE part, topic .../bc (frame.h): header + 12-bit readings."""
    b = Bits(data)
    if b.get(3) != 1:
        raise ValueError("unknown frame version")
    p = {"capture": b.get(5), "part": b.get(4), "parts": b.get(4), "count": b.get(11)}
    s = b.get(6)
    p["letter"] = CODE39[s] if s < len(CODE39) else None
    p["by_time"] = bool(b.get(1))
    p["strong_peaks"] = b.get(6)
    b.pos = 6 * 8
    p["samples"] = [b.get(12) for _ in range(((len(data) - 6) * 8) // 12)]
    return p


def barcode_raw_part(data):
    """BARCODE RAW part, topic .../br (frame.h): every 2 ms sample with each
    wheel's movement since the previous sample."""
    b = Bits(data)
    if b.get(3) != 1:
        raise ValueError("unknown frame version")
    p = {"capture": b.get(5), "part": b.get(6), "parts": b.get(6), "total": b.get(12)}
    p["samples"] = [(b.get(12), b.get(4, True), b.get(4, True))
                    for _ in range(((len(data) - 4) * 8) // 20)]
    return p


def command(words):
    cmd = COMMANDS[words[0].upper()]
    arg = 0
    if cmd == 3:
        arg = min(31, int(words[1]) // 16)
    elif cmd == 4:
        arg = NAVS.index(words[1].upper())
    return bytes([(cmd << 5) | arg])


def live(broker):
    import paho.mqtt.client as mqtt
    decoders = {"t": telemetry, "hb": heartbeat, "e": event, "f": live_frame,
                "bc": lambda d: {k: v for k, v in barcode_part(d).items() if k != "samples"}}

    def on_message(_c, _u, msg):
        kind = msg.topic.rsplit("/", 1)[-1]
        if kind in decoders:
            print(msg.topic, decoders[kind](msg.payload), flush=True)
        elif kind == "s":
            print(msg.topic, "online" if msg.payload == b"\x01" else "offline",
                  flush=True)

    try:                                      # paho-mqtt 2.x
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:                    # paho-mqtt 1.x
        client = mqtt.Client()
    client.on_message = on_message
    client.connect(broker)
    client.subscribe("robocar/#")
    print(f"listening on {broker} for robocar/# - Ctrl+C to stop", flush=True)
    try:
        client.loop_forever()
    except KeyboardInterrupt:
        print("stopped")


if __name__ == "__main__":
    kind, rest = sys.argv[1], sys.argv[2:]
    if kind == "live":
        live(rest[0])
    elif kind == "c":
        print(command(rest).hex())
    else:
        print({"t": telemetry, "hb": heartbeat, "e": event, "f": live_frame,
               "bc": barcode_part, "br": barcode_raw_part}[kind](bytes.fromhex(rest[0])))

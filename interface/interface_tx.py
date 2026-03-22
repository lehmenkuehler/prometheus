import socket, struct, time, math
from enum import IntEnum, Enum

# ETHERNET SETUP
MOTOR_CONTROL_UNIT_IP = "192.168.0.177"
MOTOR_CONTROL_UNIT_PORT = 5005

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
addr = (MOTOR_CONTROL_UNIT_IP, MOTOR_CONTROL_UNIT_PORT)

# KINEMATIC SEND INTERVAL
KINEMATIC_INTERVAL = 0.005

# PACKET TYPES
"""
Kinematic packets begin with 0x00 as the first byte.
The movement data dx and dy follow as two bytes each (int16 little-endian).

[0x00][dx_le16][dy_le16]

Example for dx=20 and dy=100:
0x00 0x14 0x00 0x64 0x00

"""
PACKET_KINEMATIC = 0x00


def send_kinematics(x: int, y: int, t: float):
    """Sends dx and dy for duration t, at a fixed interval."""

    x = max(-32767, min(32767, int(x)))
    y = max(-32767, min(32767, int(y)))

    payload = struct.pack("<Bhh", PACKET_KINEMATIC, int(x), int(y))
    t_end = time.perf_counter() + float(t)
    t_next = time.perf_counter()

    while time.perf_counter() < t_end:
        sock.sendto(payload, addr)
        t_next += KINEMATIC_INTERVAL
        dt = t_next - time.perf_counter()
        if dt > 0:
            time.sleep(dt)
        else:
            t_next = time.perf_counter()


"""
Button and wheel packets begin with 0x01 as the first byte.
The second byte is the event code (u8).

[0x01][event_u8]

Events are encoded as:

1)
Button down: ((btn & 0x7) << 4) | 0x08
Button up: ((btn & 0x7) << 4) | 0x00
With btn as LMB (0), RMB (1), MMB (2), X1 (3) and X2 (4)

Example for LMB down:
0x01 0x08

2)
Wheel up: 0x88 (analogous to the buttons as 0x80 | 0x08)
Wheel down: 0x80 (0x80 | 0x00)

Example for scroll wheel up:
0x01 0x88
  
"""
PACKET_EVENT = 0x01


class BTN(IntEnum):
    LMB = 0
    RMB = 1
    MMB = 2
    X1 = 3
    X2 = 4


class SPECIAL(Enum):
    WHEEL = 1


def EVENT_BUTTON_DOWN(btn: BTN) -> int:
    return ((int(btn) & 0x7) << 4) | 0x08


def EVENT_BUTTON_UP(btn: BTN) -> int:
    return ((int(btn) & 0x7) << 4) | 0x00


EVENT_WHEEL_UP = 0x80 | 0x08
EVENT_WHEEL_DOWN = 0x80 | 0x00


def send_event(button, state: bool):
    """Sends button or wheel event by button and state."""
    if isinstance(button, BTN):
        evt = EVENT_BUTTON_DOWN(button) if state else EVENT_BUTTON_UP(button)
    elif button is SPECIAL.WHEEL:
        evt = EVENT_WHEEL_UP if state else EVENT_WHEEL_DOWN
    else:
        raise TypeError("Unknown event type.")

    payload = struct.pack("<BB", PACKET_EVENT, evt)
    sock.sendto(payload, addr)


"""
Config packets begin with 0x02 as the first byte.
The second byte is the parameter ID (u8).
From the third byte on follows the raw value payload.

[0x02][id_u8][value_bytes...]

IDs implemented:
1. SCALE_XY_TOTAL (float32 LE): A scalar for all movements.
2. SCALE_XY_MOUSE (float32 LE): A scalar for input mouse movement.
3. SCALE_Y_MOUSE (float32 LE): A scalar for vertical input mouse movement.
4. DIRECT_PASSTHROUGH (u8; 0 or 1): Enabler for button and wheel passthrough.
5. BRAKE_MIN_MOUSE (int16 LE): Minimum brake threshold.
6. MOUSE_BOOST_MAX (uint16 LE): Velocity threshold for boost application.
7. MOUSE_BOOST_FACTOR (float32 LE): Multiplier for high-velocity mouse movements.

Examples:
SCALE_XY_TOTAL = 1.25:
0x02 0x01 [4 bytes float LE]

DIRECT_PASSTHROUGH = True:
0x02 0x04 0x01
"""
PACKET_SET = 0x02


def set_param_float(param_id: int, value: float):
    payload = struct.pack("<BBf", PACKET_SET, param_id, float(value))
    sock.sendto(payload, addr)


def set_param_bool(param_id: int, value: bool):
    payload = struct.pack("<BBB", PACKET_SET, param_id, 1 if value else 0)
    sock.sendto(payload, addr)


def set_param_u16(param_id: int, value: int):
    payload = struct.pack("<BBH", PACKET_SET, param_id, value & 0xFFFF)
    sock.sendto(payload, addr)


def set_scale_xy_total(v: float):
    set_param_float(1, v)


def set_scale_xy_mouse(v: float):
    set_param_float(2, v)


def set_vertical_factor(v: float):
    set_param_float(3, v)


def set_direct_passthrough(enabled: bool):
    set_param_bool(4, enabled)


def set_brake_min_mouse(v: int):
    set_param_u16(5, v)


def set_mouse_max_boost(v: int):
    set_param_u16(6, v)


def set_mouse_boost_factor(v: float):
    set_param_float(7, v)


"""
Brake packets begin with 0x03 as the first byte.
The second through fifth bytes contain a float32 little-endian value between 0.0 and 1.0.

[0x03][brake_f32_le]

Example for brake=0.75:
0x03 [4 bytes float LE]
"""
PACKET_BRAKE = 0x03


def send_brake(value_x: float, value_y: float = None):
    vx = float(value_x)
    if vx < 0.0:
        vx = 0.0
    if vx > 1.0:
        vx = 1.0
    vy = vx if value_y is None else float(value_y)
    if vy < 0.0:
        vy = 0.0
    if vy > 1.0:
        vy = 1.0
    payload = struct.pack("<Bff", PACKET_BRAKE, vx, vy)
    sock.sendto(payload, addr)


def send_brake_sine(duration_seconds: float, period_seconds: float = 5.0):
    t_end = time.perf_counter() + float(duration_seconds)
    t0 = time.perf_counter()
    t_next = time.perf_counter()
    while time.perf_counter() < t_end:
        t = time.perf_counter() - t0
        s = math.sin(2.0 * math.pi * (t / period_seconds))
        v = 0.3 + 0.7 * (0.5 * (s + 1.0))
        send_brake(v, v)
        t_next += KINEMATIC_INTERVAL
        dt = t_next - time.perf_counter()
        if dt > 0:
            time.sleep(dt)
        else:
            t_next = time.perf_counter()


"""
Calibration packets begin with 0x04 as the first byte.
The second byte is a subcommand (u8).

[0x04][sub_u8][payload_bytes...]

Subcommands:
0: Reset calibration on device (no payload).
1: Append rows as repeated triples of float32 little-endian:
     [angle_deg_f32][fct_r_f32][shift_a_deg_f32]...
2: Commit and enable calibration (no payload).

Examples:
Reset:
0x04 0x00

Append (one row: angle=30.0, fct_r=0.98, shift_a=1.5):
0x04 0x01 [12 bytes three f32 LE]

Commit:
0x04 0x02
"""
PACKET_CALIB = 0x04


def reset_calibration():
    payload = struct.pack("<BB", PACKET_CALIB, 0x00)
    sock.sendto(payload, addr)


def set_calibration(path: str, chunk_rows: int = 60, inter_packet_sleep: float = 0.40):
    import csv, struct, time

    rows = []
    with open(path, newline="") as f:
        sample = f.read(2048)
        f.seek(0)
        try:
            dialect = csv.Sniffer().sniff(sample) if sample else csv.excel
        except csv.Error:
            dialect = csv.excel
        rdr = csv.reader(f, dialect=dialect)
        header = next(rdr, None)

        def add(r):
            rows.append((float(r[0]), float(r[1]), float(r[2])))

        if (
            header
            and len(header) >= 3
            and header[0].strip().lower() in ("angle",)
            and header[1].strip().lower() in ("fct_r",)
            and header[2].strip().lower() in ("shift_a", "shift_a_deg")
        ):
            for r in rdr:
                if len(r) >= 3:
                    try:
                        add(r)
                    except:
                        pass
        else:
            if header and len(header) >= 3:
                try:
                    add(header)
                except:
                    pass
            for r in rdr:
                if len(r) >= 3:
                    try:
                        add(r)
                    except:
                        pass

    if not rows:
        return 0

    # reset
    reset_calibration()

    # append in chunks
    for i in range(0, len(rows), chunk_rows):
        chunk = rows[i : i + chunk_rows]
        payload = bytearray(struct.pack("<BB", PACKET_CALIB, 0x01))
        for a, r1, s in chunk:
            payload += struct.pack("<fff", float(a), float(r1), float(s))
        sock.sendto(payload, addr)
        time.sleep(inter_packet_sleep)

    # finalize
    sock.sendto(struct.pack("<BB", PACKET_CALIB, 0x02), addr)
    return len(rows)


if __name__ == "__main__":

    set_direct_passthrough(False)
    set_scale_xy_mouse(1.0)
    set_scale_xy_total(1.0)
    # set_vertical_factor(0.5)
    set_brake_min_mouse(50)

    set_mouse_max_boost(1000)
    set_mouse_boost_factor(1.0)

    # set_calibration(r"D:\prometheus\data\kinematics\2026_02_03\cdata.csv")

    # """
    print("Starting 20 second brake test in 2 seconds!")
    time.sleep(2.0)
    send_brake_sine(20)
    # """

    # """
    print("Starting movement and click test in 2 seconds!")
    time.sleep(2.0)
    send_kinematics(60, 20, 1.0)
    send_kinematics(-60, -20, 1.5)
    send_kinematics(40, 0, 1.0)
    send_kinematics(-100, 0, 0.5)
    send_kinematics(0, -20, 2.0)
    send_kinematics(150, 150, 0.5)

    time.sleep(1.0)
    send_event(BTN.RMB, True)
    time.sleep(0.2)
    send_event(BTN.RMB, False)
    send_kinematics(-10, -10, 0.3)
    time.sleep(0.1)
    send_event(BTN.LMB, True)
    time.sleep(0.2)
    send_event(BTN.LMB, False)

    time.sleep(0.5)
    send_event(SPECIAL.WHEEL, True)
    time.sleep(0.5)
    send_event(SPECIAL.WHEEL, False)
    # """

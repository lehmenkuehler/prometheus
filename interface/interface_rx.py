import socket
from struct import unpack

UDP_IP = "0.0.0.0"
UDP_PORT = 5005

BTN_NAMES = ["LMB", "RMB", "MMB", "X1", "X2"]


def decode_event(e: int) -> str:
    is_wheel = (e & 0x80) != 0
    if is_wheel:
        return f"WHEEL {'UP' if (e & 0x08) else 'DOWN'}"
    btn_id = (e >> 4) & 0x07
    val = (e & 0x08) != 0
    name = BTN_NAMES[btn_id] if btn_id < len(BTN_NAMES) else f"BTN{btn_id}"
    return f"{name} {'DOWN' if val else 'UP'}"


sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))
print(f"Listening on all interfaces, port {UDP_PORT}...")

while True:
    data, _ = sock.recvfrom(1024)
    if not data:
        continue
    ptype = data[0]

    # kinematics (0x00) - disabled in the firmware
    if ptype == 0 and len(data) >= 5:
        dx, dy = unpack("<hh", data[1:5])
        print(f"KIN dx={dx} dy={dy}")

    # button and wheel events (0x01)
    elif ptype == 1 and len(data) >= 2:
        evt = data[1]
        print(f"EVT {decode_event(evt)} (0x{evt:02X})")

    # info packets (0xF0)
    elif ptype == 0xF0 and len(data) >= 2:
        code = data[1]
        if code == 0x01:
            print("INFO: Mouse idle.")
        elif code == 0x02:
            print("INFO: Mouse active.")
        else:
            print(f"INFO: Unknown code {code}")
    else:
        print(f"RAW ({ptype}) {data.hex()}")

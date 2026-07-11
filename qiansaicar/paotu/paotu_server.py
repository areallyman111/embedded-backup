import serial
import socket
import threading
import time

try:
    import engineio.payload
    engineio.payload.Payload.max_decode_packets = 5000
except Exception:
    pass

from flask import Flask, render_template
from flask_socketio import SocketIO


SERIAL_PORT = "/dev/ttyS1"
BAUDRATE = 115200

VM_IP = "10.99.89.88"

ODOM_UDP_PORT = 9999
NAV_CMD_UDP_PORT = 10000

MAX_LINEAR = 0.50 #0.40 #0.22
MAX_ANGULAR = 1.2 #0.90

WHEEL_DEADBAND = 0.0
NAV_TIMEOUT = 1.10

AUTO_STEP = 0.80

ALIGN_ENTER_Z = 0.55#0.65
ALIGN_EXIT_Z = 0.35#0.40
ALIGN_STABLE_COUNT = 2
ALIGN_TURN_CMD = 3.0

ALIGN_MAX_COUNT = 6
ALIGN_COOLDOWN_COUNT = 4
ALIGN_STOP_COUNT = 3

DRIVE_LINEAR_ENABLE = 0.005
DRIVE_AFTER_ALIGN_COUNT = 2
DRIVE_FORWARD_CMD = 8.00 #6.00 #4.00
DRIVE_TURN_GAIN = 1.50 #1.20
DRIVE_MAX_TURN_DELTA = 0.65 #0.4

STOP_ANGULAR_Z = 0.03

SMALL_TURN_Z = 0.25#0.2
SMALL_TURN_CMD = 3.0
SMALL_TURN_ON_COUNT = 7
SMALL_TURN_OFF_COUNT = 3

NAV_PRINT_INTERVAL = 0.2


app = Flask(__name__)
socketio = SocketIO(
    app,
    cors_allowed_origins="*",
    async_mode="threading",
    ping_timeout=30,
    ping_interval=10,
    logger=False,
    engineio_logger=False
)


serial_lock = threading.Lock()
state_lock = threading.Lock()

mode = "manual"
last_serial_cmd = "m 0 0"
last_nav_time = 0.0
last_warn_time = 0.0
last_nav_print_time = 0.0

last_auto_left = 0.0
last_auto_right = 0.0

align_mode = False
align_stable_count = 0
align_count = 0
align_cooldown_count = 0
align_stop_count = 0
drive_after_align_count = 0
small_turn_counter = 0
nav_state_text = "idle"


try:
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.1)
    print(f"[INFO] Serial port {SERIAL_PORT} opened.")
except Exception as e:
    ser = None
    print(f"[ERROR] Failed to open serial port: {e}")


udp_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

udp_nav = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
udp_nav.bind(("0.0.0.0", NAV_CMD_UDP_PORT))


def clamp(value, low, high):
    return max(low, min(high, value))


def warn_throttled(message):
    global last_warn_time

    now = time.monotonic()
    if now - last_warn_time > 2.0:
        print(message)
        last_warn_time = now


def format_number(value):
    value = float(value)

    if abs(value) < 0.001:
        return "0"

    return f"{value:.2f}"


def send_status():
    socketio.emit("status", {
        "mode": mode
    })


def reset_auto_smooth():
    global last_auto_left, last_auto_right
    global align_mode, align_stable_count, align_count
    global align_cooldown_count, align_stop_count
    global drive_after_align_count
    global small_turn_counter, nav_state_text

    last_auto_left = 0.0
    last_auto_right = 0.0

    align_mode = False
    align_stable_count = 0
    align_count = 0
    align_cooldown_count = 0
    align_stop_count = 0
    drive_after_align_count = 0
    small_turn_counter = 0
    nav_state_text = "idle"


def reset_auto_wheels():
    global last_auto_left, last_auto_right

    last_auto_left = 0.0
    last_auto_right = 0.0


def parse_m_cmd(cmd):
    parts = cmd.strip().split()

    if len(parts) != 3:
        return None

    if parts[0] != "m":
        return None

    try:
        left = float(parts[1])
        right = float(parts[2])
    except Exception:
        return None

    left = clamp(left, -100.0, 100.0)
    right = clamp(right, -100.0, 100.0)

    if abs(left) <= WHEEL_DEADBAND:
        left = 0.0

    if abs(right) <= WHEEL_DEADBAND:
        right = 0.0

    if abs(left) < 0.001 and abs(right) < 0.001:
        return "m 0 0"

    return f"m {format_number(left)} {format_number(right)}"


def format_m_cmd(left, right):
    left = clamp(float(left), -100.0, 100.0)
    right = clamp(float(right), -100.0, 100.0)

    if abs(left) <= WHEEL_DEADBAND:
        left = 0.0

    if abs(right) <= WHEEL_DEADBAND:
        right = 0.0

    if abs(left) < 0.001 and abs(right) < 0.001:
        return "m 0 0"

    return f"m {format_number(left)} {format_number(right)}"


def smooth_auto_cmd(cmd):
    global last_auto_left, last_auto_right

    parts = cmd.split()

    if len(parts) != 3 or parts[0] != "m":
        reset_auto_smooth()
        return "m 0 0"

    try:
        target_left = float(parts[1])
        target_right = float(parts[2])
    except Exception:
        reset_auto_smooth()
        return "m 0 0"

    def step_value(current, target):
        diff = target - current

        if diff > AUTO_STEP:
            return current + AUTO_STEP

        if diff < -AUTO_STEP:
            return current - AUTO_STEP

        return target

    last_auto_left = step_value(last_auto_left, target_left)
    last_auto_right = step_value(last_auto_right, target_right)

    return format_m_cmd(last_auto_left, last_auto_right)


def write_serial(cmd):
    global last_serial_cmd

    if not ser or not ser.is_open:
        warn_throttled("[ERROR] Serial not available.")
        return

    parsed = parse_m_cmd(cmd)
    if parsed is None:
        warn_throttled(f"[WARN] Blocked invalid cmd: {cmd}")
        return

    try:
        with serial_lock:
            ser.write((parsed + "\n").encode("utf-8"))
            ser.flush()

        last_serial_cmd = parsed

    except Exception as e:
        warn_throttled(f"[ERROR] Serial write failed: {e}")


def nav_to_ti_cmd(linear_x, angular_z):
    global align_mode, align_stable_count, align_count
    global align_cooldown_count, align_stop_count
    global drive_after_align_count
    global small_turn_counter, nav_state_text

    linear_x = clamp(linear_x, -MAX_LINEAR, MAX_LINEAR)
    angular_z = clamp(angular_z, -MAX_ANGULAR, MAX_ANGULAR)

    abs_linear = abs(linear_x)
    abs_angular = abs(angular_z)

    if align_cooldown_count > 0:
        align_cooldown_count -= 1

    if align_stop_count > 0:
        nav_state_text = "align_stop"
        align_stop_count -= 1
        reset_auto_wheels()
        return "m 0 0"

    if (not align_mode) and abs_angular >= ALIGN_ENTER_Z and align_cooldown_count <= 0:
        align_mode = True
        align_stable_count = 0
        align_count = 0
        drive_after_align_count = 0
        small_turn_counter = 0

    if align_mode:
        nav_state_text = "align"
        align_count += 1

        if abs_angular <= ALIGN_EXIT_Z:
            align_stable_count += 1
        else:
            align_stable_count = 0

        if align_stable_count >= ALIGN_STABLE_COUNT or align_count >= ALIGN_MAX_COUNT:
            align_mode = False
            align_stable_count = 0
            align_count = 0
            align_cooldown_count = ALIGN_COOLDOWN_COUNT
            align_stop_count = ALIGN_STOP_COUNT
            drive_after_align_count = DRIVE_AFTER_ALIGN_COUNT
            small_turn_counter = 0
            nav_state_text = "align_stop"
            return "m 0 0"

        if angular_z > 0:
            return format_m_cmd(-ALIGN_TURN_CMD, ALIGN_TURN_CMD)

        if angular_z < 0:
            return format_m_cmd(ALIGN_TURN_CMD, -ALIGN_TURN_CMD)

        return "m 0 0"

    if abs_angular < STOP_ANGULAR_Z and abs_linear < DRIVE_LINEAR_ENABLE and drive_after_align_count <= 0:
        nav_state_text = "stop"
        small_turn_counter = 0
        return "m 0 0"

    if abs_angular >= SMALL_TURN_Z:
        nav_state_text = "small_turn_pulse"
        small_turn_counter += 1

        cycle_count = SMALL_TURN_ON_COUNT + SMALL_TURN_OFF_COUNT
        pulse_phase = (small_turn_counter - 1) % cycle_count

        if pulse_phase < SMALL_TURN_ON_COUNT:
            if angular_z > 0:
                return format_m_cmd(-SMALL_TURN_CMD, SMALL_TURN_CMD)

            if angular_z < 0:
                return format_m_cmd(SMALL_TURN_CMD, -SMALL_TURN_CMD)

        return "m 0 0"

    should_drive = (
        abs_linear >= DRIVE_LINEAR_ENABLE
        or drive_after_align_count > 0
        or align_cooldown_count > 0
    )

    if should_drive:
        nav_state_text = "drive"
        small_turn_counter = 0

        if drive_after_align_count > 0:
            drive_after_align_count -= 1

        if linear_x < -DRIVE_LINEAR_ENABLE:
            forward = -DRIVE_FORWARD_CMD
        else:
            forward = DRIVE_FORWARD_CMD

        turn_delta = angular_z * DRIVE_TURN_GAIN
        turn_delta = clamp(turn_delta, -DRIVE_MAX_TURN_DELTA, DRIVE_MAX_TURN_DELTA)

        left = forward - turn_delta
        right = forward + turn_delta

        return format_m_cmd(left, right)

    nav_state_text = "hold"
    return "m 0 0"


def serial_read_loop():
    if not ser:
        return

    print(f"[INFO] Forwarding serial data to VM {VM_IP}:{ODOM_UDP_PORT}")

    while True:
        try:
            raw_line = ser.readline()

            if not raw_line:
                continue

            text_line = raw_line.decode("utf-8", errors="ignore").strip()

            if not text_line:
                continue

            parts = text_line.split()

            if len(parts) > 0 and parts[0] in ["s", "i", "g"]:
                udp_tx.sendto(raw_line, (VM_IP, ODOM_UDP_PORT))

        except Exception:
            time.sleep(0.02)


def nav_udp_loop():
    global last_nav_time, last_nav_print_time

    print(f"[INFO] Listening Nav2 UDP on 0.0.0.0:{NAV_CMD_UDP_PORT}")

    while True:
        try:
            data, addr = udp_nav.recvfrom(1024)
            text = data.decode("utf-8", errors="ignore").strip()
            parts = text.split()

            if text in ["stop", "v0", "m 0 0"]:
                reset_auto_smooth()
                write_serial("m 0 0")
                last_nav_time = time.monotonic()
                continue

            if len(parts) != 3 or parts[0] != "nav":
                warn_throttled(f"[WARN] Unknown nav UDP from {addr}: {text}")
                continue

            linear_x = float(parts[1])
            angular_z = float(parts[2])

            with state_lock:
                current_mode = mode

            if current_mode != "auto":
                continue

            cmd = nav_to_ti_cmd(linear_x, angular_z)

            if cmd == "m 0 0":
                reset_auto_wheels()
                smooth_cmd = "m 0 0"
            else:
                smooth_cmd = smooth_auto_cmd(cmd)

            now = time.monotonic()
            if now - last_nav_print_time > NAV_PRINT_INTERVAL:
                print(
                    f"[NAV] state={nav_state_text} "
                    f"linear={linear_x:.3f}, angular={angular_z:.3f} "
                    f"-> {cmd} -> {smooth_cmd}"
                )
                last_nav_print_time = now

            last_nav_time = time.monotonic()
            write_serial(smooth_cmd)

        except Exception as e:
            warn_throttled(f"[WARN] nav_udp_loop error: {e}")
            time.sleep(0.02)


def watchdog_loop():
    global last_nav_time

    while True:
        time.sleep(0.2)

        with state_lock:
            current_mode = mode

        if current_mode == "auto":
            if last_nav_time > 0 and time.monotonic() - last_nav_time > NAV_TIMEOUT:
                if last_serial_cmd != "m 0 0":
                    reset_auto_smooth()
                    write_serial("m 0 0")


@app.route("/")
def index():
    return render_template("index.html")


@socketio.on("connect")
def handle_connect():
    send_status()


@socketio.on("set_mode")
def handle_set_mode(data):
    global mode, last_nav_time

    new_mode = data.get("mode", "manual")

    if new_mode not in ["manual", "auto"]:
        new_mode = "manual"

    changed = False

    with state_lock:
        if mode != new_mode:
            changed = True
        mode = new_mode
        last_nav_time = time.monotonic()

    reset_auto_smooth()
    write_serial("m 0 0")

    if changed:
        send_status()


@socketio.on("control")
def handle_control(data):
    global mode

    cmd = data.get("cmd", "m 0 0")
    parsed = parse_m_cmd(cmd)

    if parsed is None:
        return

    changed = False

    with state_lock:
        if mode != "manual":
            changed = True
        mode = "manual"

    reset_auto_smooth()
    write_serial(parsed)

    if changed:
        send_status()


if __name__ == "__main__":
    if not ser:
        print("[FATAL] Serial not available.")
        exit(1)

    threading.Thread(target=serial_read_loop, daemon=True).start()
    threading.Thread(target=nav_udp_loop, daemon=True).start()
    threading.Thread(target=watchdog_loop, daemon=True).start()

    print("[INFO] Paotu server started.")
    print("[INFO] Web server listening on 0.0.0.0:5000")
    print("[INFO] Manual mode uses m left right.")
    print("[INFO] Auto mode uses VM Nav2 control.")
    print(f"[INFO] Auto smooth step: {AUTO_STEP}")
    print(f"[INFO] Align enter z: {ALIGN_ENTER_Z}")
    print(f"[INFO] Align exit z: {ALIGN_EXIT_Z}")
    print(f"[INFO] Align stable count: {ALIGN_STABLE_COUNT}")
    print(f"[INFO] Align turn command: {ALIGN_TURN_CMD}")
    print(f"[INFO] Align max count: {ALIGN_MAX_COUNT}")
    print(f"[INFO] Align cooldown count: {ALIGN_COOLDOWN_COUNT}")
    print(f"[INFO] Align stop count: {ALIGN_STOP_COUNT}")
    print(f"[INFO] Drive linear enable: {DRIVE_LINEAR_ENABLE}")
    print(f"[INFO] Drive after align count: {DRIVE_AFTER_ALIGN_COUNT}")
    print(f"[INFO] Drive forward command: {DRIVE_FORWARD_CMD}")
    print(f"[INFO] Drive turn gain: {DRIVE_TURN_GAIN}")
    print(f"[INFO] Drive max turn delta: {DRIVE_MAX_TURN_DELTA}")
    print(f"[INFO] Stop angular z: {STOP_ANGULAR_Z}")
    print(f"[INFO] Small turn z: {SMALL_TURN_Z}")
    print(f"[INFO] Small turn command: {SMALL_TURN_CMD}")
    print(f"[INFO] Small turn on count: {SMALL_TURN_ON_COUNT}")
    print(f"[INFO] Small turn off count: {SMALL_TURN_OFF_COUNT}")
    print(f"[INFO] Nav print interval: {NAV_PRINT_INTERVAL}")

    try:
        socketio.run(
            app,
            host="0.0.0.0",
            port=5000,
            allow_unsafe_werkzeug=True
        )
    except KeyboardInterrupt:
        reset_auto_smooth()
        write_serial("m 0 0")
        if ser:
            ser.close()
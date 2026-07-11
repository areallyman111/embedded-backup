import socket
import serial
import threading
import time
import re


SERIAL_PORT = "/dev/ttyS1"
BAUDRATE = 115200

UDP_IP = "0.0.0.0"
UDP_PORT = 8888

CMD_TIMEOUT = 1.0
PRINT_IMU = False
PRINT_ZERO_SPEED = False


running = True
last_cmd_time = 0.0
last_cmd = "m 0 0"

m_pattern = re.compile(r"^m\s+(-?\d+)\s+(-?\d+)$")
simple_pattern = re.compile(r"^[vlr]-?\d+$")


def clamp(value, low, high):
    return max(low, min(high, value))


def sanitize_cmd(text):
    text = text.strip()

    if text in ["stop", "v0", "m0", "m 0 0"]:
        return "m 0 0"

    m = m_pattern.match(text)
    if m:
        left = clamp(int(m.group(1)), -100, 100)
        right = clamp(int(m.group(2)), -100, 100)
        return f"m {left} {right}"

    if simple_pattern.match(text):
        cmd_type = text[0]
        value = clamp(int(text[1:]), -100, 100)
        return f"{cmd_type}{value}"

    return None


def serial_reader(ser):
    last_print = 0.0

    while running:
        try:
            line = ser.readline()
            if not line:
                continue

            text = line.decode("utf-8", errors="ignore").strip()
            if not text:
                continue

            now = time.monotonic()

            if text.startswith("s "):
                parts = text.split()
                if len(parts) >= 3:
                    try:
                        a = int(parts[1])
                        b = int(parts[2])
                    except Exception:
                        continue

                    if a == 0 and b == 0 and not PRINT_ZERO_SPEED:
                        continue

                    if now - last_print > 0.2:
                        print("[TI]", text)
                        last_print = now

            elif text.startswith("i "):
                if PRINT_IMU and now - last_print > 0.5:
                    print("[TI]", text)
                    last_print = now

        except Exception as e:
            print("[WARN] serial read:", e)
            time.sleep(0.05)


def watchdog(ser):
    global last_cmd

    while running:
        time.sleep(0.1)

        if time.monotonic() - last_cmd_time > CMD_TIMEOUT:
            if last_cmd != "m 0 0":
                try:
                    ser.write(b"m 0 0\n")
                    ser.flush()
                    last_cmd = "m 0 0"
                    print("[SAFE] timeout stop")
                except Exception as e:
                    print("[WARN] watchdog:", e)


def main():
    global last_cmd_time, last_cmd, running

    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.05)
    print(f"[OK] serial opened: {SERIAL_PORT} {BAUDRATE}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"[OK] UDP listening on {UDP_IP}:{UDP_PORT}")
    print("[INFO] Send ASCII: m 20 20 / m 25 0 / m 0 25 / m 0 0")
    print("[INFO] Use repeated sending every 50ms or 100ms.")

    last_cmd_time = time.monotonic()

    threading.Thread(target=serial_reader, args=(ser,), daemon=True).start()
    threading.Thread(target=watchdog, args=(ser,), daemon=True).start()

    try:
        while True:
            data, addr = sock.recvfrom(1024)
            text = data.decode("utf-8", errors="ignore").strip()
            cmd = sanitize_cmd(text)

            if cmd is None:
                print(f"[DROP] from {addr}: {text}")
                continue

            ser.write((cmd + "\n").encode("utf-8"))
            ser.flush()

            last_cmd = cmd
            last_cmd_time = time.monotonic()

            print(f"[UDP] {addr} -> {cmd}")

    except KeyboardInterrupt:
        pass

    finally:
        running = False
        try:
            ser.write(b"m 0 0\n")
            ser.flush()
        except Exception:
            pass
        ser.close()
        sock.close()
        print("[EXIT] stopped")


if __name__ == "__main__":
    main()
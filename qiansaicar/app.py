import serial
import socket
import threading
import time
from flask import Flask, render_template
from flask_socketio import SocketIO


SERIAL_PORT = '/dev/ttyS1'
BAUDRATE = 115200
VM_IP = '10.99.89.88'
UDP_PORT = 9999

app = Flask(__name__)
socketio = SocketIO(app, cors_allowed_origins="*", max_decode_packets=3000)

udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

try:
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.1)
    print(f"[INFO] Serial port {SERIAL_PORT} opened exclusively.")
except Exception as e:
    print(f"[ERROR] Failed to open serial port: {e}")
    ser = None

serial_lock = threading.Lock()


def serial_read_loop():
    if not ser:
        return

    print(f"[INFO] Background UDP forwarding thread started -> {VM_IP}:{UDP_PORT}")

    while True:
        try:
            raw_line = ser.readline()

            if not raw_line:
                continue

            text_line = raw_line.decode('utf-8', errors='ignore').strip()

            if not text_line:
                continue

            parts = text_line.split()

            if len(parts) > 0 and parts[0] in ['s', 'i', 'g']:
                udp_sock.sendto(raw_line, (VM_IP, UDP_PORT))

        except Exception:
            pass


@app.route('/')
def index():
    return render_template('index.html')


@socketio.on('control')
def handle_control(data):
    cmd = data.get('cmd', 'm 0 0')

    if ser and ser.is_open:
        cmd_str = f"{cmd}\n"

        with serial_lock:
            try:
                ser.write(cmd_str.encode('utf-8'))
                ser.flush()
            except Exception as e:
                print(f"[ERROR] Serial write failed: {e}")


if __name__ == '__main__':
    read_thread = threading.Thread(target=serial_read_loop, daemon=True)
    read_thread.start()

    socketio.run(app, host='0.0.0.0', port=5000)
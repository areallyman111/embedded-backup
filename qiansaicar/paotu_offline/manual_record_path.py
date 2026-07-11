import json
import math
import time
import serial
import threading
import sys
from flask import Flask, render_template
from flask_socketio import SocketIO

class ContinuousOfflineRecorder:
    def __init__(self, port='/dev/ttyS1', baudrate=115200):
        # Master Unified Global Coordinates (Never reset blindly, tracks 24/7)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        # Absolute unified zero baseline from the first second of boot-up
        self.initial_global_yaw = None
        self.raw_yaw = 0.0
        self.imu_yaw = 0.0
        self.has_raw_yaw = False

        self.R = 0.0325  # Wheel radius
        self.N = 364.0   # Encoder ticks per revolution

        self.lock = threading.Lock()
        self.serial_lock = threading.Lock()
        self.left_acc = 0
        self.right_acc = 0

        self.running = True
        self.path_points = []
        self.MIN_DISTANCE_STEP = 0.15  # Save a waypoint every 15 cm

        self.from_place = ""
        self.to_place = ""
        self.output_file = ""
        
        self.is_recording_active = False  # Purely controls whether to append into the JSON list
        self.last_recorded_x = 0.0
        self.last_recorded_y = 0.0
        
        # Captured segment metadata placeholders
        self.start_segment_x = 0.0
        self.start_segment_y = 0.0
        self.start_segment_yaw = 0.0

        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            print("[INFO] Chassis serial opened exclusively.")
        except Exception as e:
            print(f"[FATAL] Failed to open chassis serial: {e}")
            exit(1)

    def normalize_angle(self, angle):
        while angle > math.pi: angle -= 2.0 * math.pi
        while angle < -math.pi: angle += 2.0 * math.pi
        return angle

    def start_new_segment(self, from_place, to_place, output_file):
        """?? CURED: Captures baseline telemetry ONLY when the robot is aligned and ready to run straight"""
        with self.lock:
            self.from_place = from_place
            self.to_place = to_place
            self.output_file = output_file
            
            # Snapshot absolute starting pose at this exact microsecond
            self.path_points = [{"x": round(self.x, 3), "y": round(self.y, 3)}]
            self.last_recorded_x = self.x
            self.last_recorded_y = self.y
            
            self.start_segment_x = self.x
            self.start_segment_y = self.y
            self.start_segment_yaw = self.theta
            
        self.is_recording_active = True

    def serial_read_and_odom_loop(self):
        print("[INFO] Background serial thread and global odometry running 24/7.")
        while self.running:
            try:
                raw_line = self.ser.readline()
                if not raw_line: continue

                text_line = raw_line.decode('utf-8', errors='ignore').strip()
                if not text_line: continue

                parts = text_line.split()
                if len(parts) > 0:
                    if parts[0] == 's' and len(parts) == 3:
                        with self.lock:
                            self.left_acc += int(parts[1])
                            self.right_acc += int(parts[2])
                    elif parts[0] == 'i' and len(parts) == 4:
                        yaw_deg = float(parts[3])
                        raw_yaw = math.radians(yaw_deg)
                        with self.lock:
                            self.raw_yaw = raw_yaw
                            self.has_raw_yaw = True
                            
                            if self.initial_global_yaw is None:
                                self.initial_global_yaw = raw_yaw
                            
                            self.imu_yaw = self.normalize_angle(raw_yaw - self.initial_global_yaw)

                # Odometry integration runs continuously 24/7 to maintain global frame consistency
                with self.lock:
                    l_ticks = self.left_acc
                    r_ticks = self.right_acc
                    current_yaw = self.imu_yaw
                    self.left_acc = 0
                    self.right_acc = 0
                    
                dist_l = (l_ticks / self.N) * (2.0 * math.pi * self.R)
                dist_r = (r_ticks / self.N) * (2.0 * math.pi * self.R)
                dist_c = (dist_l + dist_r) / 2.0
                
                delta_theta = self.normalize_angle(current_yaw - self.theta)
                mid_theta = self.theta + delta_theta / 2.0
                
                self.x += dist_c * math.cos(mid_theta)
                self.y += dist_c * math.sin(mid_theta)
                self.theta = current_yaw

                if self.is_recording_active:
                    dx = self.x - self.last_recorded_x
                    dy = self.y - self.last_recorded_y
                    if math.hypot(dx, dy) >= self.MIN_DISTANCE_STEP:
                        self.path_points.append({"x": round(self.x, 3), "y": round(self.y, 3)})
                        self.last_recorded_x = self.x
                        self.last_recorded_y = self.y
                        print(f"\r[RECORD] Saved global waypoint #{len(self.path_points)}: ({self.x:.2f}, {self.y:.2f})", end='', flush=True)

            except Exception:
                time.sleep(0.01)

    def write_serial(self, cmd):
        if self.ser and self.ser.is_open:
            cmd_str = f"{cmd}\n"
            with self.serial_lock:
                try:
                    self.ser.write(cmd_str.encode('utf-8'))
                    self.ser.flush()
                except Exception:
                    pass

    def save_current_segment(self):
        self.is_recording_active = False
        self.write_serial("m 0 0")
        
        if len(self.path_points) > 0:
            last_p = self.path_points[-1]
            if math.hypot(self.x - last_p["x"], self.y - last_p["y"]) > 0.03:
                self.path_points.append({"x": round(self.x, 3), "y": round(self.y, 3)})
        
        output_data = {
            "from": self.from_place,
            "to": self.to_place,
            "coordinate_mode": "absolute_global",  
            "rotate_to_start_heading": True,
            "start_map_pose": {
                "x": round(self.start_segment_x, 3), 
                "y": round(self.start_segment_y, 3), 
                "yaw": round(self.start_segment_yaw, 6) # True target orientation captured!
            },
            "min_distance_to_save": self.MIN_DISTANCE_STEP,
            "path": self.path_points
        }
        
        with open(self.output_file, 'w') as f:
            json.dump(output_data, f, indent=2)
            
        print(f"\n\n[SUCCESS] Exported absolute global path JSON file to: {self.output_file}")
        print(f"[INFO] Segment recorded successfully with {len(self.path_points)} points.")


# --- Flask Environment ---
app = Flask(__name__, template_folder='/home/loongson/qiansaicar/templates')
socketio = SocketIO(app, cors_allowed_origins="*", max_decode_packets=3000)
recorder = ContinuousOfflineRecorder()

@app.route('/')
def index():
    return render_template('index.html')

@socketio.on('control')
def handle_control(data):
    cmd = data.get('cmd', 'm 0 0')
    recorder.write_serial(cmd)

def dispatch_center_loop():
    while recorder.running:
        print("\n" + "="*50)
        print(">>> ABSOLUTE GLOBAL MISSION RECORDER MENU <<<")
        print("="*50)
        from_p = input("[INPUT] Enter START location (or 'q' to shut down server): ").strip()
        if from_p.lower() == 'q':
            print("[INFO] Shutting down recording server safely...")
            recorder.running = False
            recorder.write_serial("m 0 0")
            sys.exit(0)
            
        to_p = input("[INPUT] Enter DESTINATION: ").strip()
        output_file = f'/home/loongson/qiansaicar/paotu_offline/paths/{from_p}_to_{to_p}.json'
        
        # ?? FIXED: Two-Stage Interactive Prompt Segment
        print(f"\n[PREPARE] Configuration locked: {from_p} -> {to_p}")
        print("[PREPARE] Use your phone remote now to rotate and fully align the robot.")
        print("[STATUS] Waiting for manual chassis alignment completion...")
        
        # The script halts here safely; user can freely rotate the car without recording any noise points
        input("[PREPARE] Once the robot faces the target straight and is ready to roll, press [ENTER] to START logging...")
        
        # Trigger tracking chain configuration AT THE EXACT MOMENT OF DEPARTURE
        recorder.start_new_segment(from_p, to_p, output_file)
        
        print(f"\n[LIVE] Recording STARTED for: {from_p} -> {to_p}")
        print(f"[STATUS] Actual Absolute Start Location: ({recorder.x:.2f}, {recorder.y:.2f}, {math.degrees(recorder.theta):.1f} deg)")
        input("[LIVE] Driving... Press [ENTER] in this terminal anytime to SAVE this segment.")
        
        recorder.save_current_segment()

if __name__ == '__main__':
    threading.Thread(target=recorder.serial_read_and_odom_loop, daemon=True).start()
    threading.Thread(target=dispatch_center_loop, daemon=True).start()
    print("[INFO] Web server running on 0.0.0.0:5000")
    socketio.run(app, host='0.0.0.0', port=5000, allow_unsafe_werkzeug=True)
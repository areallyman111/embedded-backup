import os
import sys
import json
import math
import time
import serial
import threading
import struct
import traceback
import socket  
import cv2
import cv2.aruco as aruco
import numpy as np
from voice_manager import play_voice 

class OfflineRunner:
    def __init__(self, port='/dev/ttyS1', baudrate=115200, 
                 lidar_port='/dev/ttyS2', lidar_baud=230400,
                 voice_port='/dev/ttyS0', voice_baud=9600):
        
        # --- GPIO Physical Hardware Parameters ---
        self.LIGHT_PIN = 75
        self.LOCK_FEEDBACK_PIN = 74 
        self.LIGHT_ON_VAL = 1
        self.LIGHT_OFF_VAL = 0
        self.current_light_status = self.LIGHT_OFF_VAL
        self.last_door_status = -1

        # Unified Global Absolute Coordinates Tracking Parameters
        self.DATA_OVERLAP_TIME = 0.5
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        
        self.initial_global_yaw = None
        self.raw_yaw = 0.0
        self.has_raw_yaw = False

        self.R = 0.0305 
        self.N = 364.0

        self.lock = threading.Lock()
        self.left_acc = 0
        self.right_acc = 0
        self.imu_yaw = 0.0

        self.running = True
        
        # --- Event Registers ---
        self.vision_updated = False  # Event flag to trigger path-skipping only on ArUco scan
        
        # --- Speed Settings ---
        self.speed_straight = 6.5   
        self.speed_spin = 3.2       
        
        # --- Voice Controlled Dynamic States ---
        self.is_paused = False           
        self.next_destination = None     
        self.current_location = "gate"  
        
        self.lidar_scan = [12000.0] * 360 
        self.lidar_stamp = [0.0] * 360    
        
        self.front_obstacle_counter = 0
        self.OBSTACLE_TRIGGER_FRAMES = 3
        self.SLOWDOWN_DISTANCE_MM = 850
        self.CRITICAL_STOP_DISTANCE_MM = 430
        self.DATA_EXPIRY_TIME = 0.4
        self.WAIT_DURATION_SECONDS = 3.0  
        
        self.debug_lidar = False
        self.last_obstacle_debug_time = 0.0

        # Hallway is about 170cm wide. The thresholds below leave room for
        # the robot body, wheel drift, and a small lidar/camera mounting offset.
        self.FRONT_DANGER_ARC = (-18, 18)
        self.FRONT_SLOW_ARC = (-30, 30)
        self.LEFT_CLEAR_ARC = (25, 85)
        self.RIGHT_CLEAR_ARC = (275, 335)
        self.LEFT_GUARD_ARC = (70, 120)
        self.RIGHT_GUARD_ARC = (240, 290)
        self.MIN_SIDE_CLEARANCE_MM = 560
        self.PREFERRED_SIDE_CLEARANCE_MM = 680
        self.SIDE_DECISION_MARGIN_MM = 120
        self.DETOUR_FRONT_ABORT_MM = 450
        self.SPIN_FRONT_ABORT_MM = 260
        self.FRONT_DANGER_IDX = self._build_lidar_indices(*self.FRONT_DANGER_ARC)
        self.FRONT_SLOW_IDX = self._build_lidar_indices(*self.FRONT_SLOW_ARC)
        self.LEFT_CLEAR_IDX = self._build_lidar_indices(*self.LEFT_CLEAR_ARC)
        self.RIGHT_CLEAR_IDX = self._build_lidar_indices(*self.RIGHT_CLEAR_ARC)
        self.LEFT_GUARD_IDX = self._build_lidar_indices(*self.LEFT_GUARD_ARC)
        self.RIGHT_GUARD_IDX = self._build_lidar_indices(*self.RIGHT_GUARD_ARC)
        
        # --- UDP Peripheral Configuration ---
        self.TI_BOARD_IP = "192.168.1.100"  
        self.TI_BOARD_PORT = 8080           
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # --- ArUco Vision Configuration & ROS2 Calibrated Matrix Metrics ---
        self.MARKER_SIZE = 0.10  
        self.camera_matrix = np.array([
            [691.28914,   0.00000, 302.12653],  
            [  0.00000, 690.65112, 207.48729],  
            [  0.00000,   0.00000,   1.00000]   
        ], dtype=np.float32)
        
        self.dist_coeffs = np.array(
            [-0.354230, 0.162404, 0.000080, -0.000033, 0.000000],  
            dtype=np.float32
        )
        
        self.obj_points = np.array([
            [-self.MARKER_SIZE/2,  self.MARKER_SIZE/2, 0],
            [ self.MARKER_SIZE/2,  self.MARKER_SIZE/2, 0],
            [ self.MARKER_SIZE/2, -self.MARKER_SIZE/2, 0],
            [-self.MARKER_SIZE/2, -self.MARKER_SIZE/2, 0]
        ], dtype=np.float32)

        # Global Landmark Map Database
        self.GLOBAL_LANDMARK_MAP = {
            20: (0.0, 0.0, 0.0),
            24: (1.65, 5.01, 0.0),
            21: (2.678, -0.163, 0.0)
        }

        self.last_save_time = 0.0
        
        # --- Execute Local GPIO Hardware Exports & Init ---
        self._init_gpio_hardware()

        # --- Serial Connection Initializations ---
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            print("[INFO] Chassis serial opened successfully.")
            self.voice_ser = serial.Serial(voice_port, voice_baud, timeout=0.1)
            print(f"[INFO] Native hardware voice serial active on {voice_port} @ {voice_baud}bps.")
        except Exception as e:
            print(f"[FATAL] Failed to open system serial channels: {e}")
            exit(1)

        # --- Async Core Service Threads Spawning ---
        threading.Thread(target=self._serial_read_loop, daemon=True).start()
        threading.Thread(target=self._lidar_read_loop, args=(lidar_port, lidar_baud), daemon=True).start()
        threading.Thread(target=self._voice_command_loop, daemon=True).start()
        threading.Thread(target=self._lean_vision_pipeline, daemon=True).start()
        threading.Thread(target=self._door_autolock_monitor, daemon=True).start()

    def _init_gpio_hardware(self):
        gpio_light_path = f"/sys/class/gpio/gpio{self.LIGHT_PIN}"
        if not os.path.exists(gpio_light_path):
            with open("/sys/class/gpio/export", "w") as f:
                f.write(str(self.LIGHT_PIN))
            time.sleep(0.1)

        with open(f"{gpio_light_path}/direction", "w") as f:
            f.write("low" if self.LIGHT_OFF_VAL == 0 else "high")
        self.set_light_hardware(self.LIGHT_OFF_VAL)
        print(f"[HARDWARE INIT] GPIO {self.LIGHT_PIN} locked to default OFF state.")

        gpio_feedback_path = f"/sys/class/gpio/gpio{self.LOCK_FEEDBACK_PIN}"
        if not os.path.exists(gpio_feedback_path):
            with open("/sys/class/gpio/export", "w") as f:
                f.write(str(self.LOCK_FEEDBACK_PIN))
            time.sleep(0.1)

        with open(f"{gpio_feedback_path}/direction", "w") as f:
            f.write("in")
        
        self.last_door_status = self.read_door_hardware()
        print(f"[HARDWARE INIT] GPIO {self.LOCK_FEEDBACK_PIN} input active. Sync Door Status: {self.last_door_status}")

    def read_door_hardware(self):
        val_path = f"/sys/class/gpio/gpio{self.LOCK_FEEDBACK_PIN}/value"
        try:
            with open(val_path, "r") as f:
                return int(f.read().strip())
        except:
            return 0

    def set_light_hardware(self, status):
        val_path = f"/sys/class/gpio/gpio{self.LIGHT_PIN}/value"
        try:
            with open(val_path, "w") as f:
                f.write(str(status))
            self.current_light_status = status
        except Exception as e:
            print(f"[LIGHT ERROR] Failed to push pin layout state: {e}")

    def trigger_lock(self):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(b"u\n")
                self.ser.flush()
                time.sleep(0.05)  
                self.ser.write(b"u\n")
                self.ser.flush()
                print("[HARDWARE ACTUATOR] Double-pulse unlock burst fired cleanly down ttyS1 channel.")
            except Exception as e:
                print(f"[LOCK ERROR] Hardware pulse execution failure: {e}")

    def _door_autolock_monitor(self):
        print("[SYSTEM] Local hardware lock/light interlock agent active.")
        while self.running:
            current_door = self.read_door_hardware()
            if current_door != self.last_door_status:
                if current_door == 0:  
                    print("\n[AUTO-INTERLOCK] Door CLOSED switch edge -> Dimming Light OFF.")
                    self.set_light_hardware(self.LIGHT_OFF_VAL)
                else:                  
                    print("\n[AUTO-INTERLOCK] Door OPEN switch edge -> Igniting Light ON.")
                    self.set_light_hardware(self.LIGHT_ON_VAL)
                self.last_door_status = current_door
            time.sleep(0.1)

    def normalize_angle(self, angle):
        while angle > math.pi: angle -= 2.0 * math.pi
        while angle < -math.pi: angle += 2.0 * math.pi
        return angle

    def _serial_read_loop(self):
        while self.running:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line: continue
                parts = line.split()
                if len(parts) == 3 and parts[0] == 's':
                    with self.lock:
                        self.left_acc += int(parts[1])
                        self.right_acc += int(parts[2])
                elif len(parts) == 4 and parts[0] == 'i':
                    yaw_deg = float(parts[3])
                    raw_yaw = math.radians(yaw_deg)
                    with self.lock:
                        self.raw_yaw = raw_yaw
                        self.has_raw_yaw = True
                        if self.initial_global_yaw is None: 
                            self.initial_global_yaw = raw_yaw
                        self.imu_yaw = self.normalize_angle(raw_yaw - self.initial_global_yaw)
            except Exception:
                time.sleep(0.02)

    def _lean_vision_pipeline(self):
        print("[SYSTEM] Super lean single-thread ArUco pipeline initialized.")
        cap = cv2.VideoCapture(0)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        legacy_mode = False
        try:
            aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
            aruco_params = aruco.DetectorParameters()
            aruco_params.adaptiveThreshWinSizeStep = 15
            aruco_params.minMarkerPerimeterRate = 0.08
            detector = aruco.ArucoDetector(aruco_dict, aruco_params)
        except AttributeError:
            legacy_mode = True
            try:
                aruco_dict = aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            except AttributeError:
                aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            aruco_params = cv2.aruco.DetectorParameters_create()
            aruco_params.adaptiveThreshWinSizeStep = 15
            aruco_params.minMarkerPerimeterRate = 0.08

        frame_counter = 0
        while self.running:
            try:
                ret, frame = cap.read()
                if not ret or frame is None:
                    time.sleep(0.01)
                    continue

                frame_counter += 1
                if frame_counter % 6 == 0:
                    small_img = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_NEAREST)
                    gray = cv2.cvtColor(small_img, cv2.COLOR_BGR2GRAY)
                    
                    if not legacy_mode:
                        corners, ids, _ = detector.detectMarkers(gray)
                    else:
                        corners, ids, _ = aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)
                        
                    if ids is not None:
                        scaled_corners = [c * 2.0 for c in corners]
                        for i in range(len(ids)):
                            marker_id = int(ids[i][0])
                            if marker_id in self.GLOBAL_LANDMARK_MAP:
                                m_world_x, m_world_y, _ = self.GLOBAL_LANDMARK_MAP[marker_id]
                                
                                _, rvec, tvec = cv2.solvePnP(
                                    self.obj_points, scaled_corners[i][0], self.camera_matrix, self.dist_coeffs, flags=cv2.SOLVEPNP_ITERATIVE
                                )
                                cam_x, cam_z = float(tvec[0][0]), float(tvec[2][0])
                                rel_dist = math.hypot(cam_x, cam_z)
                                rel_angle_cam = math.atan2(-cam_x, cam_z)
                                
                                with self.lock:
                                    current_robot_theta = self.theta
                                    
                                calculated_world_x = m_world_x - rel_dist * math.cos(current_robot_theta + rel_angle_cam)
                                calculated_world_y = m_world_y - rel_dist * math.sin(current_robot_theta + rel_angle_cam)
                                
                                self.update_global_pose(calculated_world_x, calculated_world_y, current_robot_theta)
                                print(f"[VISION OVERRIDE] Target locked! Resetting pose via Marker ID {marker_id}: ({calculated_world_x:.2f}, {calculated_world_y:.2f})")
                                
                                now = time.time()
                                if now - self.last_save_time > 2.0:
                                    self.last_save_time = now
                                    aruco.drawDetectedMarkers(frame, scaled_corners, ids)
                                    cv2.putText(frame, f"ID:{marker_id} Lock Pose X:{calculated_world_x:.2f} Y:{calculated_world_y:.2f}", 
                                                (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                                    img_path = f"/home/loongson/qiansaicar/paotu_offline/detected_id_{marker_id}.jpg"
                                    cv2.imwrite(img_path, frame)
                                    print(f"[VISION IMAGE] Diagnostic frame saved cleanly to: {img_path}")

                time.sleep(0.01)
            except Exception as e:
                print(f"[VISION ERROR] Pipeline inner cycle exception: {e}")
                time.sleep(0.05)

        cap.release()

    def update_global_pose(self, new_x, new_y, new_theta=None):
        with self.lock:
            self.x = new_x
            self.y = new_y
            if new_theta is not None:
                self.theta = new_theta
            self.left_acc = 0
            self.right_acc = 0
            self.vision_updated = True  # Fire the event trigger flag cleanly!

    def send_udp_cmd(self, cmd_str):
        try:
            self.udp_sock.sendto(cmd_str.encode('utf-8'), (self.TI_BOARD_IP, self.TI_BOARD_PORT))
        except Exception:
            pass

    def _voice_command_loop(self):
        print("[SYSTEM] Hex byte voice command parsing service fully initialized.")
        BYTE_MISSION_MAP = {
            0x00: "surgery", 0x01: "emergency", 0x02: "inpatient",
            0x10: "gate", 0x11: "inpatient", 0x12: "pharmacy",
            0x13: "patient6", 0x14: "patient5"
        }
        
        while self.running:
            try:
                if self.voice_ser.in_waiting > 0:
                    raw_byte = self.voice_ser.read(1)
                    if not raw_byte: continue
                    hex_val = raw_byte[0]
                    print(f"\n[VOICE RX HEX] Caught command byte descriptor: 0x{hex_val:02X}")
                    
                    if hex_val in BYTE_MISSION_MAP:
                        target_node = BYTE_MISSION_MAP[hex_val]
                        with self.lock:
                            self.next_destination = target_node
                        play_voice(f"ack_{target_node}")
                    elif hex_val == 0xFF:
                        play_voice("wozai")
                    elif hex_val == 0x03:
                        with self.lock: self.is_paused = True
                        play_voice("ack_pause")
                    elif hex_val == 0x06:
                        with self.lock: self.is_paused = False
                    elif hex_val == 0x04:
                        with self.lock: self.speed_straight = max(self.speed_straight - 1.0, 3.5)
                        play_voice("ack_speed_down")
                    elif hex_val == 0x05:
                        with self.lock: self.speed_straight = min(self.speed_straight + 1.0, 9.0)
                        play_voice("ack_speed_up")
                    elif hex_val == 0x07:
                        play_voice("ack_open_door")
                        self.trigger_lock()       
                        self.send_udp_cmd("OPEN_DOOR")
                    elif hex_val == 0x08:
                        play_voice("ack_light_on")
                        self.set_light_hardware(self.LIGHT_ON_VAL)  
                        self.send_udp_cmd("LIGHT_ON")
                    elif hex_val == 0x09:
                        play_voice("ack_light_off")
                        self.set_light_hardware(self.LIGHT_OFF_VAL) 
                        self.send_udp_cmd("LIGHT_OFF")
            except Exception as e:
                print(f"[VOICE ERROR] Exception inside native serial parser loop: {e}")
            time.sleep(0.01)

    def align_to_global_yaw(self, target_global_yaw):
        if self.initial_global_yaw is None or not self.has_raw_yaw: return
        print(f"\n[ACTION] Surgical Initial Alignment: {math.degrees(target_global_yaw):.1f} deg")
        small_turn_counter = 0
        SMALL_TURN_ON_COUNT, SMALL_TURN_OFF_COUNT = 3, 7
        cycle_count = SMALL_TURN_ON_COUNT + SMALL_TURN_OFF_COUNT
        max_loop_safety, loop_run = 300, 0
        
        while self.running and loop_run < max_loop_safety:
            if self.is_paused:
                self.stop_robot()
                time.sleep(0.05)
                continue
            loop_run += 1
            current_global_yaw = self.normalize_angle(self.raw_yaw - self.initial_global_yaw)
            error_yaw = self.normalize_angle(target_global_yaw - current_global_yaw)
            if abs(error_yaw) < 0.008: break  
            if abs(error_yaw) > 0.15:
                small_turn_counter = 0 
                if error_yaw > 0: self.send_cmd(f"m {-self.speed_spin} {self.speed_spin}")
                else: self.send_cmd(f"m {self.speed_spin} {-self.speed_spin}")
            else:
                small_turn_counter += 1
                pulse_phase = (small_turn_counter - 1) % cycle_count
                if pulse_phase < SMALL_TURN_ON_COUNT:
                    pulse_speed = 3.5  
                    if error_yaw > 0: self.send_cmd(f"m {-pulse_speed} {pulse_speed}")
                    else: self.send_cmd(f"m {pulse_speed} {-pulse_speed}")
                else:
                    self.send_cmd("m 0 0")
            time.sleep(0.05)
        self.stop_robot()
        time.sleep(0.5)

    def _lidar_read_loop(self, port, baud):
        try:
            lidar_ser = serial.Serial(port, baud, timeout=0.1)
            buffer = b''
            while self.running:
                if lidar_ser.in_waiting > 0:
                    buffer += lidar_ser.read(lidar_ser.in_waiting)
                    while len(buffer) >= 47:
                        header_idx = buffer.find(b'\x54\x2C')
                        if header_idx == -1:
                            buffer = buffer[-1:] if buffer[-1:] == b'\x54' else b''
                            break
                        if header_idx > 0: buffer = buffer[header_idx:]
                        if len(buffer) < 47: break
                        if len(buffer) > 47 and buffer[47] != 0x54:
                            buffer = buffer[2:]
                            continue
                        packet = buffer[:47]
                        buffer = buffer[47:]
                        self._parse_lidar_packet(packet)
                else: time.sleep(0.005)
        except Exception: pass

    def _parse_lidar_packet(self, data):
        try:
            start_angle = struct.unpack('<H', data[4:6])[0] / 100.0
            end_angle = struct.unpack('<H', data[42:44])[0] / 100.0
            diff = end_angle - start_angle
            if diff < 0: diff += 360.0
            step = diff / 11.0
            current_time = time.time()
            for i in range(12):
                raw_angle = start_angle + i * step
                if raw_angle >= 360.0: raw_angle -= 360.0
                idx = int(raw_angle) % 360
                offset = 6 + (i * 3)
                dist_mm = struct.unpack('<H', data[offset:offset+2])[0]
                if 160 < dist_mm < 12000: self.lidar_scan[idx] = dist_mm
                else: self.lidar_scan[idx] = 12000.0
                self.lidar_stamp[idx] = current_time
        except Exception: pass

    def wait_until_ready(self, timeout=5.0):
        print("[INFO] Waiting for IMU initialization...")
        start = time.time()
        while time.time() - start < timeout:
            with self.lock:
                if self.initial_global_yaw is not None: return True
            time.sleep(0.05)
        return False

    def update_odom(self):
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

    def send_cmd(self, cmd_str):
        if self.ser and self.ser.is_open:
            self.ser.write((cmd_str + '\n').encode('utf-8'))
            self.ser.flush()

    def stop_robot(self):
        for _ in range(3): self.send_cmd("m 0 0")

    def load_path(self, filepath):
        try:
            with open(filepath, 'r') as f:
                data = json.load(f)
                start_yaw = data.get('start_map_pose', {}).get('yaw', 0.0)
                return data['path'], start_yaw
        except Exception: return [], 0.0

    def _build_lidar_indices(self, start_deg, end_deg):
        start = int(round(start_deg)) % 360
        end = int(round(end_deg)) % 360
        if start <= end:
            return tuple(range(start, end + 1))
        return tuple(range(start, 360)) + tuple(range(0, end + 1))

    def lidar_sector_stats(self, indices, expiry=None):
        if expiry is None:
            expiry = self.DATA_EXPIRY_TIME
        now = time.time()
        valid_count = 0
        min_dist = 12000.0
        total_dist = 0.0
        for idx in indices:
            if now - self.lidar_stamp[idx] < expiry:
                dist = self.lidar_scan[idx]
                if 160 < dist < 12000:
                    valid_count += 1
                    total_dist += dist
                    if dist < min_dist:
                        min_dist = dist

        if valid_count == 0:
            return 0, 12000.0, 0.0

        avg_dist = total_dist / valid_count
        score = min(avg_dist, min_dist + 220.0)
        return valid_count, min_dist, score

    def make_filtered_front_distance(self):
        valid_count, min_dist, _ = self.lidar_sector_stats(self.FRONT_DANGER_IDX)
        return min_dist if valid_count else 12000.0

    def make_front_slowdown_distance(self):
        valid_count, _, score = self.lidar_sector_stats(self.FRONT_SLOW_IDX)
        return score if valid_count else 12000.0

    def is_front_blocked(self, threshold_mm=None):
        if threshold_mm is None:
            threshold_mm = self.DETOUR_FRONT_ABORT_MM
        return self.make_filtered_front_distance() < threshold_mm

    def evaluate_avoidance_space(self):
        left_front_n, _, left_front_score = self.lidar_sector_stats(self.LEFT_CLEAR_IDX)
        right_front_n, _, right_front_score = self.lidar_sector_stats(self.RIGHT_CLEAR_IDX)
        left_guard_n, _, left_guard_score = self.lidar_sector_stats(self.LEFT_GUARD_IDX, expiry=self.DATA_OVERLAP_TIME)
        right_guard_n, _, right_guard_score = self.lidar_sector_stats(self.RIGHT_GUARD_IDX, expiry=self.DATA_OVERLAP_TIME)

        def side_score(primary_n, primary_score, guard_n, guard_score):
            if primary_n < 3:
                return 0.0
            if guard_n >= 3:
                return min(primary_score, guard_score)
            return primary_score

        left_score = side_score(left_front_n, left_front_score, left_guard_n, left_guard_score)
        right_score = side_score(right_front_n, right_front_score, right_guard_n, right_guard_score)
        left_ok = left_score >= self.MIN_SIDE_CLEARANCE_MM
        right_ok = right_score >= self.MIN_SIDE_CLEARANCE_MM

        if left_ok and right_ok:
            if left_score - right_score > self.SIDE_DECISION_MARGIN_MM:
                side = "left"
            elif right_score - left_score > self.SIDE_DECISION_MARGIN_MM:
                side = "right"
            else:
                side = "left" if left_score >= right_score else "right"
        elif left_ok:
            side = "left"
        elif right_ok:
            side = "right"
        else:
            side = None

        now = time.time()
        if self.debug_lidar and now - self.last_obstacle_debug_time > 0.7:
            self.last_obstacle_debug_time = now
            print(
                f"[LIDAR SPACE] L={left_score:.0f}mm "
                f"(front_n={left_front_n}, guard_n={left_guard_n}) | "
                f"R={right_score:.0f}mm "
                f"(front_n={right_front_n}, guard_n={right_guard_n}) | "
                f"decision={side}"
            )

        return side, left_score, right_score

    def smart_dynamic_avoidance(self, left_clear_dist, right_clear_dist):
        SIDE_STEP_M, FORWARD_STEP_M = 0.35, 0.70
        def execute_relative_spin(angle_rad):
            start_yaw = self.imu_yaw
            target_yaw = self.normalize_angle(start_yaw + angle_rad)
            timeout = 3.5
            spin_start = time.time()
            while self.running and (time.time() - spin_start < timeout):
                if self.is_paused: self.stop_robot(); time.sleep(0.05); continue
                if self.is_front_blocked(self.SPIN_FRONT_ABORT_MM):
                    self.stop_robot()
                    print("[AVOIDANCE SAFE-STOP] Obstacle is too close for a safe in-place spin.")
                    return False
                self.update_odom()
                error = self.normalize_angle(target_yaw - self.imu_yaw)
                if abs(error) < 0.06:
                    self.stop_robot(); time.sleep(0.2)
                    return True
                speed = self.speed_spin if error > 0 else -self.speed_spin
                self.send_cmd(f"m {round(-speed, 2)} {round(speed, 2)}")
                time.sleep(0.05)
            self.stop_robot(); time.sleep(0.2)
            return abs(self.normalize_angle(target_yaw - self.imu_yaw)) < 0.16

        def execute_straight_drive(distance_m):
            self.update_odom()
            start_x, start_y = self.x, self.y
            timeout = 5.0
            drive_start = time.time()
            while self.running and (time.time() - drive_start < timeout):
                if self.is_paused: self.stop_robot(); time.sleep(0.05); continue
                self.update_odom()
                traveled = math.hypot(self.x - start_x, self.y - start_y)
                if traveled >= distance_m:
                    self.stop_robot(); time.sleep(0.2)
                    return True
                if self.is_front_blocked(self.DETOUR_FRONT_ABORT_MM):
                    self.stop_robot()
                    print("[AVOIDANCE SAFE-STOP] Front blocked during detour drive; aborting forward step.")
                    return False
                self.send_cmd(f"m {round(self.speed_straight, 2)} {round(self.speed_straight, 2)}")
                time.sleep(0.05)
            self.stop_robot(); time.sleep(0.2)
            return False

        side, left_score, right_score = self.evaluate_avoidance_space()

        if side == "left":
            print(f"[AVOIDANCE] LEFT lane selected. L={left_score:.0f}mm R={right_score:.0f}mm")
            steps = [
                (execute_relative_spin, math.pi / 2.0),
                (execute_straight_drive, SIDE_STEP_M),
                (execute_relative_spin, -math.pi / 2.0),
                (execute_straight_drive, FORWARD_STEP_M),
                (execute_relative_spin, -math.pi / 2.0),
                (execute_straight_drive, SIDE_STEP_M),
                (execute_relative_spin, math.pi / 2.0)
            ]
        elif side == "right":
            print(f"[AVOIDANCE] RIGHT lane selected. L={left_score:.0f}mm R={right_score:.0f}mm")
            steps = [
                (execute_relative_spin, -math.pi / 2.0),
                (execute_straight_drive, SIDE_STEP_M),
                (execute_relative_spin, math.pi / 2.0),
                (execute_straight_drive, FORWARD_STEP_M),
                (execute_relative_spin, math.pi / 2.0),
                (execute_straight_drive, SIDE_STEP_M),
                (execute_relative_spin, -math.pi / 2.0)
            ]
        else:
            print(f"[AVOIDANCE] No safe side lane. Holding position. L={left_score:.0f}mm R={right_score:.0f}mm")
            self.stop_robot(); time.sleep(0.8); self.front_obstacle_counter = 0
            return False

        for action, value in steps:
            if not action(value):
                self.stop_robot()
                self.front_obstacle_counter = 0
                return False

        self.front_obstacle_counter = 0
        return True

    def follow_path(self, path):
        """ Event-driven path tracker with pure closest-forward-node magnetic latching """
        total_points = len(path)
        i = 0
        
        while i < total_points and self.running:
            target = path[i]
            target_x, target_y = target['x'], target['y']
            print(f"\n[GO] Waypoint {i+1}/{total_points}: ({target_x:.2f}, {target_y:.2f})")
            waypoint_start_time = time.time()
            
            while self.running:
                if self.is_paused: self.stop_robot(); time.sleep(0.05); waypoint_start_time = time.time(); continue
                self.update_odom()
                
                # === INTERCEPTOR: Executes ONLY at the exact millisecond an ArUco pose update occurs ===
                if getattr(self, 'vision_updated', False):
                    self.vision_updated = False  # Reset event register immediately
                    
                    best_k = i
                    min_dist = float('inf')
                    
                    # Scan all remaining waypoints to find the absolute closest node IN FRONT of the robot
                    for k in range(i, total_points):
                        dx_k = path[k]['x'] - self.x
                        dy_k = path[k]['y'] - self.y
                        dist_k = math.hypot(dx_k, dy_k)
                        
                        # Dot product constraints: Only lock onto points physically ahead of the car's orientation
                        dot_product = dx_k * math.cos(self.theta) + dy_k * math.sin(self.theta)
                        
                        if dot_product > 0 and dist_k < min_dist:
                            min_dist = dist_k
                            best_k = k
                    
                    # Dynamic adjustment: smoothly switch target index if a better forward node exists
                    if best_k != i:
                        print(f"[VISION LATCH] Pose updated. Magnetically latching to closest forward waypoint {best_k+1}/{total_points} (Dist: {min_dist:.2f}m).")
                        i = best_k
                        break  # Break inner loop to instantly refresh and track the new optimal node
                
                dx, dy = target_x - self.x, target_y - self.y
                distance = math.hypot(dx, dy)
                if distance < 0.35: 
                    i += 1
                    break
                
                error_yaw = self.normalize_angle(math.atan2(dy, dx) - self.theta)
                if abs(error_yaw) > 2.5 and i < total_points - 1: 
                    i += 1
                    break
                
                # Loose angular filter threshold to swallow lateral updates without causing spin-in-place jerks
                if 1.0 < abs(error_yaw) <= 2.5:
                    target_heading = self.normalize_angle(self.theta + error_yaw)
                    spin_start = time.time()
                    while self.running:
                        if self.is_paused: break
                        self.update_odom()
                        error_heading = self.normalize_angle(target_heading - self.theta)
                        if abs(error_heading) < 0.30 or time.time() - spin_start > 4.0: break
                        if error_heading > 0: self.send_cmd(f"m {-self.speed_spin} {self.speed_spin}")
                        else: self.send_cmd(f"m {self.speed_spin} {-self.speed_spin}")
                        time.sleep(0.04)
                    self.stop_robot(); time.sleep(0.15); waypoint_start_time = time.time(); continue 
                
                front_distance = self.make_filtered_front_distance()
                front_slowdown_distance = self.make_front_slowdown_distance()
                if front_distance < self.CRITICAL_STOP_DISTANCE_MM and i == total_points - 1:
                    self.stop_robot()
                    print("[SAFETY STOP] Obstacle detected near final waypoint. Robot stopped.")
                    return
                if front_distance < self.CRITICAL_STOP_DISTANCE_MM:
                    self.front_obstacle_counter += 1
                    if self.front_obstacle_counter >= self.OBSTACLE_TRIGGER_FRAMES:
                        self.stop_robot()
                        obstacle_cleared = True
                        yield_start = time.time()
                        while time.time() - yield_start < self.WAIT_DURATION_SECONDS:
                            if self.is_paused: break
                            time.sleep(0.1)
                            if self.make_filtered_front_distance() > self.CRITICAL_STOP_DISTANCE_MM + 100:
                                obstacle_cleared = True
                                break
                            obstacle_cleared = False
                        
                        if obstacle_cleared and not self.is_paused:
                            self.front_obstacle_counter = 0; waypoint_start_time = time.time(); continue
                        if not self.is_paused:
                            self.smart_dynamic_avoidance(None, None)
                            waypoint_start_time = time.time(); continue
                elif front_slowdown_distance < self.SLOWDOWN_DISTANCE_MM:
                    self.front_obstacle_counter = 0; base_linear_speed = self.speed_straight * 0.55
                else:
                    self.front_obstacle_counter = 0; base_linear_speed = self.speed_straight
                    
                if time.time() - waypoint_start_time > 10.0: 
                    i += 1
                    break
                if abs(error_yaw) <= 0.08: self.send_cmd(f"m {base_linear_speed} {base_linear_speed}")
                else:
                    Kp = 4.0 
                    steering_bias = error_yaw * Kp
                    max_bias = 1.5 if base_linear_speed > 4.0 else 0.8
                    if steering_bias > max_bias: steering_bias = max_bias
                    if steering_bias < -max_bias: steering_bias = -max_bias
                    self.send_cmd(f"m {round(base_linear_speed - steering_bias, 2)} {round(base_linear_speed + steering_bias, 2)}")
                time.sleep(0.05)
        self.stop_robot()

if __name__ == '__main__':
    if os.getuid() != 0:
        print("[FATAL ERROR] System requires root access. Please launch script using 'sudo'.")
        sys.exit(1)

    runner = OfflineRunner()
    
    if runner.wait_until_ready(timeout=5.0):
        try:
            print("\n===========================================")
            print(">>> Medical Robot Dispatch Center Ready <<<")
            print("===========================================")
            
            while True:
                with runner.lock: target_node = runner.next_destination
                if target_node is not None:
                    with runner.lock: runner.next_destination = None
                    
                    if target_node == runner.current_location:
                        print(f"\n[SYSTEM WARN] Already at destination: '{target_node}'. Request ignored.")
                        continue
                        
                    path_file = f'/home/loongson/qiansaicar/paotu_offline/paths/{runner.current_location}_to_{target_node}.json'
                    path_data, start_yaw = runner.load_path(path_file)
                    if not path_data:
                        print(f"[ERROR] Path file not found: {path_file}"); continue
                        
                    print(f"\n>>> [VOICE DISPATCH] Executing Mission: {runner.current_location} -> {target_node} ...")
                    runner.align_to_global_yaw(start_yaw)
                    with runner.lock: runner.left_acc = 0; runner.right_acc = 0
                    
                    runner.follow_path(path_data)
                    runner.current_location = target_node
                    
                    print(f"\n>>> [VOICE DISPATCH ARRIVAL] Arrived at destination: {target_node}.")
                    runner.trigger_lock()               
                    runner.set_light_hardware(runner.LIGHT_ON_VAL) 
                    runner.send_udp_cmd("OPEN_DOOR")
                    runner.send_udp_cmd("LIGHT_ON")
                time.sleep(0.1)
        except KeyboardInterrupt: pass
        finally: runner.running = False; runner.stop_robot()

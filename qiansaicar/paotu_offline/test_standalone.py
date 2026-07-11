import cv2
import threading
import time
import numpy as np
import math
from collections import deque
from flask import Flask, Response

app = Flask(__name__)

def clamp(value, lower, upper):
    return max(lower, min(upper, value))

def rotation_matrix_to_euler_deg(rotation_matrix):
    sy = math.sqrt(rotation_matrix[0, 0] ** 2 + rotation_matrix[1, 0] ** 2)
    singular = sy < 1e-6
    if not singular:
        roll = math.atan2(rotation_matrix[2, 1], rotation_matrix[2, 2])
        pitch = math.atan2(-rotation_matrix[2, 0], sy)
        yaw = math.atan2(rotation_matrix[1, 0], rotation_matrix[0, 0])
    else:
        roll = math.atan2(-rotation_matrix[1, 2], rotation_matrix[1, 1])
        pitch = math.atan2(-rotation_matrix[2, 0], sy)
        yaw = 0.0
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)

class SlidingAverage:
    def __init__(self, size=5):
        self.values = deque(maxlen=size)
    def update(self, value):
        self.values.append(float(value))
        return sum(self.values) / len(self.values)

class LowResVisionWidget(object):
    def __init__(self, src=0):
        self.capture = cv2.VideoCapture(src)
        
        # Hyper-optimized ultra-low footprint for Loongson board (320x200, 16:10 ratio)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 200)
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.status, self.frame = self.capture.read()
        
        # Guard configurations
        self.MARKER_SIZE = 0.10          
        self.TARGET_DISTANCE_M = 1.20   
        self.DISTANCE_DEADBAND_M = 0.12 
        self.CENTER_DEADBAND_M = 0.05   
        self.MAX_SPEED = 4.5            
        self.MIN_SPEED = 2.0            
        self.LINEAR_KP = 3.0            
        self.TURN_KP = 5.0              
        
        # Fall detection thresholds
        self.FALL_TILT_DEG = 60.0       
        self.FALL_LOW_Y_M = 0.35        
        self.FALL_HOLD_SECONDS = 2.0    
        
        # State machine variables
        self.fall_candidate_since = None
        self.is_fallen = False
        self.tracking_log = "SYSTEM READY"

        # Signal filters
        self.filters = {
            "x": SlidingAverage(5),
            "y": SlidingAverage(5),
            "z": SlidingAverage(5),
            "tilt": SlidingAverage(5),
        }

        # Camera intrinsic matrix downscaled by exactly 0.5 to match 320x200 mapping
        self.camera_matrix = np.array([
            [173.24650,   0.00000, 150.88180],
            [  0.00000, 173.20680,  89.55104],
            [  0.00000,   0.00000,   1.00000]
        ], dtype=np.float32)
        
        self.dist_coeffs = np.array(
            [-0.320893, 0.092733, 0.000596, 0.000877, 0.000000], 
            dtype=np.float32
        )
        
        # OpenCV version adaptability block
        self.legacy_mode = False
        try:
            aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            aruco_params = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
            print("[INIT] Modern OpenCV ArUco detector active in 320x200 Mode.")
        except AttributeError:
            self.legacy_mode = True
            try:
                self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            except AttributeError:
                self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            print("[INIT] Legacy OpenCV ArUco API mapped in 320x200 Mode.")

        self.thread = threading.Thread(target=self.update, args=())
        self.thread.daemon = True
        self.thread.start()

    def update(self):
        while True:
            if self.capture.isOpened():
                self.status, self.frame = self.capture.read()
            time.sleep(0.01)

    def process_vision_logic(self, corners, ids, display_frame):
        target_idx = 0 
        
        # 3D Pose Estimation compatibility layer (Robust version)
        try:
            pose_res = cv2.aruco.estimatePoseSingleMarkers(
                [corners[target_idx]], self.MARKER_SIZE, self.camera_matrix, self.dist_coeffs
            )
            # Automatically detect whether the current OpenCV version returns 2 or 3 arguments
            if len(pose_res) == 3:
                rvecs, tvecs, _ = pose_res
            else:
                rvecs, tvecs = pose_res
                
            rvec = rvecs[0][0] if rvecs.ndim == 3 else rvecs[0]
            tvec = tvecs[0][0] if tvecs.ndim == 3 else tvecs[0]
        except AttributeError:
            s = self.MARKER_SIZE / 2.0
            obj_pts = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)
            _, rvec, tvec = cv2.solvePnP(obj_pts, corners[target_idx][0], self.camera_matrix, self.dist_coeffs)

        # Calculate marker tilt angle via normal vector projection
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        normal_vector = rotation_matrix[:, 2]
        raw_tilt = math.degrees(math.asin(clamp(abs(float(normal_vector[1])), 0.0, 1.0)))

        # Feed smoothing filters
        pose = {
            "id": int(ids.flatten()[target_idx]),
            "x": self.filters["x"].update(tvec[0]),
            "y": self.filters["y"].update(tvec[1]),
            "z": self.filters["z"].update(tvec[2]),
            "tilt": self.filters["tilt"].update(raw_tilt)
        }

        # Overlay visual 3D elements
        cv2.aruco.drawDetectedMarkers(display_frame, corners, ids)
        try:
            cv2.drawFrameAxes(display_frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.MARKER_SIZE * 0.5)
        except AttributeError:
            cv2.aruco.drawAxis(display_frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.MARKER_SIZE * 0.5)

        # Fall Detection State Machine logic
        is_low = pose["y"] > self.FALL_LOW_Y_M
        is_tilted = pose["tilt"] > self.FALL_TILT_DEG
        now = time.time()

        if is_tilted and is_low:
            if self.fall_candidate_since is None:
                self.fall_candidate_since = now
            if (now - self.fall_candidate_since) >= self.FALL_HOLD_SECONDS:
                if not self.is_fallen:
                    self.is_fallen = True
                    print(f"[FALL ALERT] Confirmed fall state for Target ID: {pose['id']}")
                self.tracking_log = f"CRITICAL: FALLEN (Tilt:{pose['tilt']:.1f}deg)"
                return
        else:
            self.fall_candidate_since = None
            if self.is_fallen and pose["tilt"] < 30.0:
                self.is_fallen = False
                print("[SYSTEM] Target cleared fall warning flag.")

        # Kinematic Velocity Calculation via proportional loops
        if not self.is_fallen:
            distance_error = pose["z"] - self.TARGET_DISTANCE_M
            lateral_error = pose["x"]

            if abs(distance_error) < self.DISTANCE_DEADBAND_M:
                linear = 0.0
            else:
                linear = clamp(distance_error * self.LINEAR_KP, -self.MAX_SPEED, self.MAX_SPEED)
                if 0 < abs(linear) < self.MIN_SPEED:
                    linear = math.copysign(self.MIN_SPEED, linear)

            if abs(lateral_error) < self.CENTER_DEADBAND_M:
                turn = 0.0
            else:
                turn = clamp(lateral_error * self.TURN_KP, -2.0, 2.0)

            left_wheel = clamp(linear + turn, -self.MAX_SPEED, self.MAX_SPEED)
            right_wheel = clamp(linear - turn, -self.MAX_SPEED, self.MAX_SPEED)
            
            self.tracking_log = f"ID:{pose['id']} | Z:{pose['z']:.2f}m T:{pose['tilt']:.1f}deg | CMD: m {left_wheel:.1f} {right_wheel:.1f}"
            print(f"[LOW-RES EXEC] {self.tracking_log}")

    def get_frame(self):
        if self.frame is None:
            return b''

        display_frame = self.frame.copy()
        gray_frame = cv2.cvtColor(display_frame, cv2.COLOR_BGR2GRAY)
        
        if not self.legacy_mode:
            corners, ids, _ = self.detector.detectMarkers(gray_frame)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray_frame, self.aruco_dict, parameters=self.aruco_params)
            
        if ids is not None:
            self.process_vision_logic(corners, ids, display_frame)
        else:
            self.fall_candidate_since = None
            if not self.is_fallen:
                self.tracking_log = "TARGET SEARCHING..."

        # Overlay operational stats on matrix frame (font size scaled for 320x200 canvas)
        text_color = (0, 0, 255) if self.is_fallen else (0, 255, 0)
        cv2.putText(display_frame, self.tracking_log, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.35, text_color, 1)

        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 50]
        ret, buffer = cv2.imencode('.jpg', display_frame, encode_param)
        return buffer.tobytes()

video_stream_widget = LowResVisionWidget(0)

def gen_frames():
    while True:
        frame_bytes = video_stream_widget.get_frame()
        if not frame_bytes:
            time.sleep(0.01)
            continue
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')

@app.route('/')
def video_feed():
    return Response(gen_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__ == '__main__':
    print("Ultra-Low Resource Vision Server Listening on Port 5000...")
    app.run(host='0.0.0.0', port=5000, threaded=True)
import cv2
import time
import numpy as np
import math
from collections import deque

def clamp(value, lower, upper):
    return max(lower, min(upper, value))

class SlidingAverage:
    def __init__(self, size=5):
        self.values = deque(maxlen=size)
    def update(self, value):
        self.values.append(float(value))
        return sum(self.values) / len(self.values)

# Target kinematics and tracking controller metrics
MARKER_SIZE = 0.10          
TARGET_DISTANCE_M = 1.20   
DISTANCE_DEADBAND_M = 0.12 
CENTER_DEADBAND_M = 0.05   
MAX_SPEED = 4.5            
MIN_SPEED = 2.0            
LINEAR_KP = 3.0            
TURN_KP = 5.0              

# Static TF: Distance offset from camera lens to the robot center axis (meters)
CAMERA_TO_CENTER_OFFSET_Z = 0.12  

# Fall-down trajectory validation limits
FALL_TILT_DEG = 60.0       
FALL_LOW_Y_M = 0.35        
FALL_HOLD_SECONDS = 2.0    

# Internal state registers
fall_candidate_since = None
is_fallen = False

# Signal tracking filters
filters = {
    "x": SlidingAverage(5),
    "y": SlidingAverage(5),
    "z": SlidingAverage(5),
    "tilt": SlidingAverage(5),
}

# New hardcoded 640x480 calibration matrix from your fresh ROS2 results
camera_matrix = np.array([
    [691.28914,   0.00000, 302.12653],  
    [  0.00000, 690.65112, 207.48729],  
    [  0.00000,   0.00000,   1.00000]   
], dtype=np.float32)

dist_coeffs = np.array(
    [-0.354230, 0.162404, 0.000080, -0.000033, 0.000000],  
    dtype=np.float32
)

# Open direct video pipe at native 640x480 to preserve wide field of view
capture = cv2.VideoCapture(0)
capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)

# Cross-distribution compatibility routers with heavy performance optimizations
legacy_mode = False
try:
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    aruco_params = cv2.aruco.DetectorParameters()
    aruco_params.adaptiveThreshWinSizeStep = 15
    aruco_params.minMarkerPerimeterRate = 0.08
    detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
    print("[SUCCESS] Headless Core Connected.")
except AttributeError:
    legacy_mode = True
    try:
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    except AttributeError:
        aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    aruco_params = cv2.aruco.DetectorParameters_create()
    aruco_params.adaptiveThreshWinSizeStep = 15
    aruco_params.minMarkerPerimeterRate = 0.08
    print("[SUCCESS] Headless Legacy Wrapper Linked.")

print("Execution Engine Active. Control cadence locked strictly at 10Hz (100ms cycle)...")
loop_interval = 0.10

while True:
    start_time = time.time()
    if capture.isOpened():
        status, frame = capture.read()
        if status and frame is not None:
            # Memory-only lightweight downsampling layer for ultra-low computational payload
            small_img = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_NEAREST)
            gray_frame = cv2.cvtColor(small_img, cv2.COLOR_BGR2GRAY)
            
            if not legacy_mode:
                corners, ids, _ = detector.detectMarkers(gray_frame)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(gray_frame, aruco_dict, parameters=aruco_params)
                
            if ids is not None:
                # Project scaled coordinates back to full calibrated 640x480 workspace
                scaled_corners = [c * 2.0 for c in corners]
                target_idx = 0
                
                try:
                    pose_res = cv2.aruco.estimatePoseSingleMarkers(
                        [scaled_corners[target_idx]], MARKER_SIZE, camera_matrix, dist_coeffs
                    )
                    if len(pose_res) == 3:
                        rvecs, tvecs, _ = pose_res
                    else:
                        rvecs, tvecs = pose_res
                    rvec = rvecs[0][0] if rvecs.ndim == 3 else rvecs[0]
                    tvec = tvecs[0][0] if tvecs.ndim == 3 else tvecs[0]
                except AttributeError:
                    s = MARKER_SIZE / 2.0
                    obj_pts = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float32)
                    _, rvec, tvec = cv2.solvePnP(obj_pts, scaled_corners[target_idx][0], camera_matrix, dist_coeffs)
                    rvec = np.squeeze(rvec)
                    tvec = np.squeeze(tvec)

                rotation_matrix, _ = cv2.Rodrigues(rvec)
                normal_vector = rotation_matrix[:, 2]
                raw_tilt = math.degrees(math.asin(clamp(abs(float(normal_vector[1])), 0.0, 1.0)))

                pose = {
                    "id": int(ids.flatten()[target_idx]),
                    "x": filters["x"].update(tvec[0]),
                    "y": filters["y"].update(tvec[1]),
                    "z": filters["z"].update(tvec[2]),
                    "tilt": filters["tilt"].update(raw_tilt)
                }

                is_low = pose["y"] > FALL_LOW_Y_M
                is_tilted = pose["tilt"] > FALL_TILT_DEG
                now = time.time()

                if is_tilted and is_low:
                    if fall_candidate_since is None:
                        fall_candidate_since = now
                    if (now - fall_candidate_since) >= FALL_HOLD_SECONDS:
                        if not is_fallen:
                            is_fallen = True
                            print(f"[CRITICAL] Posture collapse confirmed! Target ID: {pose['id']}")
                        print(f"[EMBEDDED CMD] CRITICAL: FALLEN (Tilt:{pose['tilt']:.1f}deg)")
                else:
                    fall_candidate_since = None
                    if is_fallen and pose["tilt"] < 30.0:
                        is_fallen = False
                        print("[SYSTEM] Normal posture recovered.")

                if not is_fallen:
                    real_distance_to_center = pose["z"] + CAMERA_TO_CENTER_OFFSET_Z
                    distance_error = real_distance_to_center - TARGET_DISTANCE_M
                    lateral_error = pose["x"]

                    if abs(distance_error) < DISTANCE_DEADBAND_M:
                        linear = 0.0
                    else:
                        linear = clamp(distance_error * LINEAR_KP, -MAX_SPEED, MAX_SPEED)
                        if 0 < abs(linear) < MIN_SPEED:
                            linear = math.copysign(MIN_SPEED, linear)

                    if abs(lateral_error) < CENTER_DEADBAND_M:
                        turn = 0.0
                    else:
                        turn = clamp(lateral_error * TURN_KP, -2.0, 2.0)

                    left_wheel = clamp(linear + turn, -MAX_SPEED, MAX_SPEED)
                    right_wheel = clamp(linear - turn, -MAX_SPEED, MAX_SPEED)
                    
                    print(f"[EMBEDDED CMD] ID:{pose['id']} | CenterDist:{real_distance_to_center:.2f}m | CMD: m {left_wheel:.1f} {right_wheel:.1f}")
            else:
                fall_candidate_since = None
                if not is_fallen:
                    print("[EMBEDDED CMD] TARGET ACQUISITION LOST...")
                    
    # Maintain strict 10Hz scheduling rhythm to let the processor cool down completely
    elapsed = time.time() - start_time
    sleep_time = max(0.005, loop_interval - elapsed)
    time.sleep(sleep_time)
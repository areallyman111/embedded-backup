import argparse
import json
import math
import os
import subprocess
import time

import cv2
import cv2.aruco as aruco
import numpy as np


def load_config(path):
    with open(path, "r") as f:
        cfg = json.load(f)

    base_dir = os.path.dirname(os.path.abspath(path))
    for key in ("event_log_path", "snapshot_dir", "alarm_wav_path"):
        value = cfg.get(key)
        if value and not os.path.isabs(value):
            cfg[key] = os.path.join(base_dir, value)
    return cfg


def get_aruco_dictionary(name):
    dict_id = getattr(aruco, name)
    if hasattr(aruco, "getPredefinedDictionary"):
        return aruco.getPredefinedDictionary(dict_id)
    return aruco.Dictionary_get(dict_id)


def create_detector(dictionary):
    try:
        params = aruco.DetectorParameters()
        params.adaptiveThreshWinSizeStep = 15
        params.minMarkerPerimeterRate = 0.06
        return aruco.ArucoDetector(dictionary, params), params
    except AttributeError:
        params = aruco.DetectorParameters_create()
        params.adaptiveThreshWinSizeStep = 15
        params.minMarkerPerimeterRate = 0.06
        return None, params


def detect_markers(gray, dictionary, detector, params):
    if detector is not None:
        return detector.detectMarkers(gray)
    return aruco.detectMarkers(gray, dictionary, parameters=params)


def rotation_vector_to_euler_deg(rvec):
    rot_mat, _ = cv2.Rodrigues(rvec)
    sy = math.sqrt(rot_mat[0, 0] * rot_mat[0, 0] + rot_mat[1, 0] * rot_mat[1, 0])
    singular = sy < 1e-6

    if not singular:
        roll = math.atan2(rot_mat[2, 1], rot_mat[2, 2])
        pitch = math.atan2(-rot_mat[2, 0], sy)
        yaw = math.atan2(rot_mat[1, 0], rot_mat[0, 0])
    else:
        roll = math.atan2(-rot_mat[1, 2], rot_mat[1, 1])
        pitch = math.atan2(-rot_mat[2, 0], sy)
        yaw = 0.0

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def compute_marker_metrics(rvec, tvec, cfg):
    roll_deg, pitch_deg, yaw_deg = rotation_vector_to_euler_deg(rvec)
    tilt_deg = max(abs(roll_deg), abs(pitch_deg))

    tvec = np.asarray(tvec).reshape(3)
    x_m = float(tvec[0])
    y_down_m = float(tvec[1])
    z_forward_m = float(tvec[2])

    camera_height_m = cfg.get("camera_height_m")
    if camera_height_m is None:
        height_from_floor_m = None
        is_low = y_down_m >= float(cfg.get("low_camera_y_threshold_m", 0.20))
    else:
        height_from_floor_m = float(camera_height_m) - y_down_m
        is_low = height_from_floor_m <= float(cfg.get("low_height_threshold_m", 0.28))

    return {
        "roll_deg": roll_deg,
        "pitch_deg": pitch_deg,
        "yaw_deg": yaw_deg,
        "tilt_deg": tilt_deg,
        "x_m": x_m,
        "y_down_m": y_down_m,
        "z_forward_m": z_forward_m,
        "height_from_floor_m": height_from_floor_m,
        "is_low": is_low
    }


class FallState:
    def __init__(self, hold_seconds, cooldown_seconds):
        self.hold_seconds = hold_seconds
        self.cooldown_seconds = cooldown_seconds
        self.candidate_since = {}
        self.last_alert = {}

    def update(self, marker_id, condition, now):
        if not condition:
            self.candidate_since.pop(marker_id, None)
            return False

        if marker_id not in self.candidate_since:
            self.candidate_since[marker_id] = now
            return False

        held = now - self.candidate_since[marker_id]
        last = self.last_alert.get(marker_id, 0.0)
        if held >= self.hold_seconds and now - last >= self.cooldown_seconds:
            self.last_alert[marker_id] = now
            return True
        return False


class FallDetector:
    def __init__(self, cfg):
        self.cfg = cfg
        self.marker_ids = set(int(x) for x in cfg.get("fall_marker_ids", []))
        self.marker_size_m = float(cfg.get("marker_size_m", 0.10))
        self.tilt_threshold_deg = float(cfg.get("tilt_threshold_deg", 60.0))
        self.camera_matrix = np.array(cfg["camera_matrix"], dtype=np.float32)
        self.dist_coeffs = np.array(cfg["dist_coeffs"], dtype=np.float32)
        self.dictionary = get_aruco_dictionary(cfg.get("aruco_dictionary", "DICT_4X4_50"))
        self.detector, self.params = create_detector(self.dictionary)
        self.state = FallState(
            float(cfg.get("fall_hold_seconds", 2.0)),
            float(cfg.get("alert_cooldown_seconds", 5.0))
        )

        snapshot_dir = cfg.get("snapshot_dir")
        if snapshot_dir:
            os.makedirs(snapshot_dir, exist_ok=True)

    def process_frame(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detect_markers(gray, self.dictionary, self.detector, self.params)
        results = []

        if ids is None or len(ids) == 0:
            return results, corners, ids

        selected_corners = []
        selected_ids = []
        for i, raw_id in enumerate(ids.flatten()):
            marker_id = int(raw_id)
            if self.marker_ids and marker_id not in self.marker_ids:
                continue
            selected_corners.append(corners[i])
            selected_ids.append(marker_id)

        if not selected_corners:
            return results, corners, ids

        rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(
            selected_corners,
            self.marker_size_m,
            self.camera_matrix,
            self.dist_coeffs
        )

        now = time.time()
        for i, marker_id in enumerate(selected_ids):
            metrics = compute_marker_metrics(rvecs[i], tvecs[i], self.cfg)
            tilt_ok = metrics["tilt_deg"] >= self.tilt_threshold_deg
            condition = tilt_ok and metrics["is_low"]
            alert = self.state.update(marker_id, condition, now)
            results.append({
                "marker_id": marker_id,
                "condition": condition,
                "alert": alert,
                "metrics": metrics,
                "rvec": rvecs[i],
                "tvec": tvecs[i]
            })

        return results, corners, ids

    def handle_alert(self, frame, result):
        marker_id = result["marker_id"]
        metrics = result["metrics"]
        event = {
            "timestamp": time.time(),
            "marker_id": marker_id,
            "tilt_deg": round(metrics["tilt_deg"], 2),
            "roll_deg": round(metrics["roll_deg"], 2),
            "pitch_deg": round(metrics["pitch_deg"], 2),
            "y_down_m": round(metrics["y_down_m"], 3),
            "z_forward_m": round(metrics["z_forward_m"], 3),
            "height_from_floor_m": (
                None if metrics["height_from_floor_m"] is None
                else round(metrics["height_from_floor_m"], 3)
            )
        }

        print(
            "[FALL ALERT] "
            f"id={marker_id} tilt={event['tilt_deg']:.1f}deg "
            f"height={event['height_from_floor_m']}m "
            f"y_down={event['y_down_m']:.3f}m"
        )

        log_path = self.cfg.get("event_log_path")
        if log_path:
            with open(log_path, "a") as f:
                f.write(json.dumps(event) + "\n")

        snapshot_dir = self.cfg.get("snapshot_dir")
        if snapshot_dir:
            file_name = f"fall_id_{marker_id}_{int(event['timestamp'])}.jpg"
            cv2.imwrite(os.path.join(snapshot_dir, file_name), frame)

        wav_path = self.cfg.get("alarm_wav_path")
        if wav_path and os.path.exists(wav_path):
            try:
                subprocess.Popen(
                    ["aplay", wav_path],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL
                )
            except Exception as exc:
                print(f"[AUDIO WARN] Failed to play alarm audio: {exc}")


def draw_overlay(frame, corners, ids, results, camera_matrix, dist_coeffs):
    if ids is not None and len(ids) > 0:
        aruco.drawDetectedMarkers(frame, corners, ids)

    y = 28
    for result in results:
        marker_id = result["marker_id"]
        metrics = result["metrics"]
        status = "FALL" if result["condition"] else "OK"
        color = (0, 0, 255) if result["condition"] else (0, 255, 0)
        height = metrics["height_from_floor_m"]
        height_text = "n/a" if height is None else f"{height:.2f}m"
        text = (
            f"ID {marker_id} {status} "
            f"tilt={metrics['tilt_deg']:.1f} "
            f"h={height_text} "
            f"y={metrics['y_down_m']:.2f}"
        )
        cv2.putText(frame, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
        y += 24

        try:
            aruco.drawAxis(
                frame,
                camera_matrix,
                dist_coeffs,
                result["rvec"],
                result["tvec"],
                0.06
            )
        except AttributeError:
            try:
                cv2.drawFrameAxes(
                    frame,
                    camera_matrix,
                    dist_coeffs,
                    result["rvec"],
                    result["tvec"],
                    0.06
                )
            except Exception:
                pass


def run(config_path, show=False):
    cfg = load_config(config_path)
    detector = FallDetector(cfg)

    cap = cv2.VideoCapture(int(cfg.get("camera_index", 0)))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cfg.get("frame_width", 640)))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cfg.get("frame_height", 480)))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    if not cap.isOpened():
        raise RuntimeError("Camera open failed.")

    frame_count = 0
    process_every = max(1, int(cfg.get("process_every_n_frames", 2)))
    pose_print_interval = float(cfg.get("pose_print_interval_seconds", 0.0))
    last_pose_print_time = 0.0
    print("[INFO] ArUco fall detector started.")
    print("[INFO] Press Ctrl+C to stop.")

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.02)
                continue

            frame_count += 1
            if frame_count % process_every != 0:
                continue

            results, corners, ids = detector.process_frame(frame)
            now = time.time()
            should_print_pose = pose_print_interval > 0.0 and now - last_pose_print_time >= pose_print_interval
            if should_print_pose:
                last_pose_print_time = now

            for result in results:
                metrics = result["metrics"]
                if should_print_pose:
                    print(
                        f"[POSE] id={result['marker_id']} "
                        f"tilt={metrics['tilt_deg']:.1f} "
                        f"roll={metrics['roll_deg']:.1f} "
                        f"pitch={metrics['pitch_deg']:.1f} "
                        f"height={metrics['height_from_floor_m']} "
                        f"y_down={metrics['y_down_m']:.3f} "
                        f"fall_candidate={result['condition']}"
                    )
                if result["alert"]:
                    detector.handle_alert(frame, result)

            if show:
                draw_overlay(frame, corners, ids, results, detector.camera_matrix, detector.dist_coeffs)
                cv2.imshow("fall_detector", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        if show:
            cv2.destroyAllWindows()
        print("[INFO] ArUco fall detector stopped.")


def main():
    parser = argparse.ArgumentParser(description="ArUco 3D pose fall detector.")
    parser.add_argument("--config", default="config.json", help="Path to config JSON.")
    parser.add_argument("--show", action="store_true", help="Show OpenCV preview window.")
    args = parser.parse_args()
    config_path = args.config
    if not os.path.exists(config_path):
        local_config = os.path.join(os.path.dirname(os.path.abspath(__file__)), config_path)
        if os.path.exists(local_config):
            config_path = local_config
    run(config_path, show=args.show)


if __name__ == "__main__":
    main()

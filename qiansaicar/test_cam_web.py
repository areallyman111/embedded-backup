import cv2
import threading
import time
import sys
from flask import Flask, Response

app = Flask(__name__)

class VideoStreamWidget(object):
    def __init__(self, src=0):
        self.src = src
        self.lock = threading.Lock()
        self.capture = cv2.VideoCapture(src)
        
        # Set default startup resolution
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.status, self.frame = self.capture.read()
        
        # Read back what the hardware actually compromised to at boot
        self.actual_w = int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.actual_h = int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        
        self.running = True
        self.thread = threading.Thread(target=self.update, args=())
        self.thread.daemon = True
        self.thread.start()

    def update(self):
        while self.running:
            if self.capture.isOpened():
                with self.lock:
                    status, frame = self.capture.read()
                    if status and frame is not None:
                        self.status = status
                        self.frame = frame
            time.sleep(0.03)

    def get_frame(self):
        with self.lock:
            if self.frame is None:
                return b''
            display_frame = self.frame.copy()
            current_w = self.actual_w
            current_h = self.actual_h

        # Burn actual hardware operational resolution metrics onto the matrix canvas
        info_text = f"ACTUAL HW RES: {current_w}x{current_h}"
        cv2.putText(display_frame, info_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        
        encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 60]
        ret, buffer = cv2.imencode('.jpg', display_frame, encode_param)
        return buffer.tobytes()

    def change_resolution(self, w, h):
        with self.lock:
            print(f"\n[RECONFIG] Releasing current pipe to target spec: {w}x{h}...")
            self.capture.release()
            time.sleep(0.4)  # Cool down interval to clear V4L2 kernel buffers safely
            
            # Reopen device stream channel to force driver topology refresh
            self.capture = cv2.VideoCapture(self.src)
            self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, w)
            self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            
            # Query absolute hardware fallback realities
            self.actual_w = int(self.capture.get(cv2.CAP_PROP_FRAME_WIDTH))
            self.actual_h = int(self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"[SUCCESS] Hardware channel link re-established.")
            print(f"[REALITY Check] Requested: {w}x{h} -> Operational: {self.actual_w}x{self.actual_h}\n")

video_stream_widget = VideoStreamWidget(0)

def gen_frames():
    while True:
        frame_bytes = video_stream_widget.get_frame()
        if not frame_bytes:
            time.sleep(0.03)
            continue
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n' + frame_bytes + b'\r\n')

def terminal_input_loop(widget):
    # Wait for Flask boot printouts to clear the screen real estate
    time.sleep(1.5)
    print("\n" + "="*70)
    print(" ???  LIVE HARDWARE RESOLUTION INTERACTIVE TESTER")
    print(" Type target WIDTH and HEIGHT separated by space, then press Enter.")
    print(" Common standard targets to try:")
    print("   -> 1280 800  (Your native full wide-angle template)")
    print("   -> 800 600   (Intermediate legacy grid format)")
    print("   -> 640 480   (Standard VGA format)")
    print("   -> 320 240   (Ultralight low resolution format)")
    print("="*70 + "\n")
    
    while True:
        try:
            sys.stdout.write("Enter Target [Width Height]: ")
            sys.stdout.flush()
            line = sys.stdin.readline().strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) == 2:
                target_w = int(parts[0])
                target_h = int(parts[1])
                widget.change_resolution(target_w, target_h)
            else:
                print("[WARN] Parsing failed. Please input via format: 'Width Height' (e.g., 640 480)")
        except Exception as e:
            print(f"[FATAL] Input engine tracking runtime fault: {e}")

@app.route('/')
def video_feed():
    return Response(gen_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

if __name__ == '__main__':
    # Launch interactive CLI listener inside independent thread container
    input_thread = threading.Thread(target=terminal_input_loop, args=(video_stream_widget,))
    input_thread.daemon = True
    input_thread.start()
    
    # Run server
    app.run(host='0.0.0.0', port=5000, threaded=True)
import os
import subprocess
import time

# 1. Path configuration for fixed perfect 48000Hz production assets
AUDIO_DIR = "/home/loongson/qiansaicar/yinpin"

# 2. Command mapping matched tightly with fixed 48k output production files
VOICE_MAP = {
    "wozai": "fixed_wozai.wav",
    "ack_surgery": "fixed_ack_surgery.wav",
    "ack_speed_up": "fixed_ack_speed_up.wav",
    "ack_speed_down": "fixed_ack_speed_down.wav",
    "ack_pharmacy": "fixed_ack_pharmacy.wav",
    "ack_pause": "fixed_ack_pause.wav",
    "ack_patient6": "fixed_ack_patient6.wav",
    "ack_patient5": "fixed_ack_patient5.wav",
    "ack_open_door": "fixed_ack_open_door.wav",
    "ack_light_on": "fixed_ack_light_on.wav",
    "ack_light_off": "fixed_ack_light_off.wav",
    "ack_inpatient": "fixed_ack_inpatient.wav",
    "ack_gate": "fixed_ack_gate.wav",
    "ack_emergency": "fixed_ack_emergency.wav"
}

def play_voice(command):
    if command not in VOICE_MAP:
        print(f"[AUDIO WARN] Unknown command index string passed: '{command}'")
        return False
        
    file_name = VOICE_MAP[command]
    file_path = os.path.join(AUDIO_DIR, file_name)
    
    if not os.path.exists(file_path):
        print(f"[AUDIO ERROR] Target file system path not found: {file_path}")
        return False
        
    print(f"[AUDIO] Trigger: {command} -> Executing 48000Hz asset: {file_name}")
    
    try:
        # standard aplay runs asynchronously in background via Popen to prevent main lockups
        subprocess.Popen(
            ["aplay", file_path],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )
        return True
    except Exception as e:
        print(f"[AUDIO ERROR] Background standard aplay driver execution failed: {e}")
        return False

# ==========================================
#                Standalone Test
# ==========================================
if __name__ == "__main__":
    print("====================================")
    print("    Production Voice System Active   ")
    print("====================================")
    
    # Test playing the newly mapped surgery acknowledgment audio
    print("[TEST] Triggering async acknowledgment play spike...")
    play_voice("ack_surgery")
    
    # Verify non-blocking background thread tracking behavior
    for i in range(4):
        print(f"[Main Process] Multi-tasking running smoothly alongside audio... {i+1}")
        time.sleep(1.0)
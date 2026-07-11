import wave
import struct
import os

# 1. Path configuration
AUDIO_DIR = "/home/loongson/qiansaicar/yinpin"
TARGET_RATE = 48000

# 2. Updated Batch conversion dictionary mapped from your screenshot files
FILES_TO_CONVERT = {
    "wozai.wav": "fixed_wozai.wav",
    "ack_surgery.wav": "fixed_ack_surgery.wav",
    "ack_speed_up.wav": "fixed_ack_speed_up.wav",
    "ack_speed_down.wav": "fixed_ack_speed_down.wav",
    "ack_pharmacy.wav": "fixed_ack_pharmacy.wav",
    "ack_pause.wav": "fixed_ack_pause.wav",
    "ack_patient6.wav": "fixed_ack_patient6.wav",
    "ack_patient5.wav": "fixed_ack_patient5.wav",
    "ack_open_door.wav": "fixed_ack_open_door.wav",
    "ack_light_on.wav": "fixed_ack_light_on.wav",
    "ack_light_off.wav": "fixed_ack_light_off.wav",
    "ack_inpatient.wav": "fixed_ack_inpatient.wav",
    "ack_gate.wav": "fixed_ack_gate.wav",
    "ack_emergency.wav": "fixed_ack_emergency.wav"
}

def resample_file(src_name, dst_name):
    src_path = os.path.join(AUDIO_DIR, src_name)
    dst_path = os.path.join(AUDIO_DIR, dst_name)
    
    if not os.path.exists(src_path):
        print(f"[CONVERT WARN] Source file not found, skipping: {src_name}")
        return False
        
    print(f"[CONVERT] Processing: {src_name} -> {dst_name}")
    
    # Read source configuration and raw binary frame payload
    with wave.open(src_path, 'rb') as src:
        n_channels = src.getnchannels()
        sampwidth = src.getsampwidth()
        in_rate = src.getframerate()
        n_frames = src.getnframes()
        raw_data = src.readframes(n_frames)
        
    if sampwidth != 2:
        print(f"[CONVERT ERROR] Only 16-bit WAV bit-depth is supported: {src_name}")
        return False
        
    # Unpack raw binary stream to PCM integers
    total_samples = n_frames * n_channels
    samples = list(struct.unpack(f"<{total_samples}h", raw_data))
    
    # Stereo to Mono downmixing if multichannel structure is present
    if n_channels == 2:
        mono_samples = []
        for i in range(0, len(samples), 2):
            avg = (samples[i] + samples[i+1]) // 2
            mono_samples.append(avg)
        samples = mono_samples
        n_channels = 1
        
    # Linear interpolation resampling execution block targeting 48000Hz 
    duration = n_frames / float(in_rate)
    out_frames = int(duration * TARGET_RATE)
    out_samples = []
    
    for i in range(out_frames):
        in_idx_float = i * (in_rate / float(TARGET_RATE))
        idx_low = int(in_idx_float)
        if idx_low >= len(samples):
            idx_low = len(samples) - 1
        idx_high = idx_low + 1
        if idx_high >= len(samples):
            idx_high = len(samples) - 1
            
        weight = in_idx_float - idx_low
        interpolated_val = (1.0 - weight) * samples[idx_low] + weight * samples[idx_high]
        out_samples.append(int(interpolated_val))
        
    # Pack PCM array back into raw binary frames
    out_data = struct.pack(f"<{len(out_samples)}h", *out_samples)
    
    # Export and write output target wave file
    with wave.open(dst_path, 'wb') as dst:
        dst.setnchannels(1)
        dst.setsampwidth(2)
        dst.setframerate(TARGET_RATE)
        dst.writeframes(out_data)
        
    print(f"[CONVERT SUCCESS] Saved resampled asset: {dst_name}")
    return True

if __name__ == "__main__":
    print("====================================")
    print("    Batch Audio Converter Startup   ")
    print("====================================")
    
    success_count = 0
    for src_file, dst_file in FILES_TO_CONVERT.items():
        if resample_file(src_file, dst_file):
            success_count += 1
            
    print(f"\n[FINISHED] Successfully converted {success_count} files to 48000Hz.")
    print("====================================")
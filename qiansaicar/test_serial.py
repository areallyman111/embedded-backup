import serial
import time

# Configuration
SERIAL_PORT = '/dev/ttyS1'
BAUDRATE = 115200

def start_monitoring():
    try:
        ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.5)
        print(f"Monitoring {SERIAL_PORT}... Waiting for 's' (Speed) and 'i' (IMU) data.")
    except Exception as e:
        print(f"Serial Open Error: {e}")
        return

    try:
        while True:
            if ser.in_waiting > 0:
                raw_line = ser.readline()
                
                try:
                    text_line = raw_line.decode('utf-8').strip()
                    
                    if not text_line:
                        continue
                        
                    parts = text_line.split()
                    
                    # 1. Parse IMU Attitude
                    if parts[0] == 'i' and len(parts) == 4:
                        pitch = float(parts[1])
                        roll = float(parts[2])
                        yaw = float(parts[3])
                        print(f"[IMU] Pitch: {pitch:>7.2f} | Roll: {roll:>7.2f} | Yaw: {yaw:>7.2f}")

                    # 2. Parse Motor Speed
                    elif parts[0] == 's' and len(parts) == 3:
                        speed_left = int(parts[1])
                        speed_right = int(parts[2])
                        print(f"[SPEED] Left: {speed_left:>5} | Right: {speed_right:>5}")
                        
                    else:
                        print(f"[UNKNOWN DATA]: {text_line}")

                except UnicodeDecodeError:
                    pass
                except ValueError:
                    pass
            
            time.sleep(0.001)
            
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        ser.close()

if __name__ == '__main__':
    start_monitoring()
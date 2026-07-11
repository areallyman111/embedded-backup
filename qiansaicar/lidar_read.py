# -*- coding: utf-8 -*-
import serial
import struct

# --- Configuration ---
# LD19 uses 230400 baud rate
SERIAL_PORT = '/dev/ttyS2'
BAUD_RATE = 230400

def main():
    try:
        # Initialize serial port
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        print("Starting LiDAR local view on " + SERIAL_PORT)
        print("Press Ctrl+C to stop")

        while True:
            # 1. Look for the header 0x54
            if ser.read() == b'\x54':
                # 2. Read the rest of the 46 bytes (Total 47 bytes)
                data = ser.read(46)
                if len(data) < 46:
                    continue
                
                # 3. Parse Speed (Degrees per second)
                # data[1:3] -> LSB, MSB
                speed = struct.unpack('<H', data[1:3])[0]
                
                # 4. Parse Start Angle (0.01 degree units)
                # data[3:5] -> LSB, MSB
                start_angle = struct.unpack('<H', data[3:5])[0] / 100.0
                
                # 5. Parse 12 data points (Each point is 3 bytes: Dist_L, Dist_H, Intensity)
                # We calculate the average distance of these 12 points for display
                total_dist = 0
                valid_points = 0
                
                for i in range(12):
                    offset = 5 + (i * 3)
                    # Distance in mm (data[offset:offset+2])
                    dist = struct.unpack('<H', data[offset:offset+2])[0]
                    intensity = data[offset+2]
                    
                    if dist > 0:
                        total_dist += dist
                        valid_points += 1
                
                avg_dist = total_dist / valid_points if valid_points > 0 else 0
                
                # 6. Print Info to Terminal
                print("Speed: {:d} deg/s | Start Angle: {:6.2f} deg | Avg Dist: {:4.0f} mm".format(
                    speed, start_angle, avg_dist))

    except Exception as e:
        print("Error: " + str(e))
    finally:
        if 'ser' in locals():
            ser.close()
        print("Serial port closed.")

if __name__ == '__main__':
    main()
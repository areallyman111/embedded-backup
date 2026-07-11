import serial
import time

SERIAL_PORT = '/dev/ttyS0'
# CRITICAL FIX: Changed from 115200 to 9600 to match your device
BAUDRATE = 9600

try:
    # Initialize with 9600 baudrate, standard 8N1 configuration
    ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.1)
    print(f"--- Start receiving raw HEX data from {SERIAL_PORT} @ {BAUDRATE}bps ---")
    
    while True:
        if ser.in_waiting > 0:
            # Grab whatever bytes are currently in the hardware buffer
            raw_data = ser.read(ser.in_waiting)
            
            # Convert each byte to a 2-digit uppercase HEX string (e.g., 0x0F -> "0F")
            hex_string = " ".join(f"{b:02X}" for b in raw_data)
            
            # Try to decode as plain text, fallback to empty string if it's pure binary
            try:
                ascii_text = raw_data.decode('utf-8', errors='ignore').strip()
            except:
                ascii_text = ""
                
            # Output the result clearly
            if ascii_text:
                print(f"[HEX]: {hex_string}  |  [TEXT]: {ascii_text}")
            else:
                print(f"[HEX]: {hex_string}")
                
        time.sleep(0.01)  # 10ms delay to prevent CPU spinning
        
except KeyboardInterrupt:
    print("\nStopped.")
finally:
    if 'ser' in locals() and ser.is_open:
        ser.close()
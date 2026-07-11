# -*- coding: utf-8 -*-
import serial
import socket
import time

PC_IP = '10.99.89.88' 
PC_PORT = 8888
SERIAL_PORT = '/dev/ttyS2'
BAUD_RATE = 230400

def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
        print("Bridge active: Sending data to " + PC_IP)
        
        buffer = b''
        while True:
            # Check if there is data in the serial hardware buffer
            if ser.in_waiting > 0:
                # Read all available bytes at once to save CPU
                buffer += ser.read(ser.in_waiting)
                
                # LD19 packet size is 47 bytes (0x54 + 0x2C + 45 bytes)
                while len(buffer) >= 47:
                    header_idx = buffer.find(b'\x54\x2C')
                    
                    if header_idx == -1:
                        # Keep the last byte only if it could be the start of 0x54
                        buffer = buffer[-1:] if buffer[-1:] == b'\x54' else b''
                        break
                    
                    if header_idx > 0:
                        # Discard garbage bytes before header
                        buffer = buffer[header_idx:]
                        
                    if len(buffer) < 47:
                        # Wait for more bytes to complete the packet
                        break
                        
                    # Extract full 47 bytes packet
                    packet_raw = buffer[:47]
                    buffer = buffer[47:]
                    
                    # Prepend 'L' to make it 48 bytes for the VM receiver
                    packet = b'L' + packet_raw
                    sock.sendto(packet, (PC_IP, PC_PORT))
            else:
                # Sleep for 1ms when idle to achieve near 0% CPU usage
                time.sleep(0.001)
                
    except Exception as e:
        print("Error: " + str(e))
    finally:
        sock.close()
        ser.close()

if __name__ == '__main__':
    main()
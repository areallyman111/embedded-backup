import os
import sys
import time
import serial
import threading

LIGHT_PIN = 75
LOCK_FEEDBACK_PIN = 74  # Verified PIN 13 -> GPIO74
SERIAL_PORT = '/dev/ttyS1'
BAUDRATE = 115200

# =====================================================================
# HARDWARE LOGIC CONFIGURATION
# NOTE: If your light turns ON when the script starts, it means your 
# hardware is Active-Low. In that case, SWAP these two numbers (0 and 1).
# =====================================================================
LIGHT_ON_VAL = 1
LIGHT_OFF_VAL = 0

ser = None
current_light_status = LIGHT_OFF_VAL
last_door_status = -1  # Instantiated as uninitialized


def read_door_hardware():
    """Read physical door status from GPIO 74 (0: Closed, 1: Open)"""
    val_path = f"/sys/class/gpio/gpio{LOCK_FEEDBACK_PIN}/value"
    try:
        with open(val_path, "r") as f:
            pin_value = f.read().strip()
        return int(pin_value)
    except:
        return 0


def set_light_hardware(status):
    """Write physical value to GPIO 75 and update software state"""
    global current_light_status
    val_path = f"/sys/class/gpio/gpio{LIGHT_PIN}/value"
    try:
        with open(val_path, "w") as f:
            f.write(str(status))
        current_light_status = status
    except Exception as e:
        print(f"[LIGHT ERROR] Failed to set hardware: {e}")


def init_hardware():
    """Initialize GPIOs, force light OFF immediately, and setup Serial"""
    global ser, last_door_status
    
    # 1. Export Light Pin (GPIO 75)
    gpio_light_path = f"/sys/class/gpio/gpio{LIGHT_PIN}"
    if not os.path.exists(gpio_light_path):
        with open("/sys/class/gpio/export", "w") as f:
            f.write(str(LIGHT_PIN))
        time.sleep(0.1)

    # CRITICAL: Force Direction and Default OFF immediately to kill power-on default ON
    with open(f"{gpio_light_path}/direction", "w") as f:
        f.write("low" if LIGHT_OFF_VAL == 0 else "high")
    set_light_hardware(LIGHT_OFF_VAL)
    print(f"[INIT] GPIO {LIGHT_PIN} forced to default OFF.")

    # 2. Export Lock Feedback Pin (GPIO 74)
    gpio_feedback_path = f"/sys/class/gpio/gpio{LOCK_FEEDBACK_PIN}"
    if not os.path.exists(gpio_feedback_path):
        with open("/sys/class/gpio/export", "w") as f:
            f.write(str(LOCK_FEEDBACK_PIN))
        time.sleep(0.1)

    with open(f"{gpio_feedback_path}/direction", "w") as f:
        f.write("in")
    
    # Sync initial door state
    last_door_status = read_door_hardware()
    print(f"[INIT] GPIO {LOCK_FEEDBACK_PIN} initialized as INPUT. Initial Door State: {last_door_status}")

    # 3. Serial Communication Setup
    try:
        ser = serial.Serial(SERIAL_PORT, BAUDRATE, timeout=0.1)
        time.sleep(0.1)             
        ser.reset_input_buffer()   
        print(f"[INIT] Serial connected on {SERIAL_PORT}.")
        return True
    except Exception as e:
        print(f"[INIT ERROR] Serial connection failed: {e}")
        return False


def door_autolock_monitor():
    """Background thread: Monitors edge transitions of the door status"""
    global last_door_status
    while True:
        current_door = read_door_hardware()
        
        # EDGE DETECTION: Triggered ONLY when door status physically changes
        if current_door != last_door_status:
            if current_door == 0:  # Transitioned to Closed
                print("\n[AUTO-LOGIC] Door CLOSED detected -> Automatically turning Light OFF.")
                set_light_hardware(LIGHT_OFF_VAL)
            else:                  # Transitioned to Open
                print("\n[AUTO-LOGIC] Door OPEN detected -> Automatically turning Light ON.")
                set_light_hardware(LIGHT_ON_VAL)
            
            last_door_status = current_door
            
        time.sleep(0.1)  # Poll every 100ms to reduce CPU usage


def trigger_lock():
    """Send double-pulse unlock token to TI Board to combat glitches and trigger 400ms timer"""
    if ser and ser.is_open:
        try:
            # 1. Send the first unlock command to prime the TI board
            ser.write(b"u\n")
            ser.flush()
            print("[LOCK] First pulse sent...")
            
            # 2. Wait for the precise 50ms hardware interval
            time.sleep(0.05)
            
            # 3. Send the second pulse to activate the 400ms high-level timer on TI
            ser.write(b"u\n")
            ser.flush()
            print("[LOCK] Second pulse sent (50ms interval). TI hardware timer activated for 400ms.")
            
        except Exception as e:
            print(f"[LOCK ERROR] Failed to write serial: {e}")


if __name__ == "__main__":
    if os.getuid() != 0:
        print("Error: Please run with 'sudo'")
        sys.exit(1)

    # Initialize Hardware and immediately kill the light
    init_hardware()

    # Start Background Thread for automatic door-light interlocking
    monitor_thread = threading.Thread(target=door_autolock_monitor, daemon=True)
    monitor_thread.start()
    print("=== Background Monitor Thread Started ===")

    while True:
        print("\n=== INTERLOCK SYSTEM MENU ===")
        print("1 -> Trigger Lock (Open Door via TI)")
        print("2 -> Manual Toggle Light (Switch Current State)")
        print(f"     [Current Light State: {'ON' if current_light_status == LIGHT_ON_VAL else 'OFF'}]")
        print(f"     [Current Door Status: {'OPEN' if read_door_hardware() == 1 else 'CLOSED'}]")
        print("3 -> Exit Program")

        try:
            choice = input("Enter option (1-3): ").strip()

            if choice == "1":
                trigger_lock()
            elif choice == "2":
                # Manual override: Flip the current hardware state directly
                if current_light_status == LIGHT_ON_VAL:
                    print("[MANUAL] User override -> Turning Light OFF")
                    set_light_hardware(LIGHT_OFF_VAL)
                else:
                    print("[MANUAL] User override -> Turning Light ON")
                    set_light_hardware(LIGHT_ON_VAL)
            elif choice == "3":
                print("Exiting system.")
                if ser and ser.is_open:
                    ser.close()
                break
            else:
                print("Invalid option.")

        except KeyboardInterrupt:
            print("\nTerminated.")
            if ser and ser.is_open:
                ser.close()
            break
import serial
import time
import sys

def test_motor():
    port_name = '/dev/ttyUSB0'
    baudrate = 115200

    print(f"Opening {port_name} at {baudrate}...")
    try:
        ser = serial.Serial(port_name, baudrate, timeout=1)
    except Exception as e:
        print(f"Failed to open port: {e}")
        return

    print("Port opened. Sending stop command first...")
    ser.reset_input_buffer()
    ser.write(b'$cVW,0,0\r\n')
    time.sleep(0.5)

    print("Reading initial response...")
    for _ in range(5):
        try:
            line = ser.readline().decode('utf-8').strip()
            print(f"RX: {line}")
        except:
            pass

    print("\nAttempting to move forward (200mm/s) for 2 seconds (Sending continuously)...")
    cmd = b'$cVW,200,0\r\n'
    print(f"TX: {cmd}")
    
    start_time = time.time()
    next_send_time = time.time()
    
    while time.time() - start_time < 2:
        # Send command every 50ms (20Hz)
        if time.time() >= next_send_time:
            ser.write(cmd)
            next_send_time = time.time() + 0.05

        try:
            if ser.in_waiting:
                line = ser.readline().decode('utf-8').strip()
                if line:
                    print(f"RX: {line}")
        except:
            pass
        time.sleep(0.001)

    print("\nStopping...")
    ser.write(b'$cVW,0,0\r\n')
    time.sleep(1)
    ser.close()
    print("Test finished.")

if __name__ == '__main__':
    test_motor()

# pip install pyserial
import serial, serial.tools.list_ports, time, re

# find the port: list them, pick the Digilent/FTDI one
for p in serial.tools.list_ports.comports():
    print(p.device, p.description)

PORT = "COM11"          # change to yours
BAUD = 115200          # Zybo BSP default; must match the BSP's stdout baud
TIMEOUT_S = 120

lines = []
t0 = time.time()
with serial.Serial(PORT, BAUD, timeout=1) as ser:
    ser.reset_input_buffer()
    while time.time() - t0 < TIMEOUT_S:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode(errors="replace").rstrip()
        print(line)
        lines.append(line)
        if "ALL TESTS" in line.upper() or "DONE" in line.upper():   # adjust to your final print
            break

fails = [l for l in lines if "FAIL" in l.upper()]
print(f"\n{len(lines)} lines, {len(fails)} failures")
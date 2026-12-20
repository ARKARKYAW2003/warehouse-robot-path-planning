# bt_bridge.py - run on WINDOWS. Shares the robot's Bluetooth COM port with WSL over TCP 5005.
# Also sends the battery voltage + wheel speeds to the camera tracker (UDP 127.0.0.1:5007),
# so aruco_tracker.py can show them on the video. Works even before WSL connects.
# Usage: python bt_bridge.py              (finds the robot's Bluetooth port by itself)
#        python bt_bridge.py COM8 57600   (use a specific port)
import socket, serial, sys, threading, time, winreg

baud = int(sys.argv[2]) if len(sys.argv) > 2 else 57600


def bluetooth_ports():
    """All Bluetooth COM ports Windows has right now (from the registry)."""
    ports = []
    try:
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
        i = 0
        while True:
            try:
                name, value, _ = winreg.EnumValue(key, i)
            except OSError:
                break
            if "Bth" in name and value not in ports:
                ports.append(value)
            i += 1
    except OSError:
        pass
    return ports


def find_robot():
    """Open each Bluetooth port and keep the one where the robot's 'E ...' lines arrive."""
    ports = bluetooth_ports()
    print("Bluetooth ports found:", ports or "none")
    for p in ports:
        print(f"  trying {p} ...", end=" ", flush=True)
        try:
            s = serial.Serial(p, baud, timeout=0.2)
        except serial.SerialException:
            print("can't open")
            continue
        data, t0 = b"", time.time()
        while time.time() - t0 < 6:          # Bluetooth connect can take a few seconds
            data += s.read(256)
            if b"E " in data or b"READY" in data:
                print("robot found!")
                return s
        print("no data")
        s.close()
    return None


if len(sys.argv) > 1 and sys.argv[1].upper().startswith("COM"):
    port = sys.argv[1]
    ser = serial.Serial(port, baud, timeout=0.05)
else:
    ser = find_robot()
    if ser is None:
        sys.exit("Robot not found. Is it powered (HC-05 blinking) and the phone disconnected?\n"
                 "If no Bluetooth ports were found: Bluetooth settings -> remove TeamA-Robot -> pair again.")
    port = ser.port
    ser.timeout = 0.05

# ---------- read the robot all the time; forward to WSL (if connected) + voltage to the tracker ----------
udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
TRACKER = ("127.0.0.1", 5007)
conn = None                      # current WSL connection (None = nobody connected)
conn_lock = threading.Lock()


def parse_e(line, state):
    """E cl cr vl vr tl tr pwmL pwmR vbat vcc -> send 'V vbat vcc vl vr tl tr' to the tracker (5x / s)."""
    f = line.split()
    if len(f) < 11 or f[0] != "E":
        return
    try:
        vl, vr, tl, tr, vbat, vcc = (float(f[k]) for k in (3, 4, 5, 6, 9, 10))
    except ValueError:
        return
    if time.time() - state["t"] >= 0.2:
        state["t"] = time.time()
        try:
            udp.sendto(f"V {vbat:.3f} {vcc:.3f} {vl:.3f} {vr:.3f} {tl:.3f} {tr:.3f}".encode(), TRACKER)
        except OSError:
            pass


def robot_reader():
    buf, state = b"", {"t": 0.0}
    while True:
        try:
            data = ser.read(256)
        except serial.SerialException:
            time.sleep(0.5)
            continue
        if not data:
            continue
        with conn_lock:
            c = conn
        if c is not None:
            try:
                c.sendall(data)
            except OSError:
                pass
        buf += data
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            parse_e(line.decode(errors="ignore").strip(), state)
        if len(buf) > 4096:
            buf = b""


threading.Thread(target=robot_reader, daemon=True).start()

srv = socket.socket()
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", 5005))
srv.listen(1)
print(f"Bridge {port} @ {baud} <-> TCP 5005. Voltage -> tracker on UDP 5007. Waiting for WSL... (Ctrl+C to stop)")

while True:
    c, addr = srv.accept()
    print("WSL connected:", addr)
    with conn_lock:
        conn = c
    try:
        while True:
            data = c.recv(256)
            if not data:
                break
            ser.write(data)
    except OSError:
        pass
    with conn_lock:
        conn = None
    c.close()
    print("WSL disconnected")

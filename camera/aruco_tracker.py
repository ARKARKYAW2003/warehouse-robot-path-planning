# aruco_tracker.py - run on WINDOWS. Finds the floor corner markers (IDs 1-4) and the
# robot marker (ID 0), and outputs the robot's x, y (m) and heading (deg) on the floor map.
# It also shares the pose with WSL on TCP port 5006:  "P <time> <x> <y> <heading_rad>"
#
# Usage:  python aruco_tracker.py        (camera 0)
#         python aruco_tracker.py 1      (camera 1)
# Keys:   R = re-measure camera   G = grid/outline on/off   V = battery panel on/off   Q = quit
# Battery panel: needs the new bt_bridge.py (sends the voltage on UDP 5007).
import math
import socket
import sys
import threading
import time

import cv2
import numpy as np

CAM = int(sys.argv[1]) if len(sys.argv) > 1 else 0
W, H = 1280, 720                 # must match calibrate.py

# Floor positions (m) of the CENTRES of the corner markers. Map origin = inside corner of the
# tape nearest the camera on the left (2.23 x 1.69 m taped floor).
# For a small desk test, measure where you put them and change these numbers.
CORNERS = {                 # marker centres in map coordinates (m), tuned 6 Dec from screenshot:
    1: (0.04, -0.05),       # left markers sit ~4 cm right of the left tape,
    2: (2.20, -0.08),       # ~5 cm below the bottom tape / above the top tape
    3: (2.20, 1.77),
    4: (0.03, 1.74),
}
ROBOT_ID = 0
MARKER_HEIGHT = 0.14    # m, robot marker above the floor. Desk test flat: 0.0
HEADING_OFFSET = 0.0    # deg, add 90/180/-90 if the arrow and the reported heading disagree
MAP_W, MAP_H = 2.23, 1.69
PORT = 5006

# ---------- camera ----------
fs = cv2.FileStorage("camera.yaml", cv2.FILE_STORAGE_READ)
if not fs.isOpened():
    sys.exit("camera.yaml not found - run calibrate.py first (same folder)")
K = fs.getNode("K").mat()
DIST = fs.getNode("dist").mat()
fs.release()

cap = None
for backend in (cv2.CAP_DSHOW, cv2.CAP_MSMF, cv2.CAP_ANY):   # try each Windows camera driver
    cap = cv2.VideoCapture(CAM, backend)
    if cap.isOpened():
        break
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
if not cap.isOpened():
    sys.exit(f"Camera {CAM} not found. Try another number: python aruco_tracker.py 0 (or 2)")

# ---------- ArUco (works with old and new OpenCV) ----------
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
_params = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco, "DetectorParameters")
           and callable(cv2.aruco.DetectorParameters) else cv2.aruco.DetectorParameters_create())
# tuned for a small, tilted robot marker far from the camera
_params.minMarkerPerimeterRate = 0.01          # accept smaller markers (default 0.03)
_params.adaptiveThreshWinSizeMin = 3
_params.adaptiveThreshWinSizeMax = 53          # handles uneven light
_params.adaptiveThreshWinSizeStep = 6
_params.polygonalApproxAccuracyRate = 0.06     # accept more squashed squares (default 0.03)
_params.minCornerDistanceRate = 0.02
_params.perspectiveRemovePixelPerCell = 8
_params.perspectiveRemoveIgnoredMarginPerCell = 0.2
_params.errorCorrectionRate = 0.8
try:
    _params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
except AttributeError:
    pass
if hasattr(cv2.aruco, "ArucoDetector"):
    _det = cv2.aruco.ArucoDetector(DICT, _params)
    detect = lambda g: _det.detectMarkers(g)
else:
    detect = lambda g: cv2.aruco.detectMarkers(g, DICT, parameters=_params)

CLAHE = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

# ---------- battery from bt_bridge.py (UDP 5007) ----------
batt = {"t": 0.0, "v": None, "vcc": 0.0, "vl": 0.0, "vr": 0.0, "moving": False,
        "start": None, "rest": None, "min": None, "still_since": time.time()}
batt_lock = threading.Lock()

def battery_listener():
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    u.bind(("127.0.0.1", 5007))
    while True:
        try:
            f = u.recv(256).decode().split()
            vbat, vcc, vl, vr, tl, tr = (float(x) for x in f[1:7])
        except (OSError, ValueError, IndexError):
            continue
        now = time.time()
        with batt_lock:
            b = batt
            b["v"] = vbat if b["v"] is None else b["v"] + 0.3 * (vbat - b["v"])     # smooth the noise
            b["vcc"], b["vl"], b["vr"], b["t"] = vcc, vl, vr, now
            moving = abs(tl) + abs(tr) > 0.005
            if not moving:
                if not b["moving"] and now - b["still_since"] > 1.0:
                    b["rest"] = b["v"]                    # voltage with the motors off
                if b["moving"]:
                    b["still_since"] = now
            elif not b["moving"]:                         # robot just started driving
                b["start"] = b["rest"] if b["rest"] is not None else b["v"]
                b["min"] = b["v"]
            if moving and b["min"] is not None:
                b["min"] = min(b["min"], b["v"])
            b["moving"] = moving

threading.Thread(target=battery_listener, daemon=True).start()

def draw_battery(view):
    with batt_lock:
        b = dict(batt)
    x0, y0 = W - 440, 35          # top-right corner
    cv2.rectangle(view, (x0 - 5, y0 - 28), (x0 + 430, y0 + 72), (0, 0, 0), -1)
    if b["v"] is None or time.time() - b["t"] > 2.0:
        cv2.putText(view, "Battery: no data (start the new bt_bridge.py)", (x0, y0), 0, 0.6, (0, 165, 255), 2)
        return
    v = b["v"]
    col = (0, 200, 0) if v >= 7.5 else (0, 165, 255) if v >= 7.0 else (0, 0, 255)
    state = "running" if b["moving"] else "stopped"
    cv2.putText(view, f"Battery {v:.2f} V  ({state})", (x0, y0), 0, 0.8, col, 2)
    if b["start"] is not None:
        sag = b["start"] - v if b["moving"] else b["start"] - (b["min"] or v)
        line2 = f"at start {b['start']:.2f} V   min {b['min']:.2f} V   sag {sag:.2f} V"
    else:
        line2 = f"at rest {b['rest']:.2f} V" if b["rest"] is not None else "waiting for the first run..."
    cv2.putText(view, line2, (x0, y0 + 30), 0, 0.6, (255, 255, 255), 2)
    cv2.putText(view, f"wheels L {b['vl']:.2f}  R {b['vr']:.2f} m/s   Arduino 5V {b['vcc']:.2f} V",
                (x0, y0 + 58), 0, 0.55, (255, 255, 255), 1)

# ---------- share pose with WSL ----------
clients, clients_lock = [], threading.Lock()

def server():
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", PORT))
    srv.listen(4)
    while True:
        c, addr = srv.accept()
        print("Pose client connected:", addr)
        with clients_lock:
            clients.append(c)

def broadcast(text):
    with clients_lock:
        for c in clients[:]:
            try:
                c.sendall(text.encode())
            except OSError:
                clients.remove(c)

threading.Thread(target=server, daemon=True).start()

# ---------- geometry ----------
rvec = tvec = None       # camera pose relative to the floor
R_wc = C_w = None        # camera rotation (world<-camera) and camera position in world

def solve_camera(ids, corners):
    """Camera pose from the 4 corner-marker centres (all must be visible)."""
    global rvec, tvec, R_wc, C_w
    found = {int(i): c.reshape(4, 2).mean(axis=0) for i, c in zip(ids.flatten(), corners)}
    if not all(k in found for k in CORNERS):
        return False
    obj = np.array([[*CORNERS[k], 0.0] for k in sorted(CORNERS)], np.float64)
    img = np.array([found[k] for k in sorted(CORNERS)], np.float64)
    ok, rv, tv = cv2.solvePnP(obj, img, K, DIST, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return False
    rvec, tvec = rv, tv
    R, _ = cv2.Rodrigues(rv)
    R_wc = R.T
    C_w = (-R.T @ tv).flatten()
    return True

def pixel_to_floor(px, height):
    """Where the camera ray through pixel px hits the plane z = height."""
    n = cv2.undistortPoints(np.array([[px]], np.float64), K, DIST).reshape(2)
    d = R_wc @ np.array([n[0], n[1], 1.0])
    h = height if C_w[2] > 0 else -height       # handle either z direction
    s = (h - C_w[2]) / d[2]
    p = C_w + s * d
    return p[0], p[1]

def project(pts_xy):
    pts = np.array([[x, y, 0.0] for x, y in pts_xy], np.float64)
    img, _ = cv2.projectPoints(pts, rvec, tvec, K, DIST)
    out = []
    for p in img.reshape(-1, 2):
        if not np.all(np.isfinite(p)):
            p = (0.0, 0.0)
        # OpenCV 5 refuses huge or numpy numbers: clip and make plain Python ints
        out.append((int(max(-10000, min(10000, float(p[0])))), int(max(-10000, min(10000, float(p[1]))))))
    return out

def draw_map(view):
    for x in np.arange(0, MAP_W + 0.01, 0.5):
        a, b = project([(x, 0), (x, MAP_H)]); cv2.line(view, a, b, (0, 180, 0), 1)
    for y in np.arange(0, MAP_H + 0.01, 0.5):
        a, b = project([(0, y), (MAP_W, y)]); cv2.line(view, a, b, (0, 180, 0), 1)
    c = project([(0, 0), (MAP_W, 0), (MAP_W, MAP_H), (0, MAP_H)])      # map outline = the tape
    for i in range(4):
        cv2.line(view, c[i], c[(i + 1) % 4], (255, 255, 0), 2)
    o, ex, ey = project([(0, 0), (0.3, 0), (0, 0.3)])
    cv2.arrowedLine(view, o, ex, (0, 0, 255), 2); cv2.putText(view, "x", ex, 0, 0.6, (0, 0, 255), 2)
    cv2.arrowedLine(view, o, ey, (0, 255, 0), 2); cv2.putText(view, "y", ey, 0, 0.6, (0, 255, 0), 2)

# ---------- main loop ----------
print(f"Tracker running. WSL can connect to port {PORT}. R = re-measure camera, G = grid on/off, V = battery on/off, Q = quit")
show_map = True
show_batt = True
fps_t, fps_n, fps = time.time(), 0, 0.0

while True:
    ok, frame = cap.read()
    if not ok:
        continue
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = CLAHE.apply(gray)          # more contrast for a dim/far marker
    corners, ids, _ = detect(gray)
    view = frame.copy()

    if ids is not None:
        cv2.aruco.drawDetectedMarkers(view, corners, ids)
        if rvec is None:
            if solve_camera(ids, corners):
                print("Camera position measured from markers 1-4")

    if rvec is None:
        cv2.putText(view, "Need corner markers 1, 2, 3, 4 all visible", (10, 30),
                    0, 0.8, (0, 0, 255), 2)
    else:
        try:
            if show_map:
                draw_map(view)
        except cv2.error:
            pass                       # never let the grid drawing crash the tracker
        if ids is not None and ROBOT_ID in ids.flatten():
            c = corners[list(ids.flatten()).index(ROBOT_ID)].reshape(4, 2)
            x, y = pixel_to_floor(c.mean(axis=0), MARKER_HEIGHT)
            top = pixel_to_floor((c[0] + c[1]) / 2, MARKER_HEIGHT)     # marker's top edge
            bot = pixel_to_floor((c[2] + c[3]) / 2, MARKER_HEIGHT)
            th = math.atan2(top[1] - bot[1], top[0] - bot[0]) + math.radians(HEADING_OFFSET)
            th = math.atan2(math.sin(th), math.cos(th))

            broadcast(f"P {time.time():.3f} {x:.4f} {y:.4f} {th:.4f}\n")
            a, b = project([(x, y), (x + 0.2 * math.cos(th), y + 0.2 * math.sin(th))])
            cv2.arrowedLine(view, a, b, (255, 0, 255), 3)
            cv2.putText(view, f"robot  x={x:.3f} m  y={y:.3f} m  heading={math.degrees(th):.1f} deg",
                        (10, 30), 0, 0.8, (255, 0, 255), 2)
        else:
            cv2.putText(view, "Robot marker (ID 0) not visible", (10, 30), 0, 0.8, (0, 165, 255), 2)

    fps_n += 1
    if time.time() - fps_t >= 1.0:
        fps, fps_n, fps_t = fps_n / (time.time() - fps_t), 0, time.time()
    if show_batt:
        draw_battery(view)
    cv2.putText(view, f"{fps:.0f} fps", (W - 110, H - 15), 0, 0.7, (255, 255, 255), 2)
    cv2.imshow("aruco tracker", view)

    key = cv2.waitKey(1) & 0xFF
    if key in (ord('r'), ord('R')):
        rvec = None
        print("Re-measuring camera position...")
    elif key in (ord('v'), ord('V')):
        show_batt = not show_batt
    elif key in (ord('g'), ord('G')):
        show_map = not show_map
    elif key in (ord('q'), ord('Q')):
        break

cap.release()
cv2.destroyAllWindows()

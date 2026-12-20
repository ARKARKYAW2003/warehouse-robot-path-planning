# calibrate.py - run on WINDOWS. Camera calibration with the printed checkerboard
# (9 x 6 inner corners, 25 mm squares - page 4 of the ArUco PDF).
#
# Usage:  python calibrate.py            (camera 0)
#         python calibrate.py 1          (camera 1 - try this if 0 is the laptop's own camera)
# Keys:   SPACE = save a photo (only when the board is found - green lines)
#         C     = calibrate (after 15+ photos) and save camera.yaml
#         Q     = quit
import sys
import cv2
import numpy as np

CAM = int(sys.argv[1]) if len(sys.argv) > 1 else 0
W, H = 1280, 720            # keep the same in aruco_tracker.py
COLS, ROWS = 9, 6           # inner corners
SQUARE = 0.025              # m

objp = np.zeros((ROWS * COLS, 3), np.float32)
objp[:, :2] = np.mgrid[0:COLS, 0:ROWS].T.reshape(-1, 2) * SQUARE

cap = cv2.VideoCapture(CAM, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
if not cap.isOpened():
    sys.exit(f"Camera {CAM} not found. Try: python calibrate.py 1")

obj_pts, img_pts = [], []
crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
print("Show the checkerboard. SPACE = save photo, C = calibrate, Q = quit")

while True:
    ok, frame = cap.read()
    if not ok:
        continue
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(
        gray, (COLS, ROWS), cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_FAST_CHECK)

    view = frame.copy()
    if found:
        cv2.drawChessboardCorners(view, (COLS, ROWS), corners, found)
    cv2.putText(view, f"photos: {len(img_pts)}  (need 15+)   SPACE save  C calibrate  Q quit",
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    cv2.imshow("calibrate", view)

    key = cv2.waitKey(1) & 0xFF
    if key == ord(' ') and found:
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
        obj_pts.append(objp)
        img_pts.append(corners)
        print(f"saved photo {len(img_pts)}")
    elif key in (ord('c'), ord('C')):
        if len(img_pts) < 15:
            print("Need at least 15 photos")
            continue
        rms, K, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, (W, H), None, None)
        fs = cv2.FileStorage("camera.yaml", cv2.FILE_STORAGE_WRITE)
        fs.write("width", W); fs.write("height", H)
        fs.write("K", K); fs.write("dist", dist); fs.write("rms", rms)
        fs.release()
        print(f"\nRMS error = {rms:.3f} px  (under 0.5 is good, under 1.0 is OK)")
        print("Saved camera.yaml")
        break
    elif key in (ord('q'), ord('Q')):
        break

cap.release()
cv2.destroyAllWindows()

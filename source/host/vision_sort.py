import os
import cv2
import numpy as np
import math
import serial
import time
from scipy.interpolate import RBFInterpolator

# --- 1. System Constants ---
CAMERA_ID = 1

FRAME_WIDTH = 1280
FRAME_HEIGHT = 720
PHYSICAL_WIDTH_CM = 42.5
PHYSICAL_HEIGHT_CM = 24.0
SCALE_X = PHYSICAL_WIDTH_CM / FRAME_WIDTH
SCALE_Y = PHYSICAL_HEIGHT_CM / FRAME_HEIGHT
ROBOT_BASE_X_CM = PHYSICAL_WIDTH_CM / 2.0
ROBOT_BASE_Y_CM = PHYSICAL_HEIGHT_CM

# --- ARUCO CORNERS ---
Y_OFFSET = 10
# IDs: Top-Right=0, Bottom-Left=1, Top-Left=2, Bottom-Right=3
ARUCO_PHYSICAL_CORNERS = {
    0: [ 17.0,  Y_OFFSET + 18.95],  # Top-Right
    1: [-16.5,  Y_OFFSET],          # Bottom-Left
    2: [-16.5,  Y_OFFSET + 18.95],  # Top-Left
    3: [ 17.0,  Y_OFFSET]           # Bottom-Right
}

homography_matrix = None
H_flat = None
last_aruco_polygon = None

aruco_dict   = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
aruco_params = cv2.aruco.DetectorParameters()
try:
    aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
except AttributeError:
    aruco_detector = None

# --- CALIBRATION OFFSETS ---
BASE_OFFSET      =  0
SHOULDER_OFFSET  =  0
ELBOW_OFFSET     =  0
WRIST_OFFSET     =  0
WRIST_ROLL_OFFSET = -4

# --- Serial ---
try:
    arduino = serial.Serial(os.environ["VISIONSORT_SERIAL_PORT"], 115200, timeout=0.1)
    time.sleep(4)
    print("Hardware Bridge Active.")
except Exception as e:
    print("Serial Error: Check COM port.")
    exit()

# ============================================================
# 2. COORDINATE CONVERSION
# ============================================================
def convert_pixels_to_robot_coords(pixel_x, pixel_y):
    global homography_matrix
    if homography_matrix is not None:
        pts = np.array([[[float(pixel_x), float(pixel_y)]]])
        dst = cv2.perspectiveTransform(pts, homography_matrix)
        return float(dst[0][0][0]), float(dst[0][0][1])
    else:
        cam_x_cm = pixel_x * SCALE_X
        cam_y_cm = pixel_y * SCALE_Y
        target_x = cam_x_cm - ROBOT_BASE_X_CM
        target_y = ROBOT_BASE_Y_CM - cam_y_cm
        return target_x, target_y

# ============================================================
# 3. SMART CALIBRATION (RBF)
# ============================================================

POINTS = []
RAW_BASE = []
RAW_SHOULDER = []
RAW_ELBOW = []
RAW_WRIST = []

if os.path.exists("recorded_grid.txt"):
    print("Loading SMART CALIBRATION from recorded_grid.txt...")
    try:
        with open("recorded_grid.txt", "r") as f:
            lines = f.readlines()
            for line in lines[1:]:  # Skip header
                parts = line.strip().split(',')
                if len(parts) >= 6:
                    POINTS.append((float(parts[0]), float(parts[1])))
                    RAW_BASE.append(int(parts[2]))
                    RAW_SHOULDER.append(int(parts[3]))
                    RAW_ELBOW.append(int(parts[4]))
                    RAW_WRIST.append(int(parts[5]))
    except Exception as e:
        print(f"Error reading grid file: {e}")

# Agar file khali thi ya user ne sirf 1-2 point save kiye thy to crash se bachne k liye check karein
if len(POINTS) < 4:
    print("WARNING: recorded_grid.txt mein 4 se kam points hain ya file khali hai!")
    print("=> Hardcoded dummy points use kar raha hoon. Plz calibration_sliders.py se kam az kam 6 points dobara save karein.")
    POINTS = [
        (-20.8, 21.7), (-0.7, 22.2), (19.3, 21.0),
        (-21.2, 15.5), (-0.4, 15.3), (20.4, 15.3),
        (-21.0,  9.7), (-0.2,  9.7), (20.8, 10.3),
        (-18.2,  5.0), (-0.1,  4.6), (20.8,  4.7),
    ]
    RAW_BASE     = [127, 92, 57,  133, 92, 48,  141, 91, 43,  143, 93, 32]
    RAW_SHOULDER = [  6, 45, 22,   34, 62, 39,   45, 60, 47,   49, 67, 52]
    RAW_ELBOW    = [ 93, 31, 64,   44,  6, 38,   14, 14, 24,   30,  0, 20]
    RAW_WRIST    = [ 90, 90, 90,   90, 90, 90,   58,137, 86,  131,142,109]

# Train the Mathematics Model
atan2_angles = [math.degrees(math.atan2(py, px)) for px, py in POINTS]
poly_base    = np.polyfit(atan2_angles, RAW_BASE, 2)
base_func    = np.poly1d(poly_base)

pts          = np.array(POINTS)
shoulder_rbf = RBFInterpolator(pts, np.array(RAW_SHOULDER), kernel='thin_plate_spline', smoothing=0)
elbow_rbf    = RBFInterpolator(pts, np.array(RAW_ELBOW),    kernel='thin_plate_spline', smoothing=0)
wrist_rbf    = RBFInterpolator(pts, np.array(RAW_WRIST),    kernel='thin_plate_spline', smoothing=0)

def _rbf_interp(rbf_fn, x, y):
    return float(rbf_fn(np.array([[x, y]]))[0])

print(f"Loaded: {len(POINTS)} calibration points (Smart AI RBF Model)")

# ============================================================
# 4. ANGLE CALCULATION
#    lift_mode   = arm raised high (transport/hover)
#    pick_depth  = how many extra degrees to push shoulder DOWN for grip
#                  (replaces the old flat SMALL_OBJECT_DEPTH=8 hack)
# ============================================================
GRIPPER_OPEN   = 18
GRIPPER_CLOSED = 95   # BUG FIX: was 85 — increased for firm grip on 1-inch cube

def _pick_depth_for_distance(y_cm):
    """
    FIX: depth is NOT flat 8 for every distance.
    Near objects (y < 8)  → need MORE shoulder drop (arm is short-reach)
    Far objects  (y > 16) → need LESS  (arm is already stretched)
    """
    if y_cm < 6:
        return 12
    elif y_cm < 10:
        return 10
    elif y_cm < 15:
        return 8
    else:
        return 5   # FIX: old code LIMITED far-depth to 3 — that was making picks worse

def calculate_angles(x, y, lift_mode=False, retry_depth=0):
    """
    retry_depth: cumulative extra depression per retry.
                 FIX: removed min(extra_depth, 8) cap — retries now actually differ.
    """
    a          = math.degrees(math.atan2(y, x))
    base_angle = float(base_func(a)) + BASE_OFFSET

    shoulder_angle = _rbf_interp(shoulder_rbf, x, y) + SHOULDER_OFFSET
    elbow_angle    = _rbf_interp(elbow_rbf,    x, y) + ELBOW_OFFSET
    wrist_pitch    = _rbf_interp(wrist_rbf,    x, y) + WRIST_OFFSET

    if lift_mode:
        shoulder_angle += 35
        elbow_angle    += 25
        wrist_pitch     = 92
    else:
        base_depth  = _pick_depth_for_distance(y)        # distance-aware base depth
        total_depth = base_depth + retry_depth            # FIX: no cap; retries add up
        shoulder_angle -= total_depth
        elbow_angle    += (total_depth / 2.0)

    return {
        "Base":       round(max(0, min(180, base_angle))),
        "Shoulder":   round(max(0, min(180, shoulder_angle))),
        "Elbow":      round(max(0, min(180, elbow_angle))),
        "WristPitch": round(max(0, min(180, wrist_pitch)))
    }

# ============================================================
# 5. DROP ZONES
# ============================================================
DROP_BASE_ANGLES = {
    "Red":    0,
    "Green":  0,
    "Blue":   180,
    "Yellow": 180
}

# ============================================================
# 6. STATE MACHINE
#    States (in order):
#      SEARCHING → APPROACHING → PRE_PICK → PICKING → GRIP_SETTLE
#      → LIFTING → VERIFY_PEEK → MOVING_TO_DROP
#      → LOWERING_TO_DROP → DROPPING → SEARCHING
#
#    Key fixes:
#      PRE_PICK    : hover directly above object, confirm it's still visible
#      GRIP_SETTLE : hold grip for 1.5s before lifting (was missing)
#      VERIFY_PEEK : now rotates 80% toward drop (was 25% — camera was blocked by arm)
# ============================================================
STATE            = "SEARCHING"
state_start_time = 0

target_drop_color      = ""
lock_x_cm = lock_y_cm = 0.0
lock_raw_x = lock_raw_y = 0.0
stable_frames          = 0
retry_count            = 0       # how many full pick attempts have failed
lock_area              = 0

# --- EMA smoothing for target coordinates ---
EMA_ALPHA = 0.7
ema_x = ema_y = 0.0
ema_init = False

# --- Bounding-box smoothing (anti-flicker) ---
smooth_bbox = None
BBOX_ALPHA  = 0.4

def set_state(new_state):
    global STATE, state_start_time
    STATE = new_state
    state_start_time = time.time()
    print(f"\n--- STATE: {STATE} ---")

# ============================================================
# 7. COLOR DETECTION
# ============================================================
COLOR_RANGES = {
    "Red":    [([0, 130, 70], [10, 255, 255]), ([170, 130, 70], [180, 255, 255])],
    "Green":  [([40, 130, 70], [85, 255, 255])], # FIX: Saturation 130 ensures grey arm is ignored!
    "Blue":   [([100, 130, 50], [140, 255, 255])],
    "Yellow": [([20, 130, 100], [35, 255, 255])]
}

# ============================================================
# 8. CAMERA INIT
# ============================================================
if isinstance(CAMERA_ID, str):
    cap = cv2.VideoCapture(CAMERA_ID, cv2.CAP_FFMPEG)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
else:
    cap = cv2.VideoCapture(CAMERA_ID, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

if not cap.isOpened():
    for i in [2, 1, 0]:
        cap = cv2.VideoCapture(i, cv2.CAP_DSHOW)
        if cap.isOpened():
            print(f"Connected to Camera ID: {i}")
            break

if not cap.isOpened():
    print("[ERROR] Koi bhi camera open nahi ho saka!")
    exit()

# Wide-angle Webcams ko unki asli 16:9 Widescreen resolution par force karna zaroori hai
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

prev_sent = [0, 0, 0, 0, 0, 0]
set_state("INIT_STARTUP")

# ============================================================
# 9. MAIN LOOP
# ============================================================
while True:
    ret, frame = cap.read()
    if not ret:
        break

    frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))

    # ----------------------------------------------------------
    # A. ArUco Homography Update
    # ----------------------------------------------------------
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if aruco_detector is not None:
        corners, ids, _ = aruco_detector.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)

    detected_pts = {}
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for i in range(len(ids)):
            mid = int(ids[i][0])
            if mid in ARUCO_PHYSICAL_CORNERS:
                c  = corners[i][0]
                cx = sum(p[0] for p in c) / 4
                cy = sum(p[1] for p in c) / 4
                detected_pts[mid] = [cx, cy]

        if len(detected_pts) == 4:
            src_pts = np.array(
                [detected_pts[0], detected_pts[1], detected_pts[2], detected_pts[3]],
                dtype=np.float32)
            dst_pts = np.array(
                [ARUCO_PHYSICAL_CORNERS[0], ARUCO_PHYSICAL_CORNERS[1],
                 ARUCO_PHYSICAL_CORNERS[2], ARUCO_PHYSICAL_CORNERS[3]],
                dtype=np.float32)
            H, _ = cv2.findHomography(src_pts, dst_pts)
            if H is not None:
                homography_matrix = H
                last_aruco_polygon = np.array(
                    [[detected_pts[2], detected_pts[0],
                      detected_pts[3], detected_pts[1]]], dtype=np.int32)
                      
                # --- VISUAL FIX: CREATE PERFECT FLAT TOP-DOWN HOMOGRAPHY ---
                flat_w = int(33.0 * 25)
                flat_h = int(18.95 * 25)
                dst_flat = np.array([[0, 0], [flat_w, 0], [flat_w, flat_h], [0, flat_h]], dtype=np.float32)
                src_flat = np.array([detected_pts[2], detected_pts[0], detected_pts[3], detected_pts[1]], dtype=np.float32)
                H_flat, _ = cv2.findHomography(src_flat, dst_flat)
                
                cv2.putText(frame, "ArUco: ACTIVE", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

    if homography_matrix is None:
        cv2.putText(frame, "ArUco: WAITING FOR 4 MARKERS...", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    elif ids is None or len(detected_pts) < 4:
        cv2.putText(frame, "ArUco: USING LAST KNOWN", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    # ----------------------------------------------------------
    # B. ROI Mask
    # ----------------------------------------------------------
    roi_mask = None
    if last_aruco_polygon is not None:
        roi_mask = np.zeros((FRAME_HEIGHT, FRAME_WIDTH), dtype=np.uint8)
        cv2.fillPoly(roi_mask, last_aruco_polygon, 255)
        cv2.polylines(frame, last_aruco_polygon, True, (255, 255, 0), 2)
        frame = cv2.bitwise_and(frame, frame, mask=roi_mask)

    # ----------------------------------------------------------
    # C. Color Detection
    # ----------------------------------------------------------
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    largest_area  = 0
    best_contour  = None
    detected_color = ""
    target_x_cm = target_y_cm = 0.0

    for color_name, ranges in COLOR_RANGES.items():
        mask = np.zeros((FRAME_HEIGHT, FRAME_WIDTH), dtype=np.uint8)
        for (lower, upper) in ranges:
            mask += cv2.inRange(hsv,
                                np.array(lower, dtype=np.uint8),
                                np.array(upper, dtype=np.uint8))
        if roi_mask is not None:
            mask = cv2.bitwise_and(mask, roi_mask)

        kernel = np.ones((7, 7), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel)
        mask = cv2.GaussianBlur(mask, (5, 5), 0)
        _, mask = cv2.threshold(mask, 127, 255, cv2.THRESH_BINARY)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 2000 and area > largest_area:
                largest_area  = area
                best_contour  = contour
                detected_color = color_name

    # Draw detection and update EMA
    if best_contour is not None:
        x, y, w, h = cv2.boundingRect(best_contour)
        center_x = x + w // 2
        center_y = y + h // 2

        if smooth_bbox is None:
            smooth_bbox = (float(x), float(y), float(w), float(h))
        else:
            smooth_bbox = (
                BBOX_ALPHA * x + (1 - BBOX_ALPHA) * smooth_bbox[0],
                BBOX_ALPHA * y + (1 - BBOX_ALPHA) * smooth_bbox[1],
                BBOX_ALPHA * w + (1 - BBOX_ALPHA) * smooth_bbox[2],
                BBOX_ALPHA * h + (1 - BBOX_ALPHA) * smooth_bbox[3]
            )
        sx, sy, sw, sh = [int(v) for v in smooth_bbox]
        cv2.rectangle(frame, (sx, sy), (sx + sw, sy + sh), (0, 255, 0), 2)
        cx, cy = int(center_x), int(center_y)
        cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
        cv2.line(frame, (cx - 20, cy), (cx + 20, cy), (0, 0, 255), 2)
        cv2.line(frame, (cx, cy - 20), (cx, cy + 20), (0, 0, 255), 2)
        cv2.putText(frame, f"{detected_color} Box",
                    (cx, cy - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        target_x_cm, target_y_cm = convert_pixels_to_robot_coords(center_x, center_y)

        if STATE == "SEARCHING":
            if not ema_init:
                ema_x, ema_y = target_x_cm, target_y_cm
                ema_init = True
            else:
                ema_x = EMA_ALPHA * target_x_cm + (1 - EMA_ALPHA) * ema_x
                ema_y = EMA_ALPHA * target_y_cm + (1 - EMA_ALPHA) * ema_y

            if abs(ema_x - lock_raw_x) < 2.0 and abs(ema_y - lock_raw_y) < 2.0:
                stable_frames += 1
            else:
                stable_frames = 0

            lock_raw_x = ema_x
            lock_raw_y = ema_y
            lock_x_cm  = ema_x
            lock_y_cm  = ema_y
            target_drop_color = detected_color

            cv2.putText(frame, f"Locking... {stable_frames}/5",
                        (50, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 165, 255), 2)

            if stable_frames >= 5:
                lock_area = largest_area
                print(f"LOCKED at ({lock_x_cm:.1f}, {lock_y_cm:.1f}) | area={lock_area}")
                set_state("APPROACHING")
    else:
        smooth_bbox = None
        if STATE == "SEARCHING":
            stable_frames = 0

    # ----------------------------------------------------------
    # D. State Machine
    # ----------------------------------------------------------
    elapsed      = time.time() - state_start_time
    angles       = None
    gripper_angle = GRIPPER_OPEN

    # ---- INIT_STARTUP: Give motors time to reach the safe parking spot before picking ----
    if STATE == "INIT_STARTUP":
        angles = {"Base": 120, "Shoulder": 60, "Elbow": 40, "WristPitch": 90}
        gripper_angle = GRIPPER_OPEN
        cv2.putText(frame, "STARTING UP MOTORS...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        if elapsed > 3.0: # Give 3 seconds for physical travel
            set_state("SEARCHING")

    # ---- SEARCHING ----
    elif STATE == "SEARCHING":
        # Keep arm out of the way (Base=120) so it doesn't block camera or hit it!
        angles = {"Base": 120, "Shoulder": 60, "Elbow": 40, "WristPitch": 90}
        gripper_angle = GRIPPER_OPEN
        cv2.putText(frame, "Waiting for Object...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)

    # ---- APPROACHING: move above object at lift height ----
    elif STATE == "APPROACHING":
        angles        = calculate_angles(lock_x_cm, lock_y_cm, lift_mode=True)
        gripper_angle = GRIPPER_OPEN
        cv2.putText(frame, f"Approaching {target_drop_color}...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        if elapsed > 3.0:
            set_state("PRE_PICK")

    # ---- PRE_PICK: hover above object and confirm it's still there ----
    # FIX: new state — was completely missing before.
    # Arm hovers at half-lowered position. If object not visible → abort to SEARCHING.
    elif STATE == "PRE_PICK":
        # Hover: halfway between lift and pick
        angles        = calculate_angles(lock_x_cm, lock_y_cm, lift_mode=False,
                                         retry_depth=0)
        # Partially raise above full pick depth (just a hover hover)
        angles["Shoulder"] = min(180, angles["Shoulder"] + 15)
        angles["Elbow"]    = max(0,   angles["Elbow"]    - 8)
        gripper_angle = GRIPPER_OPEN
        cv2.putText(frame, "PRE-PICK HOVER...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 165, 0), 2)

        if elapsed > 2.0:
            # FIX: Arm camera block bug! Once the object is locked, we blindly trust the coordinates.
            # Arm is currently hovering over the object, so the camera CANNOT see it anymore. We just pick!
            print("PRE_PICK: Coordinates Locked. Descending for blind pick.")
            set_state("PICKING")

    # ---- PICKING: full descent + grip ----
    elif STATE == "PICKING":
        # FIX: retry_depth = retry_count * 4 with NO cap
        # Each retry pushes arm 4 degrees deeper. Retries 0,1,2,3,4 all different.
        angles        = calculate_angles(lock_x_cm, lock_y_cm, lift_mode=False,
                                         retry_depth=retry_count * 4)
        if elapsed < 2.0:
            gripper_angle = GRIPPER_OPEN      # descending — stay open
        else:
            gripper_angle = GRIPPER_CLOSED    # FIX: 95 not 85, firmer grip
        cv2.putText(frame, f"PICKING (retry={retry_count}, depth+{retry_count*4})",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
        if elapsed > 4.0:
            set_state("GRIP_SETTLE")

    # ---- GRIP_SETTLE: hold grip firmly before any movement ----
    # FIX: new state — was missing. Arm was jerking upward before grip could close.
    elif STATE == "GRIP_SETTLE":
        angles        = calculate_angles(lock_x_cm, lock_y_cm, lift_mode=False,
                                         retry_depth=retry_count * 4)
        gripper_angle = GRIPPER_CLOSED
        cv2.putText(frame, "GRIP SETTLE...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 200, 255), 2)
        if elapsed > 1.5:    # hold 1.5s at full grip depth, then lift
            set_state("LIFTING")

    # ---- LIFTING ----
    elif STATE == "LIFTING":
        angles        = calculate_angles(lock_x_cm, lock_y_cm, lift_mode=True)
        gripper_angle = GRIPPER_CLOSED
        cv2.putText(frame, "LIFTING...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        if elapsed > 2.0:
            set_state("VERIFY_PEEK")

    # ---- VERIFY_PEEK ----
    # FIX: was 25% rotation → camera blocked by arm → false "pick confirmed"
    # Now: 80% rotation toward drop zone → arm clears pick zone → camera can see
    elif STATE == "VERIFY_PEEK":
        angles    = calculate_angles(lock_x_cm, lock_y_cm, lift_mode=True)
        drop_base = DROP_BASE_ANGLES.get(target_drop_color, 90)
        cur_base  = float(angles["Base"])
        peek_angle = int(cur_base + (drop_base - cur_base) * 0.80)  # FIX: 80% not 25%
        angles["Base"] = peek_angle
        gripper_angle  = GRIPPER_CLOSED
        cv2.putText(frame, "VERIFY PEEK...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 165, 0), 2)

        if elapsed > 3.5:   # more time for arm to rotate + camera to settle
            object_still_at_lock = False
            if best_contour is not None and detected_color == target_drop_color:
                near_lock = (abs(target_x_cm - lock_x_cm) < 5.0 and
                             abs(target_y_cm - lock_y_cm) < 5.0)
                size_ok   = (largest_area > lock_area * 0.35) if lock_area > 0 else True
                if near_lock and size_ok:
                    object_still_at_lock = True

            if object_still_at_lock:
                retry_count += 1
                print(f"PEEK: Pick FAILED — object still on ground. Retry #{retry_count}")
                if retry_count > 4:
                    retry_count = 0
                    ema_init    = False
                    print("Max retries reached. Giving up on this object.")
                    set_state("SEARCHING")
                else:
                    set_state("APPROACHING")   # FIX: go back to APPROACHING not SEARCHING
                                               # keeps the lock coordinates intact for retry
            else:
                print("PEEK: Pick CONFIRMED. Moving to drop zone.")
                retry_count = 0
                set_state("MOVING_TO_DROP")

    # ---- MOVING_TO_DROP ----
    elif STATE == "MOVING_TO_DROP":
        angles = {
            "Base":       DROP_BASE_ANGLES.get(target_drop_color, 90),
            "Shoulder":   90,
            "Elbow":      40,
            "WristPitch": 90
        }
        gripper_angle  = GRIPPER_CLOSED
        cv2.putText(frame, f"Moving to {target_drop_color} Zone",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 0), 2)
        if elapsed > 2.0: # FIX: Reduced from 5.0 to 2.0
            set_state("LOWERING_TO_DROP")

    # ---- LOWERING_TO_DROP ----
    elif STATE == "LOWERING_TO_DROP":
        angles = {
            "Base":       DROP_BASE_ANGLES.get(target_drop_color, 90),
            "Shoulder":   60,
            "Elbow":      20,
            "WristPitch": 110
        }
        gripper_angle = GRIPPER_CLOSED
        cv2.putText(frame, "LOWERING...",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 165, 255), 2)
        if elapsed > 1.0: # FIX: Reduced from 2.0 to 1.0
            set_state("DROPPING")

    # ---- DROPPING ----
    elif STATE == "DROPPING":
        angles = {
            "Base":       DROP_BASE_ANGLES.get(target_drop_color, 90),
            "Shoulder":   60,
            "Elbow":      20,
            "WristPitch": 110
        }
        gripper_angle = GRIPPER_OPEN
        cv2.putText(frame, "DROPPING!",
                    (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
        if elapsed > 0.5: # FIX: Reduced from 1.5 to 0.5
            retry_count   = 0
            stable_frames = 0
            ema_init      = False
            set_state("SEARCHING")

    # ----------------------------------------------------------
    # E. Transmit to Arduino
    # ----------------------------------------------------------
    if angles is not None:
        wr  = 90 + WRIST_ROLL_OFFSET
        cur = [
            angles['Base'], angles['Shoulder'], angles['Elbow'],
            wr, angles['WristPitch'], gripper_angle
        ]
        if cur != prev_sent:
            arduino.write(f"{cur[0]},{cur[1]},{cur[2]},{cur[3]},{cur[4]},{cur[5]}\n".encode())
            prev_sent = cur[:]

        cv2.putText(frame,
                    f"B:{cur[0]}  S:{cur[1]}  E:{cur[2]}  G:{cur[5]}",
                    (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    cv2.putText(frame, f"STATE: {STATE}",
                (10, FRAME_HEIGHT - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)

    # --- FINALLY: WARP THE ENTIRE DRAWN FRAME TO A PERFECT FLAT TOP-DOWN VIEW ---
    if H_flat is not None:
        flat_w = int(33.0 * 25)
        flat_h = int(18.95 * 25)
        warped_flat_view = cv2.warpPerspective(frame, H_flat, (flat_w, flat_h))
        
        # Redraw essential text ON TOP of the flat view so it doesn't get stretched/cropped
        cv2.putText(warped_flat_view, "FLAT DISTORTION-FREE VIEW", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.putText(warped_flat_view, f"STATE: {STATE}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
        if angles is not None:
            cv2.putText(warped_flat_view, f"B:{angles['Base']} S:{angles['Shoulder']} E:{angles['Elbow']} G:{gripper_angle}", (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
        cv2.imshow("Smart Pick & Place (Flat View)", warped_flat_view)
    else:
        cv2.imshow("Smart Pick & Place (Flat View)", frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

arduino.close()
cap.release()
cv2.destroyAllWindows()
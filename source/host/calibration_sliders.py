import os
import cv2
import numpy as np
import serial
import time

try:
    import cv2.aruco as aruco
except ImportError:
    pass

# --- 1. System Constants ---
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720

# ARUCO CONSTANTS (Must match esppython.py!)
Y_OFFSET = 10.0  
ARUCO_PHYSICAL_CORNERS = {
    0: [ 16.5, Y_OFFSET + 18.95], # Top-Right
    1: [-16.5, Y_OFFSET],         # Bottom-Left
    2: [-16.5, Y_OFFSET + 18.95], # Top-Left
    3: [ 16.5, Y_OFFSET]          # Bottom-Right
}

# ArUco Setup
aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
aruco_params = aruco.DetectorParameters()
try:
    aruco_detector = aruco.ArucoDetector(aruco_dict, aruco_params)
except AttributeError:
    aruco_detector = None

homography_matrix = None
last_aruco_polygon = None

# --- 2. Serial Bridge ---
try:
    arduino = serial.Serial(os.environ["VISIONSORT_SERIAL_PORT"], 115200, timeout=0.1) 
    time.sleep(2) 
    print("WARNING: Hardware Bridge Active. Arm will move!")
except Exception as e:
    print("Serial Error: Arduino IDE ka Serial Monitor band karo ya USB check karo.")
    arduino = None

# --- Variables ---
clicked_x_cm = 0.0
clicked_y_cm = 0.0
click_pixel = (0, 0)

def mouse_click(event, x, y, flags, param):
    global clicked_x_cm, clicked_y_cm, click_pixel, homography_matrix
    if event == cv2.EVENT_LBUTTONDOWN:
        if homography_matrix is None:
            print("ERROR: Pehle camera ko 4 ArUco markers dikhayen!")
            return
            
        click_pixel = (x, y)
        pt = np.array([[[x, y]]], dtype=np.float32)
        pt_transformed = cv2.perspectiveTransform(pt, homography_matrix)
        clicked_x_cm = float(pt_transformed[0][0][0])
        clicked_y_cm = float(pt_transformed[0][0][1])
        print(f"Target Selected: X={clicked_x_cm:.1f} cm, Y={clicked_y_cm:.1f} cm")

def nothing(x): pass

CAMERA_ID = 1
cap = cv2.VideoCapture(CAMERA_ID, cv2.CAP_DSHOW)
if not cap.isOpened():
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)

# Force Full HD Widescreen for Webcam (same as esppython.py)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)

ret, init_frame = cap.read()
if ret:
    init_frame = cv2.resize(init_frame, (FRAME_WIDTH, FRAME_HEIGHT))
else:
    init_frame = np.zeros((FRAME_HEIGHT, FRAME_WIDTH, 3), dtype=np.uint8)

cv2.namedWindow("Grid Mapper", cv2.WINDOW_NORMAL)
cv2.imshow("Grid Mapper", init_frame)
cv2.waitKey(500)

cv2.setMouseCallback("Grid Mapper", mouse_click)

cv2.createTrackbar("Base", "Grid Mapper", 90, 180, nothing)
cv2.createTrackbar("Shoulder", "Grid Mapper", 45, 180, nothing)
cv2.createTrackbar("Elbow", "Grid Mapper", 45, 180, nothing)
cv2.createTrackbar("WristPitch", "Grid Mapper", 90, 180, nothing)
cv2.createTrackbar("Gripper", "Grid Mapper", 0, 180, nothing)

print("\n--- 2D GRID MAPPER (WITH ARUCO) ---")
print("1. Camera ko table par set karein taa k 4 markers nazar aayen.")
print("2. Kisi bhi jagah click karein. (ArUco automatically X,Y nikalay ga!)")
print("3. Sliders ko adjust karein jab tak arm wahan na pohanch jaye.")
print("4. Keyboard par 's' press karein data SAVE karne k liye.")
print("5. 6 dafa repeat karein alag jaghon k liye, phir 'q' daba kar Quit karein.")

is_first_save = True

while True:
    ret, frame = cap.read()
    if not ret: break
    frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))

    # --- ARUCO DETECTION ---
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if aruco_detector is not None:
        corners, ids, rejected = aruco_detector.detectMarkers(gray)
    else:
        corners, ids, rejected = aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)
    
    detected_pts = {}
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for i in range(len(ids)):
            marker_id = int(ids[i][0])
            if marker_id in ARUCO_PHYSICAL_CORNERS:
                c = corners[i][0]
                cx = sum([p[0] for p in c]) / 4
                cy = sum([p[1] for p in c]) / 4
                detected_pts[marker_id] = [cx, cy]
                
        if len(detected_pts) == 4:
            src_pts = np.array([detected_pts[0], detected_pts[1], detected_pts[2], detected_pts[3]], dtype=np.float32)
            dst_pts = np.array([ARUCO_PHYSICAL_CORNERS[0], ARUCO_PHYSICAL_CORNERS[1], ARUCO_PHYSICAL_CORNERS[2], ARUCO_PHYSICAL_CORNERS[3]], dtype=np.float32)
            
            H, _ = cv2.findHomography(src_pts, dst_pts)
            if H is not None:
                homography_matrix = H
                last_aruco_polygon = np.array([[detected_pts[2], detected_pts[0], detected_pts[3], detected_pts[1]]], dtype=np.int32)
                
                # --- VISUAL FIX: CREATE PERFECT FLAT TOP-DOWN VIEW ---
                flat_w = int(33.0 * 25)
                flat_h = int(18.95 * 25)
                dst_flat = np.array([[0, 0], [flat_w, 0], [flat_w, flat_h], [0, flat_h]], dtype=np.float32)
                src_flat = np.array([detected_pts[2], detected_pts[0], detected_pts[3], detected_pts[1]], dtype=np.float32)
                H_flat, _ = cv2.findHomography(src_flat, dst_flat)
                if H_flat is not None:
                    warped_flat_view = cv2.warpPerspective(frame, H_flat, (flat_w, flat_h))
                    cv2.imshow("Flat Workspace (Top-Down View)", warped_flat_view)

    roi_mask = None
    if last_aruco_polygon is not None:
        roi_mask = np.zeros((FRAME_HEIGHT, FRAME_WIDTH), dtype=np.uint8)
        cv2.fillPoly(roi_mask, last_aruco_polygon, 255)
        cv2.polylines(frame, last_aruco_polygon, True, (255, 255, 0), 2)
        cv2.putText(frame, "ArUco Locked: Click anywhere inside to train!", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        frame = cv2.bitwise_and(frame, frame, mask=roi_mask)
    else:
        cv2.putText(frame, "WAITING FOR 4 ARUCO MARKERS...", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    # Read Sliders
    base = cv2.getTrackbarPos("Base", "Grid Mapper")
    shoulder = cv2.getTrackbarPos("Shoulder", "Grid Mapper")
    elbow = cv2.getTrackbarPos("Elbow", "Grid Mapper")
    wrist = cv2.getTrackbarPos("WristPitch", "Grid Mapper")
    gripper = cv2.getTrackbarPos("Gripper", "Grid Mapper")

    if arduino:
        data_string = f"{base},{shoulder},{elbow},90,{wrist},{gripper}\n"
        arduino.write(data_string.encode('utf-8'))

    if click_pixel != (0,0):
        cv2.circle(frame, click_pixel, 10, (0, 0, 255), -1)
    
    cv2.putText(frame, f"Target: X={clicked_x_cm:.1f}, Y={clicked_y_cm:.1f}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
    cv2.putText(frame, f"Angles: B:{base} S:{shoulder} E:{elbow} W:{wrist} G:{gripper}", (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)

    cv2.imshow("Grid Mapper", frame)
    
    key = cv2.waitKey(1) & 0xFF
    if key == ord('s'):
        if click_pixel == (0,0) or homography_matrix is None:
            print("Error: ArUco lock hone k baad screen par target click karein!")
        else:
            data = f"{clicked_x_cm:.1f}, {clicked_y_cm:.1f}, {base}, {shoulder}, {elbow}, {wrist}"
            print(f"SAVED: {data}")
            if is_first_save:
                with open("recorded_grid.txt", "w") as f:
                    f.write("X_cm, Y_cm, Base, Shoulder, Elbow, WristPitch\n")
                is_first_save = False
            
            with open("recorded_grid.txt", "a") as f:
                f.write(data + "\n")
            
            frame[:] = (0, 255, 0)
            cv2.imshow("Grid Mapper", frame)
            cv2.waitKey(200)
        
    elif key == ord('q'):
        break

cap.release()
if arduino: arduino.close()
cv2.destroyAllWindows()
print("\nDone! AI Math Model trained. You can now run esppython.py")

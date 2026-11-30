import os
import cv2
import numpy as np
import serial
import time

# --- 1. System Constants ---
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720
# Physical Dimensions (measured: 42.5 x 24 cm workspace at 48cm camera height)
PHYSICAL_WIDTH_CM = 42.5
PHYSICAL_HEIGHT_CM = 24.0
SCALE_X = PHYSICAL_WIDTH_CM / FRAME_WIDTH  
SCALE_Y = PHYSICAL_HEIGHT_CM / FRAME_HEIGHT 
# Arm frame k bottom-center me hai
ROBOT_BASE_X_CM = PHYSICAL_WIDTH_CM / 2.0
ROBOT_BASE_Y_CM = PHYSICAL_HEIGHT_CM

# --- 2. Serial Bridge ---
try:
    # Tumhari ESP32 the configured port par hai (Arduino IDE ka Serial Monitor lazmi band rakhna)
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

def convert_pixels_to_robot_coords(pixel_x, pixel_y):
    cam_x_cm = pixel_x * SCALE_X
    cam_y_cm = pixel_y * SCALE_Y
    target_x = cam_x_cm - ROBOT_BASE_X_CM
    target_y = ROBOT_BASE_Y_CM - cam_y_cm
    return target_x, target_y

def mouse_click(event, x, y, flags, param):
    global clicked_x_cm, clicked_y_cm, click_pixel
    if event == cv2.EVENT_LBUTTONDOWN:
        click_pixel = (x, y)
        clicked_x_cm, clicked_y_cm = convert_pixels_to_robot_coords(x, y)
        print(f"Target Selected: X={clicked_x_cm:.1f} cm, Y={clicked_y_cm:.1f} cm")

def nothing(x): pass

# Setup Window
cv2.namedWindow("Grid Mapper", cv2.WINDOW_NORMAL)
cv2.resizeWindow("Grid Mapper", 800, 600)  # Safe size for laptop screen
cv2.setMouseCallback("Grid Mapper", mouse_click)

# Create Trackbars (Default sliders at safe positions)
cv2.createTrackbar("Base", "Grid Mapper", 90, 180, nothing)
cv2.createTrackbar("Shoulder", "Grid Mapper", 45, 180, nothing)
cv2.createTrackbar("Elbow", "Grid Mapper", 45, 180, nothing)
cv2.createTrackbar("WristRoll", "Grid Mapper", 90, 180, nothing)
cv2.createTrackbar("WristPitch", "Grid Mapper", 90, 180, nothing)
cv2.createTrackbar("Gripper", "Grid Mapper", 0, 100, nothing)

cap = cv2.VideoCapture(1, cv2.CAP_DSHOW) # Camera ID
if not cap.isOpened():
    print("Camera 1 nahi mila, Camera 0 try kar raha hoon...")
    cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)

if not cap.isOpened():
    print("ERROR: Koi camera nahi mila!")
    exit()

print("\n--- 2D GRID MAPPER INSTRUCTIONS ---")
print("Aapko 6 NAYE points collect karne hain (GAP FILL):")
print("  1. Mid Left   → Object left side, ~10cm door")
print("  2. Mid Right   → Object right side, ~10cm door")
print("  3. Mid Far Left → Object left, ~17cm door")
print("  4. Mid Far Right → Object right, ~17cm door")
print("  5. Near Center 2 → Object bilkul samnay, ~8cm door")
print("  6. Far Center 2  → Object samnay, ~17cm door")
print("")
print("Steps: Click object center → Sliders adjust → 's' save → repeat")
print("Press 'q' to quit.\n")

# Create the file with headers
with open("recorded_grid.txt", "w") as f:
    f.write("X_cm, Y_cm, Base, Shoulder, Elbow, WristPitch\n")

prev_data_string = ""

while True:
    ret, frame = cap.read()
    if not ret: break
    frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))

    # Read Sliders
    base = cv2.getTrackbarPos("Base", "Grid Mapper")
    shoulder = cv2.getTrackbarPos("Shoulder", "Grid Mapper")
    elbow = cv2.getTrackbarPos("Elbow", "Grid Mapper")
    wrist_roll = cv2.getTrackbarPos("WristRoll", "Grid Mapper")
    wrist = cv2.getTrackbarPos("WristPitch", "Grid Mapper")
    gripper = cv2.getTrackbarPos("Gripper", "Grid Mapper")

    # Send to ESP32 only if values changed to prevent flooding!
    if arduino:
        data_string = f"{base},{shoulder},{elbow},{wrist_roll},{wrist},{gripper}\n"
        if data_string != prev_data_string:
            arduino.write(data_string.encode('utf-8'))
            prev_data_string = data_string

    # UI Feedback
    if click_pixel != (0,0):
        cv2.circle(frame, click_pixel, 10, (0, 0, 255), -1)
    
    cv2.putText(frame, f"Target: X={clicked_x_cm:.1f}, Y={clicked_y_cm:.1f}", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
    cv2.putText(frame, f"B:{base} S:{shoulder} E:{elbow} WR:{wrist_roll} WP:{wrist}", (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.putText(frame, "Press 's' to Save | 'q' to Quit", (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 0, 0), 2)

    cv2.imshow("Grid Mapper", frame)
    
    key = cv2.waitKey(1) & 0xFF
    if key == ord('s'):
        if click_pixel == (0,0):
            print("Error: Pehle screen par box k upar click karein!")
        else:
            data = f"{clicked_x_cm:.1f}, {clicked_y_cm:.1f}, {base}, {shoulder}, {elbow}, {wrist}"
            print(f"SAVED: {data}")
            with open("recorded_grid.txt", "a") as f:
                f.write(data + "\n")
            
            # UI Flash green to confirm save
            frame[:] = (0, 255, 0)
            cv2.imshow("Grid Mapper", frame)
            cv2.waitKey(200)
        
    elif key == ord('q'):
        break

cap.release()
if arduino: arduino.close()
cv2.destroyAllWindows()
print("\nDone! Please send me the contents of 'recorded_grid.txt' file.")

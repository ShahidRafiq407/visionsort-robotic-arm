import cv2
import numpy as np

# Create ArUco dictionary (4x4, 50 markers)
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

print("\nGenerating 4 ArUco Markers...")

for i in range(4):
    # Generate 200x200 pixel marker
    marker_img = cv2.aruco.generateImageMarker(aruco_dict, i, 200)
    
    # Add a white border (padding) so it's easier to cut and the camera can see the black edges clearly
    bordered_img = cv2.copyMakeBorder(marker_img, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=[255, 255, 255])
    
    filename = f"aruco_marker_{i}.png"
    cv2.imwrite(filename, bordered_img)
    print(f"Saved: {filename}")

print("\n=== NEXT STEPS ===")
print("1. Print these 4 PNG files on paper (A4 size is fine, but they should be at least 4x4 cm when printed).")
print("2. Cut them out.")
print("3. Paste them strictly on the 4 corners of your physical cardboard workspace:")
print("   - Marker 0: Top-Left Corner")
print("   - Marker 1: Top-Right Corner")
print("   - Marker 2: Bottom-Right Corner")
print("   - Marker 3: Bottom-Left Corner")
print("\nIMPORTANT: Keep them perfectly flat, not bent.")

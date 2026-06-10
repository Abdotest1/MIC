import numpy as np
import cv2
import glob

# ADJUST THESE: Inner corners of your board. 
# If your board has 10x7 squares, use (9, 6)
CHECKERBOARD = (10, 7) 
SQUARE_SIZE = 0.02 # 2cm in meters

criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
objp = np.zeros((CHECKERBOARD[0] * CHECKERBOARD[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:CHECKERBOARD[0], 0:CHECKERBOARD[1]].T.reshape(-1, 2) * SQUARE_SIZE

objpoints, imgpoints = [], [] 
images = glob.glob('C:/Users/karim/Desktop/proj walaa/calib_images/*.jpg')
#print(images)

for fname in images:
    img = cv2.imread(fname)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ret, corners = cv2.findChessboardCorners(gray, CHECKERBOARD, None)
    if ret:
        objpoints.append(objp)
        corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
        imgpoints.append(corners2)

if objpoints:
    ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, gray.shape[::-1], None, None)
    print("\n--- RESULTS FOR YOUR YAML FILE ---")
    print(f"fx: {mtx[0,0]}")
    print(f"fy: {mtx[1,1]}")
    print(f"cx: {mtx[0,2]}")
    print(f"cy: {mtx[1,2]}")
    print(f"k1: {dist[0,0]}, k2: {dist[0,1]}, p1: {dist[0,2]}, p2: {dist[0,3]}, k3: {dist[0,4]}")

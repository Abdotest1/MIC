import cv2
import cv2.aruco as aruco
import numpy as np
import yaml
import requests
import time
import threading
import math # Needed for angle math

# ==========================================
# 1. NETWORK CONFIGURATION (THREADED)
# ==========================================
ESP32_IP = "http://192.168.1.51" 
session = requests.Session()

def _send_request(url):
    try:
        session.get(url, timeout=0.5)
    except requests.exceptions.RequestException:
        pass

def send_command(command):
    url = f"{ESP32_IP}/{command}"
    print(f">>> COMMAND SENT: {command}")
    threading.Thread(target=_send_request, args=(url,), daemon=True).start()

# ==========================================
# 2. NAVIGATION & PULSE-STEERING SETTINGS
# ==========================================
STOP_DISTANCE = 0.75   
DRIFT_TOLERANCE = 0.05  

INVERT_STEERING = True 

is_nudging = False
is_cooling_down = False
nudge_timer_start = 0

current_nudge_duration = 0.06
current_nudge_cooldown = 0.20

# --- MULTI-WAYPOINT ROUTING TRACKERS ---
TURN_180_WAIT = 1.2
TURN_90_WAIT = 0.6
INTERMEDIATE_WAIT = 1.0  
DESTINATION_WAIT = 3.0   

current_turn_wait = 1.2  
journey_direction = "IDLE" 
current_state = "WAITING"

final_destination_id = None
current_target_id = None
arrival_time = 0

pending_turns = 0
turn_command = ""
last_turn_time = 0     

last_sent_command = "stop"
last_network_send_time = 0

# --- BLIND SEARCH TRACKERS ---
post_turn_search = False
search_start_time = 0
lost_marker_start_time = 0
mid_transit_search = False
mid_transit_search_start_time = 0

# --- ANTI-VIBRATION DISTANCE FILTER ---
smoothed_m_z = None

# ==========================================
# 3. CAMERA SETUP (VGA 640x480)
# ==========================================
yaml_file_path = "esp_32_cam_calibration_settings.yaml"

try:
    with open(yaml_file_path, 'r') as file:
        calib_data = yaml.safe_load(file)
except FileNotFoundError:
    print(f"Error: Could not find '{yaml_file_path}' in the current directory.")
    exit()

X_SCALE = 640.0 / 480.0  
Y_SCALE = 480.0 / 320.0  

camera_matrix = np.array([
    [calib_data.get('Camera.fx') * X_SCALE, 0,                                     calib_data.get('Camera.cx') * X_SCALE], 
    [0,                                     calib_data.get('Camera.fy') * Y_SCALE, calib_data.get('Camera.cy') * Y_SCALE], 
    [0,                                     0,                                     1]
], dtype=np.float64)

dist_coeffs = np.array([[calib_data.get('Camera.k1'), calib_data.get('Camera.k2'), 
                         calib_data.get('Camera.p1'), calib_data.get('Camera.p2'), 
                         calib_data.get('Camera.k3')]], dtype=np.float64)

aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
parameters = aruco.DetectorParameters()
detector = aruco.ArucoDetector(aruco_dict, parameters)
marker_length = 0.089 

class StreamCamera:
    def __init__(self, src):
        self.cap = cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1) 
        self.ret, self.frame = self.cap.read()
        self.running = True
        self.thread = threading.Thread(target=self.update, daemon=True)
        self.thread.start()

    def update(self):
        while self.running:
            self.ret, self.frame = self.cap.read()

    def read(self):
        return self.ret, self.frame

    def stop(self):
        self.running = False
        self.thread.join()
        self.cap.release()

stream_url = "http://192.168.1.52:81/stream"
print("Connecting to camera stream...")
cap = StreamCamera(stream_url)
time.sleep(2) 
print("--- AUTONOMOUS SYSTEM READY ---")
print("Press '1', '3', or '4' to dispatch to a destination. Press 'q' to quit.")

# ==========================================
# 4. MAIN NAVIGATION LOOP
# ==========================================
while True:
    ret, frame = cap.read()
    if not ret or frame is None: 
        continue 

    frame_h, frame_w, _ = frame.shape
    center_cx, center_cy = frame_w // 2, frame_h // 2
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, rejected = detector.detectMarkers(gray)

    marker_in_view = False
    closest_marker_id = None
    m_x, m_z = 0, 0
    marker_pixel_center = (0, 0)
    current_time = time.time()

    if ids is not None:
        valid_candidates = []
        
        # --- HARSH GEOMETRIC FILTER ---
        for i in range(len(ids)):
            marker_id = ids[i][0]
            
            # 1. Ignore markers we aren't looking for
            if current_target_id is not None and marker_id != current_target_id:
                continue
            
            c = corners[i][0]
            
            # 2. Compute 3D pose to determine the angle
            ret, rvec, tvec = cv2.solvePnP(
                np.array([[-marker_length/2, marker_length/2, 0], [marker_length/2, marker_length/2, 0], 
                          [marker_length/2, -marker_length/2, 0], [-marker_length/2, -marker_length/2, 0]]),
                c, camera_matrix, dist_coeffs)
                
            # 3. Convert rotation vector to a matrix to find the Yaw angle
            rmat, _ = cv2.Rodrigues(rvec)
            sy = math.sqrt(rmat[0,0] * rmat[0,0] +  rmat[1,0] * rmat[1,0])
            yaw = math.degrees(math.atan2(-rmat[2,0], sy))
            
            # 4. HARSH CONDITION: If the marker is twisted more than 40 degrees, it's on a side wall!
            if abs(yaw) > 40.0:
                # Mark it red to show it was explicitly rejected
                cv2.polylines(frame, [np.int32(c)], True, (0, 0, 255), 2)
                cv2.putText(frame, f"REJECTED (Yaw: {yaw:.0f}deg)", (int(c[0][0]), int(c[0][1]) - 10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                continue
                
            # Passed the angle test! Add to valid pool
            valid_candidates.append((i, marker_id, c, rvec, tvec))

        # --- CENTER-SCREEN PRIORITY ---
        best_marker_index = -1
        min_pixel_offset = float('inf')
        best_rvec = None
        best_tvec = None
        best_c = None
        best_id = None
        
        for (i, marker_id, c, rvec, tvec) in valid_candidates:
            pix_cx = int((c[0][0] + c[2][0]) / 2)
            pixel_offset = abs(pix_cx - center_cx)
            
            if pixel_offset < min_pixel_offset:
                min_pixel_offset = pixel_offset
                best_marker_index = i
                best_rvec = rvec
                best_tvec = tvec
                best_c = c
                best_id = marker_id
        
        # If we locked onto a winning forward-facing target
        if best_marker_index != -1:
            # Draw green acceptance box and axes
            cv2.polylines(frame, [np.int32(best_c)], True, (0, 255, 0), 2)
            cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs, best_rvec, best_tvec, 0.05)
            
            z = best_tvec[2][0]
            m_x = best_tvec[1][0] 
            
            # Smoothed distance filter
            if smoothed_m_z is None: smoothed_m_z = z
            else: smoothed_m_z = (0.2 * z) + (0.8 * smoothed_m_z)
            
            m_z = smoothed_m_z
            closest_marker_id = best_id
            marker_in_view = True
            marker_pixel_center = (int((best_c[0][0] + best_c[2][0]) / 2), int((best_c[0][1] + best_c[2][1]) / 2))
            
    else:
        smoothed_m_z = None

    # --- RENDER CROSSHAIRS ---
    cv2.line(frame, (center_cx - 20, center_cy), (center_cx + 20, center_cy), (0, 255, 255), 2)
    cv2.line(frame, (center_cx, center_cy - 20), (center_cx, center_cy + 20), (0, 255, 255), 2)

    if marker_in_view:
        line_color = (0, 255, 0) if abs(m_x) <= DRIFT_TOLERANCE else (0, 0, 255)
        cv2.line(frame, (center_cx, center_cy), marker_pixel_center, line_color, 2)
        cv2.circle(frame, marker_pixel_center, 5, (255, 0, 0), -1)
        cv2.putText(frame, f"Marker {closest_marker_id}: Z:{m_z:.2f}m  Drift:{m_x:+.2f}m", 
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    # ------------------------------------------
    # THE STATE MACHINE
    # ------------------------------------------
    is_physically_turning = (pending_turns > 0) or (current_time - last_turn_time < current_turn_wait)
    desired_motor_command = last_sent_command 

    if is_physically_turning and current_state != "PARKING_SPIN":
        cv2.putText(frame, f"EXECUTING PIVOT TURN ({pending_turns} left)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        if pending_turns > 0 and current_time - last_turn_time >= current_turn_wait:
            desired_motor_command = turn_command
            last_turn_time = current_time
            pending_turns -= 1
        else:
            desired_motor_command = "" 

    elif current_state == "WAITING":
        desired_motor_command = "stop"
        cv2.putText(frame, "WAITING FOR DISPATCH (HOME AT ID 2)", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

    elif current_state == "NAVIGATING":
        cv2.putText(frame, f"TARGET ID: {current_target_id} | FINAL: {final_destination_id}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        
        if is_cooling_down:
            cv2.putText(frame, "STATUS: SETTLING STRAIGHT", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            desired_motor_command = "forward"
            if current_time - nudge_timer_start > (current_nudge_duration + current_nudge_cooldown):
                is_cooling_down = False 

        elif is_nudging:
            cv2.putText(frame, "STATUS: ACTIVELY NUDGING", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
            if current_time - nudge_timer_start > current_nudge_duration:
                is_nudging = False
                is_cooling_down = True
                desired_motor_command = "forward"
            else:
                desired_motor_command = last_sent_command 
                
        else:
            # ==========================================
            # STANDARD VISUAL NAVIGATION LOGIC
            # ==========================================
            if marker_in_view and closest_marker_id == current_target_id:
                post_turn_search = False 
                mid_transit_search = False
                lost_marker_start_time = 0
                
                cv2.putText(frame, "STATUS: DRIVING", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                if m_z <= STOP_DISTANCE:
                    desired_motor_command = "stop"
                    current_state = "ARRIVED"
                    arrival_time = current_time
                else:
                    if abs(m_x) > DRIFT_TOLERANCE:
                        drift_error = abs(m_x) - DRIFT_TOLERANCE
                        current_nudge_duration = max(0.05, min(0.20, 0.06 + (drift_error * 0.7)))
                        current_nudge_cooldown = max(0.20, min(0.50, 0.20 + (drift_error * 1.2)))
                        
                        if m_x > DRIFT_TOLERANCE: desired_motor_command = "veerLeft" if INVERT_STEERING else "veerRight"
                        else: desired_motor_command = "veerRight" if INVERT_STEERING else "veerLeft"
                            
                        is_nudging = True
                        nudge_timer_start = current_time
                    else: 
                        desired_motor_command = "forward"
            else:
                # BLIND SEARCH ESCALATION
                if post_turn_search:
                    cv2.putText(frame, "STATUS: RADAR SWEEP", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                    if search_start_time == 0: search_start_time = current_time
                    elapsed = current_time - search_start_time
                    
                    if elapsed < 1.2:
                        if elapsed < 0.08 or (0.6 <= elapsed < 0.68): desired_motor_command = "left"
                        else: desired_motor_command = "stop"
                    elif elapsed < 3.5:
                        sub_elapsed = elapsed - 1.2
                        if (sub_elapsed % 0.45) < 0.08: desired_motor_command = "right"
                        else: desired_motor_command = "stop"
                    elif elapsed < 6.0:
                        sub_elapsed = elapsed - 3.5
                        if (sub_elapsed % 0.60) < 0.16: desired_motor_command = "left"
                        else: desired_motor_command = "stop"
                    elif elapsed < 9.0:
                        sub_elapsed = elapsed - 6.0
                        if (sub_elapsed % 0.60) < 0.16: desired_motor_command = "right"
                        else: desired_motor_command = "stop"
                    else:
                        sub_elapsed = elapsed - 9.0
                        if (sub_elapsed % 0.50) < 0.10: desired_motor_command = "right"
                        else: desired_motor_command = "stop"
                
                elif mid_transit_search:
                    if mid_transit_search_start_time == 0: mid_transit_search_start_time = current_time
                    elapsed_mid = current_time - mid_transit_search_start_time
                    
                    if elapsed_mid < 0.5:
                        if elapsed_mid < 0.08: desired_motor_command = "left"
                        else: desired_motor_command = "stop"
                    elif elapsed_mid < 1.0:
                        sub_elapsed_mid = elapsed_mid - 0.5
                        if sub_elapsed_mid < 0.08: desired_motor_command = "right"
                        else: desired_motor_command = "stop"
                    elif elapsed_mid < 2.0:
                        sub_elapsed_mid = elapsed_mid - 1.0
                        if sub_elapsed_mid < 0.14: desired_motor_command = "left"
                        else: desired_motor_command = "stop"
                    elif elapsed_mid < 3.0:
                        sub_elapsed_mid = elapsed_mid - 2.0
                        if sub_elapsed_mid < 0.14: desired_motor_command = "right"
                        else: desired_motor_command = "stop"
                    else:
                        mid_transit_search = False
                        lost_marker_start_time = current_time 
                        desired_motor_command = "forward"
                
                else:
                    if lost_marker_start_time == 0: lost_marker_start_time = current_time
                    if current_time - lost_marker_start_time > 1.5:
                        mid_transit_search = True
                        mid_transit_search_start_time = 0
                        desired_motor_command = "stop"
                    else:
                        desired_motor_command = "forward"

    # ==========================================
    # DYNAMIC MULTI-WAYPOINT SEQUENCER
    # ==========================================
    elif current_state == "ARRIVED":
        desired_motor_command = "stop"
        
        if journey_direction == "OUTBOUND":
            if current_target_id == final_destination_id:
                cv2.putText(frame, f"DESTINATION {final_destination_id} REACHED! WAITING {DESTINATION_WAIT}s", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                if current_time - arrival_time > DESTINATION_WAIT:
                    journey_direction = "RETURN"
                    
                    if current_target_id == 4: current_target_id = 3
                    elif current_target_id == 3: current_target_id = 1
                    elif current_target_id == 1: current_target_id = 2
                    
                    pending_turns = 1
                    turn_command = "right180" 
                    current_turn_wait = TURN_180_WAIT
                    last_turn_time = 0 
                    current_state = "NAVIGATING"
                    post_turn_search = True  
                    search_start_time = 0
            else:
                cv2.putText(frame, f"WAYPOINT {current_target_id}: WAITING {INTERMEDIATE_WAIT}s", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                if current_time - arrival_time > INTERMEDIATE_WAIT:
                    
                    if current_target_id == 1: current_target_id = 3
                    elif current_target_id == 3: current_target_id = 4
                    
                    pending_turns = 1
                    turn_command = "left90"
                    current_turn_wait = TURN_90_WAIT
                    last_turn_time = 0 
                    current_state = "NAVIGATING"
                    post_turn_search = True  
                    search_start_time = 0

        elif journey_direction == "RETURN":
            if current_target_id == 2:
                cv2.putText(frame, "HOME REACHED: PARKING", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                if current_time - arrival_time > INTERMEDIATE_WAIT: 
                    pending_turns = 1
                    turn_command = "right180"
                    current_turn_wait = TURN_180_WAIT
                    last_turn_time = 0 
                    current_state = "PARKING_SPIN"
                    final_destination_id = None 
            else:
                cv2.putText(frame, f"WAYPOINT {current_target_id}: WAITING {INTERMEDIATE_WAIT}s", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                if current_time - arrival_time > INTERMEDIATE_WAIT:
                    
                    if current_target_id == 4: current_target_id = 3
                    elif current_target_id == 3: current_target_id = 1
                    elif current_target_id == 1: current_target_id = 2
                    
                    pending_turns = 1
                    turn_command = "right90"
                    current_turn_wait = TURN_90_WAIT
                    last_turn_time = 0 
                    current_state = "NAVIGATING"
                    post_turn_search = True  
                    search_start_time = 0

    elif current_state == "PARKING_SPIN":
        if pending_turns > 0:
            cv2.putText(frame, f"PARKING SPINS LEFT: {pending_turns}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            if current_time - last_turn_time >= current_turn_wait:
                desired_motor_command = turn_command
                last_turn_time = current_time
                pending_turns -= 1
            else:
                desired_motor_command = ""
        else:
            if current_time - last_turn_time >= current_turn_wait:
                current_state = "WAITING"
                desired_motor_command = "stop"
                current_target_id = None 
            else:
                desired_motor_command = "" 

    if desired_motor_command != "":
        if (desired_motor_command != last_sent_command) or (current_time - last_network_send_time > 0.25):
            send_command(desired_motor_command)
            last_sent_command = desired_motor_command
            last_network_send_time = current_time

    cv2.imshow("Rover View", frame)
    
    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'): 
        break
    elif current_state == "WAITING":
        target = None
        if key == ord('1'): target = 1
        elif key == ord('3'): target = 3
        elif key == ord('4'): target = 4
        
        if target is not None:
            final_destination_id = target
            current_target_id = 1 
            journey_direction = "OUTBOUND"
            current_state = "NAVIGATING"
            
            if marker_in_view and closest_marker_id == 1:
                post_turn_search = False
                search_start_time = 0
            else:
                post_turn_search = True
                search_start_time = current_time

send_command("stop")
cap.stop() 
cv2.destroyAllWindows()
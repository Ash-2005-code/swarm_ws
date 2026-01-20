#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class ArucoTracker(Node):
    def __init__(self):
        super().__init__('aruco_tracker')
        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        
        # --- CALIBRATION ---
        self.IMG_WIDTH = 1280
        self.IMG_HEIGHT = 720
        self.SCALE = 111  # Pixels per Meter (Calibrated)
        
        self.get_logger().info("ARUCO LOCALIZER ONLINE")

    def pixel_to_world(self, u, v):
        # Convert Screen Pixels (u, v) to World Meters (x, y)
        
        # 1. Shift origin to center of image
        u_centered = u - (self.IMG_WIDTH // 2)
        v_centered = (self.IMG_HEIGHT // 2) - v  # Invert Y because Screen Y is down
        
        # 2. Scale down to meters
        x = u_centered / self.SCALE
        y = v_centered / self.SCALE
        
        return (x, y)

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            return

        # 1. Detect ArUco
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        try:
            aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            parameters = cv2.aruco.DetectorParameters_create()
        except AttributeError:
            aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            parameters = cv2.aruco.DetectorParameters()

        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

        # 2. Draw & Calculate Coordinates
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            
            # To fix "Double IDs", we track which IDs we've already processed this frame
            processed_ids = set()
            
            for i in range(len(ids)):
                robot_id = ids[i][0]
                
                # Skip if we already saw this ID in this frame (Fixes ghosting)
                if robot_id in processed_ids:
                    continue
                processed_ids.add(robot_id)
                
                # Get Center Pixel
                c = corners[i][0]
                cx = int((c[0][0] + c[2][0]) / 2)
                cy = int((c[0][1] + c[2][1]) / 2)
                
                # Calculate World Coordinates
                wx, wy = self.pixel_to_world(cx, cy)
                
                # Draw Text: "ID: 1 (1.2m, -0.5m)"
                text = f"ID:{robot_id} ({wx:.2f}, {wy:.2f})"
                
                # Draw a nice background box for text legibility
                (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                cv2.rectangle(frame, (cx - 10, cy - 25), (cx + w, cy - 5), (0,0,0), -1)
                
                cv2.putText(frame, text, (cx - 10, cy - 10), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                
                # Draw Center Dot
                cv2.circle(frame, (cx, cy), 4, (0, 0, 255), -1)

        # Draw Center Crosshair (0,0 World Origin)
        cx_img = self.IMG_WIDTH // 2
        cy_img = self.IMG_HEIGHT // 2
        cv2.drawMarker(frame, (cx_img, cy_img), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
        cv2.putText(frame, "ORIGIN (0,0)", (cx_img + 10, cy_img - 10), 
                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        cv2.imshow("ArUco Camera", frame)
        cv2.waitKey(1)

def main():
    rclpy.init()
    node = ArucoTracker()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: rclpy.shutdown()

if __name__ == '__main__':
    main()

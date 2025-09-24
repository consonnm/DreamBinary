#!/usr/bin/env python3
"""
Test script for ArUco detection with improved parameters for distant/tilted markers
Run with: pyenv activate drone && python test_aruco_detection.py
"""
import sys
import os
sys.path.append('/Users/consonnm/Documents/Drone/catkin_ws/src')

import importlib.util
spec = importlib.util.spec_from_file_location("aruco_detector_copy", "/Users/consonnm/Documents/Drone/catkin_ws/src/aruco_detector copy.py")
aruco_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(aruco_module)
ArucoDetector = aruco_module.ArucoDetector
import cv2

def test_aruco_detection():
    # Create detector instance
    detector = ArucoDetector()
    
    # Test image path
    test_image_path = "/Users/consonnm/Documents/Drone/result/12022/20250830_14413029/user_log/obstacle_detected_20250830_144623.jpg"
    
    if not os.path.exists(test_image_path):
        print(f"Test image not found: {test_image_path}")
        return
    
    print(f"Testing ArUco detection on: {test_image_path}")
    print("Detection parameters optimized for distant and tilted markers...")
    
    # Load and detect
    frame = cv2.imread(test_image_path)
    if frame is None:
        print("Failed to load image")
        return
        
    # Create a simple state object for testing (if needed)
    class MockState:
        def __init__(self):
            self.x = 0
            self.y = 0 
            self.z = 0
            self.yaw = 0
    
    state = MockState()
    
    # Convert to base64 for compatibility with existing interface
    import base64
    _, buffer = cv2.imencode('.jpg', frame)
    base64_image = base64.b64encode(buffer).decode('utf-8')
    
    # Detect ArUco markers
    result = detector.detect_aruco_from_image(base64_image="data:image/jpeg;base64," + base64_image, state=state)
    
    if result['status'] == 'true':
        print("✓ Detection successful!")
        print(f"Number of markers detected: {len(result['tvecs']) if result['tvecs'] is not None else 0}")
        if result['tvecs'] is not None:
            for i, tvec in enumerate(result['tvecs']):
                print(f"Marker {i} position: {tvec.flatten()}")
    else:
        print("✗ Detection failed - no valid markers found")
    
    print("\nCheck the logs directory for detection result images")

if __name__ == "__main__":
    test_aruco_detection()
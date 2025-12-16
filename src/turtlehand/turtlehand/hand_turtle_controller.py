#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import cv2
import mediapipe as mp
import math
import numpy as np
from collections import deque

class HandTurtleController(Node):
    def __init__(self):
        super().__init__('hand_turtle_controller')
        
        # Declare parameters
        self.declare_parameter('debug', True)
        self.declare_parameter('max_linear_speed', 2.0)
        self.declare_parameter('max_angular_speed', 3.0)
        self.declare_parameter('camera_index', 0)
        
        # Get parameters
        self.debug = self.get_parameter('debug').value
        self.max_linear_speed = self.get_parameter('max_linear_speed').value
        self.max_angular_speed = self.get_parameter('max_angular_speed').value
        camera_index = self.get_parameter('camera_index').value
        
        # Publisher for turtle velocity
        self.vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        
        # MediaPipe Hand Detection
        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=1,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.5
        )
        self.mp_draw = mp.solutions.drawing_utils
        
        # Camera setup
        self.cap = cv2.VideoCapture(camera_index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        if not self.cap.isOpened():
            self.get_logger().error('Cannot open camera!')
            return
        
        # Circular motion detection
        self.finger_positions = deque(maxlen=20)  # Store last 20 positions
        self.circle_detected = False
        self.circle_direction = 0
        
        # Dead zone to avoid jitter
        self.dead_zone = 0.15
        
        # Timer for processing
        self.timer = self.create_timer(0.033, self.process_frame)  # ~30 FPS
        
        self.get_logger().info('Hand Turtle Controller started!')
        self.get_logger().info('Controls:')
        self.get_logger().info('  - Move hand to TOP of screen: Forward')
        self.get_logger().info('  - Move hand to BOTTOM of screen: Backward')
        self.get_logger().info('  - Move hand to LEFT of screen: Turn left')
        self.get_logger().info('  - Move hand to RIGHT of screen: Turn right')
        self.get_logger().info('  - Rotate finger in circle: Circular motion')
        self.get_logger().info('  - Keep index finger pointing for best results')
        self.get_logger().info('Press Q to quit')
    
    def is_finger_extended(self, hand_landmarks, finger_tip, finger_pip):
        """Check if a finger is extended"""
        tip = hand_landmarks.landmark[finger_tip]
        pip = hand_landmarks.landmark[finger_pip]
        
        # Finger is extended if tip is higher (lower y value) than pip
        return tip.y < pip.y - 0.04
    
    def is_pointing_gesture(self, hand_landmarks):
        """Check if user is making a pointing gesture with index finger"""
        # Check if index finger is extended
        index_extended = self.is_finger_extended(hand_landmarks, 8, 6)
        
        # Check if middle, ring fingers are relatively closed
        index_tip = hand_landmarks.landmark[8]
        index_pip = hand_landmarks.landmark[6]
        middle_tip = hand_landmarks.landmark[12]
        ring_tip = hand_landmarks.landmark[16]
        
        index_height = index_pip.y - index_tip.y
        middle_height = hand_landmarks.landmark[10].y - middle_tip.y
        ring_height = hand_landmarks.landmark[14].y - ring_tip.y
        
        # Index should be more extended than others
        is_pointing = index_extended and (index_height > middle_height * 1.3)
        
        return is_pointing
    
    def get_hand_position_direction(self, hand_landmarks, frame_width, frame_height):
        """Get direction based on where the hand/finger is positioned in the frame"""
        # Use index finger tip position for direction
        tip = hand_landmarks.landmark[8]
        
        # Normalize position (0 to 1)
        x_pos = tip.x  # 0 = left, 1 = right
        y_pos = tip.y  # 0 = top, 1 = bottom
        
        # Define zones with dead zone in center
        center_x = 0.5
        center_y = 0.5
        
        # Calculate offsets from center
        x_offset = x_pos - center_x
        y_offset = y_pos - center_y
        
        # Determine primary direction
        abs_x = abs(x_offset)
        abs_y = abs(y_offset)
        
        gesture = None
        
        # Vertical movement is stronger
        if abs_y > self.dead_zone and abs_y > abs_x:
            if y_offset < 0:  # Top of screen
                gesture = 'UP'
            else:  # Bottom of screen
                gesture = 'DOWN'
        # Horizontal movement
        elif abs_x > self.dead_zone and abs_x >= abs_y:
            if x_offset < 0:  # Left side of screen
                gesture = 'LEFT'
            else:  # Right side of screen
                gesture = 'RIGHT'
        
        return gesture, x_pos, y_pos
    
    def detect_circular_motion(self, hand_landmarks):
        """Detect circular motion of the finger"""
        # Get index finger tip position
        tip = hand_landmarks.landmark[8]
        current_pos = np.array([tip.x, tip.y])
        
        # Add to position history
        self.finger_positions.append(current_pos)
        
        # Need at least 12 points to detect circle
        if len(self.finger_positions) < 12:
            return False, 0
        
        # Calculate if positions form a circle
        positions = np.array(self.finger_positions)
        
        # Calculate center of positions
        center = np.mean(positions, axis=0)
        
        # Calculate distances from center
        distances = np.linalg.norm(positions - center, axis=1)
        avg_radius = np.mean(distances)
        std_radius = np.std(distances)
        
        # Check if distances are consistent (forming a circle)
        if std_radius < avg_radius * 0.35 and avg_radius > 0.08:
            # Calculate direction using cross product
            angles = []
            for i in range(len(positions) - 1):
                v1 = positions[i] - center
                v2 = positions[i + 1] - center
                # Cross product in 2D
                cross = v1[0] * v2[1] - v1[1] * v2[0]
                angles.append(cross)
            
            avg_cross = np.mean(angles)
            if abs(avg_cross) > 0.0002:
                direction = 1 if avg_cross > 0 else -1
                return True, direction
        
        return False, 0
    
    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to grab frame')
            return
        
        # Flip for mirror effect
        frame = cv2.flip(frame, 1)
        h, w, _ = frame.shape
        
        # Convert to RGB for MediaPipe
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = self.hands.process(rgb_frame)
        
        twist = Twist()
        gesture = None
        
        if results.multi_hand_landmarks:
            hand_landmarks = results.multi_hand_landmarks[0]
            
            # Draw hand landmarks if debug mode
            if self.debug:
                self.mp_draw.draw_landmarks(
                    frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS
                )
            
            # Check if pointing gesture
            is_pointing = self.is_pointing_gesture(hand_landmarks)
            
            if is_pointing:
                # First, try to detect circular motion
                circle_detected, circle_dir = self.detect_circular_motion(hand_landmarks)
                
                if circle_detected:
                    gesture = 'CIRCLE_CW' if circle_dir > 0 else 'CIRCLE_CCW'
                    
                    # Move in circle: forward + angular
                    twist.linear.x = self.max_linear_speed * 0.6
                    twist.angular.z = self.max_angular_speed * circle_dir * 0.8
                    
                else:
                    # Get direction based on hand position
                    gesture, x_pos, y_pos = self.get_hand_position_direction(hand_landmarks, w, h)
                    
                    if gesture == 'UP':
                        twist.linear.x = self.max_linear_speed
                        twist.angular.z = 0.0
                    elif gesture == 'DOWN':
                        twist.linear.x = -self.max_linear_speed
                        twist.angular.z = 0.0
                    elif gesture == 'LEFT':
                        twist.linear.x = 0.0
                        twist.angular.z = self.max_angular_speed
                    elif gesture == 'RIGHT':
                        twist.linear.x = 0.0
                        twist.angular.z = -self.max_angular_speed
                    else:
                        # In dead zone - stop
                        self.finger_positions.clear()
            else:
                # Not pointing - clear circle detection
                self.finger_positions.clear()
            
            # Debug visualization
            if self.debug:
                # Draw index finger tip
                tip = hand_landmarks.landmark[8]
                tip_x = int(tip.x * w)
                tip_y = int(tip.y * h)
                cv2.circle(frame, (tip_x, tip_y), 12, (0, 255, 0), -1)
                cv2.circle(frame, (tip_x, tip_y), 15, (255, 255, 255), 2)
                
                # Draw finger trail for circular motion
                if len(self.finger_positions) > 1:
                    points = [(int(p[0] * w), int(p[1] * h)) for p in self.finger_positions]
                    for i in range(len(points) - 1):
                        cv2.line(frame, points[i], points[i + 1], (255, 0, 255), 3)
                
                # Draw control zones
                zone_alpha = 0.3
                overlay = frame.copy()
                
                # Dead zone in center
                dead_w = int(w * self.dead_zone)
                dead_h = int(h * self.dead_zone)
                center_x, center_y = w // 2, h // 2
                cv2.rectangle(overlay, 
                            (center_x - dead_w, center_y - dead_h),
                            (center_x + dead_w, center_y + dead_h),
                            (100, 100, 100), -1)
                
                # UP zone (top third)
                up_color = (0, 255, 0) if gesture == 'UP' else (0, 100, 200)
                cv2.rectangle(overlay, (0, 0), (w, int(h * 0.35)), up_color, -1)
                
                # DOWN zone (bottom third)
                down_color = (0, 255, 0) if gesture == 'DOWN' else (0, 100, 200)
                cv2.rectangle(overlay, (0, int(h * 0.65)), (w, h), down_color, -1)
                
                # LEFT zone (left third)
                left_color = (0, 255, 0) if gesture == 'LEFT' else (200, 100, 0)
                cv2.rectangle(overlay, (0, int(h * 0.35)), (int(w * 0.35), int(h * 0.65)), left_color, -1)
                
                # RIGHT zone (right third)
                right_color = (0, 255, 0) if gesture == 'RIGHT' else (200, 100, 0)
                cv2.rectangle(overlay, (int(w * 0.65), int(h * 0.35)), (w, int(h * 0.65)), right_color, -1)
                
                # Blend overlay
                cv2.addWeighted(overlay, 0.3, frame, 0.7, 0, frame)
                
                # Draw zone labels
                cv2.putText(frame, 'FORWARD', (w//2 - 60, 40), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
                cv2.putText(frame, 'BACKWARD', (w//2 - 70, h - 20), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
                cv2.putText(frame, 'LEFT', (30, h//2), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
                cv2.putText(frame, 'RIGHT', (w - 110, h//2), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
                
                # Display current gesture
                if gesture:
                    gesture_color = (255, 0, 255) if 'CIRCLE' in gesture else (0, 255, 0)
                    cv2.putText(frame, f'Action: {gesture}', (10, 30), 
                               cv2.FONT_HERSHEY_SIMPLEX, 0.8, gesture_color, 2)
                
                # Display pointing status
                pointing_status = 'POINTING' if is_pointing else 'Not pointing - extend index finger'
                pointing_color = (0, 255, 0) if is_pointing else (0, 0, 255)
                cv2.putText(frame, pointing_status, (10, h - 80), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, pointing_color, 2)
                
                # Display velocities
                vel_text = f'Linear: {twist.linear.x:.2f} m/s'
                ang_text = f'Angular: {twist.angular.z:.2f} rad/s'
                
                cv2.putText(frame, vel_text, (10, h - 50), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                cv2.putText(frame, ang_text, (10, h - 20), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        
        else:
            # No hand detected - stop the turtle
            self.finger_positions.clear()
            if self.debug:
                cv2.putText(frame, 'NO HAND DETECTED', (w//2 - 150, h//2), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 3)
                cv2.putText(frame, 'Show your hand with index finger pointing', 
                           (w//2 - 250, h//2 + 40), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        
        # Publish velocity
        self.vel_pub.publish(twist)
        
        # Show debug window
        if self.debug:
            cv2.imshow('Hand Turtle Controller - Position Based', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.get_logger().info('Quitting...')
                rclpy.shutdown()
    
    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HandTurtleController()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

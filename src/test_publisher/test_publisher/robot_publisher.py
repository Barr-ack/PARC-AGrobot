#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan, Imu, NavSatFix, PointCloud2, Image
from nav_msgs.msg import Path
from std_msgs.msg import String

import cv2
from cv_bridge import CvBridge
import numpy as np
from tf_transformations import euler_from_quaternion
from pyproj import Proj
import time
from enum import Enum
import json

class NavigationMode(Enum):
    ROW_FOLLOWING = "row_following"
    GPS_NAVIGATION = "gps_navigation"
    OBSTACLE_AVOIDANCE = "obstacle_avoidance"
    EMERGENCY_STOP = "emergency_stop"

class AvoidanceState(Enum):
    TURN_LEFT = 0
    MOVE_FORWARD = 1
    TURN_RIGHT = 2
    RETURN_TO_PATH = 3

class HybridNavigator(Node):
    def __init__(self):
        super().__init__('hybrid_navigator')
        
        # Declare parameters with defaults
        self.declare_parameter('safe_distance', 0.8)
        self.declare_parameter('max_linear_speed', 0.5)
        self.declare_parameter('max_angular_speed', 0.8)
        self.declare_parameter('waypoint_threshold', 0.5)
        self.declare_parameter('utm_zone', 33)
        self.declare_parameter('crop_detection_threshold', 0.05)
        
        # Get parameters
        self.safe_distance = self.get_parameter('safe_distance').value
        self.max_linear_speed = self.get_parameter('max_linear_speed').value
        self.max_angular_speed = self.get_parameter('max_angular_speed').value
        self.waypoint_threshold = self.get_parameter('waypoint_threshold').value
        self.utm_zone = self.get_parameter('utm_zone').value
        self.crop_threshold = self.get_parameter('crop_detection_threshold').value

        # Publishers
        self.cmd_vel_publisher = self.create_publisher(
            Twist, '/robot_base_controller/cmd_vel_unstamped', 10)
        self.path_publisher = self.create_publisher(Path, '/robot_path', 10)
        self.status_publisher = self.create_publisher(String, '/navigation_status', 10)
        
        # Initialize path message
        self.path_msg = Path()
        self.path_msg.header.frame_id = "map"

        # Sensor subscriptions
        self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.create_subscription(Image, '/left_camera/image_raw', self.left_camera_callback, 10)
        self.create_subscription(Image, '/right_camera/image_raw', self.right_camera_callback, 10)
        self.create_subscription(PointCloud2, '/zed2/point_cloud/cloud_registered', self.zed_callback, 10)
        self.create_subscription(NavSatFix, '/gps/fix', self.gps_callback, 10)
        self.create_subscription(Imu, '/imu', self.imu_callback, 10)

        # Computer vision bridge
        self.bridge = CvBridge()
        
        # Sensor data and states
        self.left_crop_score = 0.0
        self.right_crop_score = 0.0
        self.crop_confidence = 0.0
        
        # Obstacle detection
        self.obstacle_detected = False
        self.obstacle_distance = float('inf')
        self.lidar_data_valid = False
        
        # Navigation states
        self.current_mode = NavigationMode.ROW_FOLLOWING
        self.avoidance_state = AvoidanceState.TURN_LEFT
        self.avoidance_start_time = None
        self.mode_start_time = time.time()
        
        # GPS and positioning
        self.origin_lat = None
        self.origin_lon = None
        self.proj_utm = Proj(proj='utm', zone=self.utm_zone, ellps='WGS84')
        self.current_position = None
        self.current_heading = None
        self.gps_fix_quality = 0
        self.position_history = []
        
        # Waypoint navigation
        self.waypoints = [
            (5.0, 0.0),   # Enter first row
            (15.0, 0.0),   # End the first row
            (15.0, 2.0),    # Enter second row
            (5.0, 2.0),    # Turn to third row
            (5.0, 4.0),    # End of third row
            (10.0, 6.0)    # target location
        ]
        self.current_waypoint_index = 0
        
        # Performance metrics
        self.distance_traveled = 0.0
        self.last_position_for_distance = None
        self.start_time = time.time()
        
        # Safety and error handling
        self.emergency_stop = False
        self.consecutive_errors = 0
        self.max_consecutive_errors = 5
        
        # Main control timer
        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.status_timer = self.create_timer(1.0, self.publish_status)
        
        self.get_logger().info("Hybrid Navigator initialized")

    def control_loop(self):
        """Main control loop that runs at 10Hz"""
        try:
            if self.emergency_stop:
                self.publish_stop_command()
                return
                
            current_time = self.get_clock().now()
            cmd = Twist()
            
            # State machine for navigation modes
            if self.current_mode == NavigationMode.OBSTACLE_AVOIDANCE:
                cmd = self.handle_obstacle_avoidance(current_time)
            elif self.current_mode == NavigationMode.GPS_NAVIGATION:
                cmd = self.handle_gps_navigation()
            elif self.current_mode == NavigationMode.ROW_FOLLOWING:
                cmd = self.handle_row_following()
            else:
                cmd = Twist()  # Stop for unknown mode
            
            # Safety checks before publishing
            cmd = self.apply_safety_limits(cmd)
            self.cmd_vel_publisher.publish(cmd)
            
            # Update distance traveled
            self.update_distance_traveled()
            
            self.consecutive_errors = 0
            
        except Exception as e:
            self.consecutive_errors += 1
            self.get_logger().error(f"Control loop error: {e}")
            
            if self.consecutive_errors >= self.max_consecutive_errors:
                self.emergency_stop = True
                self.get_logger().error("Too many consecutive errors, stopping robot")

    def handle_obstacle_avoidance(self, current_time):
        """Handle obstacle avoidance behavior"""
        cmd = Twist()
        elapsed_time = (current_time - self.avoidance_start_time).nanoseconds / 1e9
        
        if self.avoidance_state == AvoidanceState.TURN_LEFT:
            cmd.angular.z = self.max_angular_speed * 0.6
            if elapsed_time >= 2.0:
                self.avoidance_state = AvoidanceState.MOVE_FORWARD
                self.avoidance_start_time = current_time
                
        elif self.avoidance_state == AvoidanceState.MOVE_FORWARD:
            cmd.linear.x = self.max_linear_speed * 0.6
            if not self.obstacle_detected or elapsed_time >= 3.0:
                self.avoidance_state = AvoidanceState.TURN_RIGHT
                self.avoidance_start_time = current_time
                
        elif self.avoidance_state == AvoidanceState.TURN_RIGHT:
            cmd.angular.z = -self.max_angular_speed * 0.6
            if elapsed_time >= 2.0:
                self.avoidance_state = AvoidanceState.RETURN_TO_PATH
                self.avoidance_start_time = current_time
                
        elif self.avoidance_state == AvoidanceState.RETURN_TO_PATH:
            cmd.linear.x = self.max_linear_speed * 0.4
            if not self.obstacle_detected:
                self.exit_obstacle_avoidance()
            elif elapsed_time >= 4.0:
                # If still detecting obstacles, switch to GPS mode
                self.exit_obstacle_avoidance(force_gps=True)
        
        return cmd

    def handle_gps_navigation(self):
        """Handle GPS waypoint navigation"""
        cmd = Twist()
        
        if not self.current_position or self.current_heading is None:
            self.get_logger().warn("GPS navigation requires position and heading data")
            return cmd
            
        if self.current_waypoint_index >= len(self.waypoints):
            self.get_logger().info("All waypoints completed!")
            return cmd
            
        target = self.waypoints[self.current_waypoint_index]
        dx = target[0] - self.current_position[0]
        dy = target[1] - self.current_position[1]
        distance_to_target = np.hypot(dx, dy)
        
        if distance_to_target < self.waypoint_threshold:
            self.get_logger().info(f"Reached waypoint {self.current_waypoint_index}: {target}")
            self.current_waypoint_index += 1
            
            # Alternate between row following and GPS navigation
            if self.current_waypoint_index % 2 == 0 and self.current_waypoint_index < len(self.waypoints):
                self.switch_mode(NavigationMode.ROW_FOLLOWING)
            return cmd
            
        # Calculate desired heading and control
        desired_heading = np.arctan2(dy, dx)
        heading_error = self.normalize_angle(desired_heading - self.current_heading)
        
        if abs(heading_error) > 0.15:  # Turn if heading error is significant
            cmd.angular.z = np.clip(heading_error * 1.0, -self.max_angular_speed, self.max_angular_speed)
        else:
            # Move forward with slight heading correction
            cmd.linear.x = self.max_linear_speed * 0.8
            cmd.angular.z = np.clip(heading_error * 0.5, -self.max_angular_speed * 0.3, self.max_angular_speed * 0.3)
        
        return cmd

    def handle_row_following(self):
        """Handle crop row following using computer vision"""
        cmd = Twist()
        
        # Check for obstacles first
        if self.obstacle_detected:
            self.switch_mode(NavigationMode.OBSTACLE_AVOIDANCE)
            return cmd
            
        # Basic forward movement
        cmd.linear.x = self.max_linear_speed
        
        # Steering based on crop detection
        crop_difference = self.left_crop_score - self.right_crop_score
        
        if abs(crop_difference) > self.crop_threshold and self.crop_confidence > 0.3:
            # Proportional steering control
            steering_gain = 0.4
            cmd.angular.z = -steering_gain * crop_difference
            cmd.angular.z = np.clip(cmd.angular.z, -self.max_angular_speed * 0.5, self.max_angular_speed * 0.5)
        
        # Check if we should switch to GPS navigation (end of row detection)
        if self.should_switch_to_gps():
            self.switch_mode(NavigationMode.GPS_NAVIGATION)
            
        return cmd

    def should_switch_to_gps(self):
        """Determine if we should switch from row following to GPS navigation"""
        # Switch based on waypoint progress or low crop confidence
        time_in_mode = time.time() - self.mode_start_time
        
        # If we've been in row following mode for a while and crop confidence is low
        if time_in_mode > 30.0 and self.crop_confidence < 0.2:
            return True
            
        # Or if we're at an odd waypoint index (end of row)
        if self.current_waypoint_index % 2 == 1:
            return True
            
        return False

    def switch_mode(self, new_mode):
        """Switch navigation mode"""
        if new_mode != self.current_mode:
            self.get_logger().info(f"Switching from {self.current_mode.value} to {new_mode.value}")
            self.current_mode = new_mode
            self.mode_start_time = time.time()
            
            if new_mode == NavigationMode.OBSTACLE_AVOIDANCE:
                self.avoidance_state = AvoidanceState.TURN_LEFT
                self.avoidance_start_time = self.get_clock().now()

    def exit_obstacle_avoidance(self, force_gps=False):
        """Exit obstacle avoidance mode"""
        if force_gps:
            self.switch_mode(NavigationMode.GPS_NAVIGATION)
        else:
            # Return to previous mode (usually row following)
            self.switch_mode(NavigationMode.ROW_FOLLOWING)

    def apply_safety_limits(self, cmd):
        """Apply safety limits to velocity commands"""
        # Limit speeds to maximum values
        cmd.linear.x = np.clip(cmd.linear.x, 0.0, self.max_linear_speed)
        cmd.angular.z = np.clip(cmd.angular.z, -self.max_angular_speed, self.max_angular_speed)
        
        # Stop if obstacle is too close
        if self.obstacle_detected and self.obstacle_distance < self.safe_distance * 0.5:
            cmd.linear.x = 0.0
            
        return cmd

    def publish_stop_command(self):
        """Publish stop command"""
        stop_cmd = Twist()
        self.cmd_vel_publisher.publish(stop_cmd)

    def lidar_callback(self, msg):
        """Process LiDAR data for obstacle detection"""
        try:
            # Filter valid ranges
            valid_ranges = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
            
            if valid_ranges:
                self.obstacle_distance = min(valid_ranges)
                self.obstacle_detected = self.obstacle_distance < self.safe_distance
                self.lidar_data_valid = True
            else:
                self.obstacle_detected = False
                self.lidar_data_valid = False
                
        except Exception as e:
            self.get_logger().error(f"LiDAR callback error: {e}")

    def left_camera_callback(self, msg):
        """Process left camera image for crop detection"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.left_crop_score = self.calculate_crop_score(cv_image)
            self.update_crop_confidence()
        except Exception as e:
            self.get_logger().error(f"Left camera error: {e}")

    def right_camera_callback(self, msg):
        """Process right camera image for crop detection"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.right_crop_score = self.calculate_crop_score(cv_image)
            self.update_crop_confidence()
        except Exception as e:
            self.get_logger().error(f"Right camera error: {e}")

    def calculate_crop_score(self, image):
        """Calculate crop row offset score from image"""
        # Convert to HSV for better color segmentation
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # Green color range for crops
        lower_green = np.array([35, 80, 40])
        upper_green = np.array([85, 255, 255])
        mask = cv2.inRange(hsv, lower_green, upper_green)
        
        # Morphological operations to clean up the mask
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # Calculate center of mass
        moments = cv2.moments(mask)
        height, width = mask.shape
        
        if moments['m00'] > 500:  # Minimum area threshold
            center_x = int(moments['m10'] / moments['m00'])
            # Normalize offset to [-1, 1] range
            offset = (center_x - width // 2) / (width // 2)
            return np.clip(offset, -1.0, 1.0)
        
        return 0.0

    def update_crop_confidence(self):
        """Update crop detection confidence based on both cameras"""
        # Simple confidence based on consistency between cameras
        if abs(self.left_crop_score) > 0.1 or abs(self.right_crop_score) > 0.1:
            consistency = 1.0 - abs(self.left_crop_score - self.right_crop_score)
            self.crop_confidence = max(0.0, consistency)
        else:
            self.crop_confidence = 0.0

    def gps_callback(self, msg):
        """Process GPS data"""
        try:
            # Set origin on first GPS fix
            if self.origin_lat is None and msg.status.status >= 0:
                self.origin_lat = msg.latitude
                self.origin_lon = msg.longitude
                self.get_logger().info(f"GPS origin set: {self.origin_lat:.6f}, {self.origin_lon:.6f}")
                return
            
            if self.origin_lat is None:
                return
                
            # Convert to local coordinates
            x, y = self.proj_utm(msg.longitude, msg.latitude)
            x0, y0 = self.proj_utm(self.origin_lon, self.origin_lat)
            local_x = x - x0
            local_y = y - y0
            
            self.current_position = (local_x, local_y)
            self.gps_fix_quality = msg.status.status
            
            # Add to position history
            self.position_history.append((time.time(), local_x, local_y))
            if len(self.position_history) > 100:  # Keep last 100 positions
                self.position_history.pop(0)
            
            # Update path for visualization
            self.update_path_visualization(local_x, local_y)
            
        except Exception as e:
            self.get_logger().error(f"GPS callback error: {e}")

    def update_path_visualization(self, x, y):
        """Update path message for RViz visualization"""
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = "map"
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_msg.poses.append(pose)
        
        # Limit path length for performance
        if len(self.path_msg.poses) > 1000:
            self.path_msg.poses.pop(0)
            
        self.path_publisher.publish(self.path_msg)

    def imu_callback(self, msg):
        """Process IMU data for heading"""
        try:
            quaternion = [msg.orientation.x, msg.orientation.y, 
                         msg.orientation.z, msg.orientation.w]
            _, _, yaw = euler_from_quaternion(quaternion)
            self.current_heading = yaw
        except Exception as e:
            self.get_logger().error(f"IMU callback error: {e}")

    def zed_callback(self, msg):
        """Process ZED point cloud data (placeholder for future features)"""
        # TODO: Implement advanced obstacle detection using point cloud
        pass

    def update_distance_traveled(self):
        """Update total distance traveled"""
        if self.current_position and self.last_position_for_distance:
            dx = self.current_position[0] - self.last_position_for_distance[0]
            dy = self.current_position[1] - self.last_position_for_distance[1]
            distance = np.hypot(dx, dy)
            self.distance_traveled += distance
            
        self.last_position_for_distance = self.current_position

    def publish_status(self):
        """Publish navigation status information"""
        status = {
            'mode': self.current_mode.value,
            'waypoint_index': self.current_waypoint_index,
            'total_waypoints': len(self.waypoints),
            'distance_traveled': round(self.distance_traveled, 2),
            'obstacle_detected': self.obstacle_detected,
            'crop_confidence': round(self.crop_confidence, 2),
            'gps_fix_quality': self.gps_fix_quality,
            'emergency_stop': self.emergency_stop
        }
        
        status_msg = String()
        status_msg.data = json.dumps(status)
        self.status_publisher.publish(status_msg)

    @staticmethod
    def normalize_angle(angle):
        """Normalize angle to [-pi, pi] range"""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    
    try:
        navigator = HybridNavigator()
        rclpy.spin(navigator)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        if 'navigator' in locals():
            navigator.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
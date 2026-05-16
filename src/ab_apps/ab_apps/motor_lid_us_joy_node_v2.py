#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, Float32
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist  # <<< ADDED
from motoron import MotoronI2C

class MotorControllerNode(Node):
    def __init__(self):
        super().__init__('motor_controller_node')

        # Initialize Motoron HATs
        self.motoron1 = MotoronI2C(address=0x10)
        self.motoron2 = MotoronI2C(address=0x0f)

        self.motoron1.clear_reset_flag()
        self.motoron2.clear_reset_flag()

        # --- NEW PARAMS FOR TELEOP TWIST ---
        self.declare_parameter('invert_forward_for_cmdvel', True)   # 'i' moves forward
        self.declare_parameter('linear_scale', 200.0)   # Twist linear.x (m/s) -> joystick-ish units
        self.declare_parameter('lateral_scale', 200.0)  # Twist linear.y (m/s) -> joystick-ish units
        self.declare_parameter('rot_scale', 150.0)      # Twist angular.z (rad/s) -> motor units

        # Subscribe to joystick data (unchanged)
        self.joystick_subscription = self.create_subscription(
            Int16MultiArray,
            'joystick_data',
            self.joystick_callback,
            10
        )

        # Subscribe to ultrasonic distance (unchanged)
        self.ultrasonic_subscription = self.create_subscription(
            Float32,
            '/ultrasonic/distance',
            self.ultrasonic_callback,
            10
        )

        # Subscribe to LiDAR scan data (unchanged)
        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback,
            10
        )

        # --- NEW: Subscribe to /cmd_vel from teleop_twist_keyboard ---
        self.cmdvel_subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmdvel_callback,
            10
        )

        # Flags for object detection (unchanged)
        self.lidar_obstacle_detected = False
        self.ultrasonic_obstacle_detected = False

        self.get_logger().info('MotorControllerNode initialized (joystick + teleop_twist_keyboard)')

    def ultrasonic_callback(self, msg):
        """Callback to process ultrasonic distance."""
        distance = msg.data
        if distance < 50.0:  # Stop if an object is within 50 cm
            self.ultrasonic_obstacle_detected = True
            self.get_logger().warn(f'Obstacle detected by Ultrasonic: {distance} cm')
        else:
            self.ultrasonic_obstacle_detected = False
            self.get_logger().warn(f'No Object Ultrasonic: {distance} cm')

    def lidar_callback(self, msg):
        """Callback to process LiDAR data."""
        # Monitor distances in the forward-facing range (160° to 200°)
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment

        # Angles corresponding to 160° to 200°
        start_angle = 2.7925  # 160° in radians
        end_angle = 3.4907    # 200° in radians

        # Calculate indices for the desired range
        start_index = int((start_angle - angle_min) / angle_increment)
        end_index = int((end_angle - angle_min) / angle_increment)

        # Extract the forward range distances, filtering out 'inf'
        forward_range = [
            distance for distance in msg.ranges[start_index:end_index]
            if distance != float('inf')
        ]

        # Log distances for debugging
        if forward_range:
            self.get_logger().info(f'Distances (160° to 200°): {min(forward_range)}')
        else:
            self.get_logger().warn("All LiDAR readings are 'inf'. No obstacles detected.")
            self.lidar_obstacle_detected = False
            return

        # Check for obstacles within 50 cm
        if any(distance < 0.5 for distance in forward_range):
            self.lidar_obstacle_detected = True
            self.get_logger().warn("Obstacle detected by LiDAR. Stopping forward movement.")
        else:
            self.lidar_obstacle_detected = False

    def joystick_callback(self, msg):
        """Callback to process joystick data."""
        # Extract joystick values
        x_value = msg.data[0]
        y_value = msg.data[1]

        # Restrict forward movement if either LiDAR or Ultrasonic detects an obstacle
        if (self.lidar_obstacle_detected or self.ultrasonic_obstacle_detected) and y_value > 0:
            y_value = 0  # Stop forward movement only
            self.get_logger().info('Forward movement restricted due to obstacle.')

        # Map joystick values to motor speeds
        max_speed = 200
        motor1_speed = int((-x_value - y_value))  # Front Left
        motor2_speed = int((x_value - y_value))   # Front Right
        motor3_speed = int((x_value + y_value))   # Back Right
        motor4_speed = int((-x_value + y_value))  # Back Left

        # Clamp motor speeds
        motor1_speed = max(min(motor1_speed, max_speed), -max_speed)
        motor2_speed = max(min(motor2_speed, max_speed), -max_speed)
        motor3_speed = max(min(motor3_speed, max_speed), -max_speed)
        motor4_speed = max(min(motor4_speed, max_speed), -max_speed)

        # Set motor speeds
        self.motoron1.set_speed(1, motor1_speed)
        self.motoron1.set_speed(2, motor2_speed)
        self.motoron2.set_speed(1, motor3_speed)
        self.motoron2.set_speed(2, motor4_speed)

    # --- NEW: /cmd_vel callback (teleop_twist_keyboard) ---
    def cmdvel_callback(self, msg: Twist):
        # Fetch params (once cached would be fine; keep simple/minimal)
        invert = bool(self.get_parameter('invert_forward_for_cmdvel').value)
        lin_scale = float(self.get_parameter('linear_scale').value)
        lat_scale = float(self.get_parameter('lateral_scale').value)
        rot_scale = float(self.get_parameter('rot_scale').value)

        # teleop_twist_keyboard:
        #  - forward 'i' -> linear.x > 0
        #  - strafe left/right -> linear.y
        #  - rotate left/right -> angular.z
        lin_x = msg.linear.x
        lin_y = msg.linear.y
        ang_z = msg.angular.z

        # Map Twist -> our existing x/y convention
        y_value = (-lin_x if invert else lin_x) * lin_scale    # forward/back
        x_value = lin_y * lat_scale                            # strafe
        rot = ang_z * rot_scale                                # rotation term

        # Apply the same forward gating logic as joystick (safety)
        if (self.lidar_obstacle_detected or self.ultrasonic_obstacle_detected) and y_value > 0:
            y_value = 0
            self.get_logger().info('Forward movement restricted due to obstacle. (/cmd_vel)')

        # Compute motor speeds (include rotation term)
        max_speed = 200
        motor1_speed = int((-x_value - y_value - rot))  # Front Left
        motor2_speed = int(( x_value - y_value + rot))  # Front Right
        motor3_speed = int(( x_value + y_value - rot))  # Back Right
        motor4_speed = int((-x_value + y_value + rot))  # Back Left

        # Clamp
        motor1_speed = max(min(motor1_speed, max_speed), -max_speed)
        motor2_speed = max(min(motor2_speed, max_speed), -max_speed)
        motor3_speed = max(min(motor3_speed, max_speed), -max_speed)
        motor4_speed = max(min(motor4_speed, max_speed), -max_speed)

        # Set motor speeds
        self.motoron1.set_speed(1, motor1_speed)
        self.motoron1.set_speed(2, motor2_speed)
        self.motoron2.set_speed(1, motor3_speed)
        self.motoron2.set_speed(2, motor4_speed)

    def destroy_node(self):
        # Stop all motors
        self.motoron1.set_speed(1, 0)
        self.motoron1.set_speed(2, 0)
        self.motoron2.set_speed(1, 0)   
        self.motoron2.set_speed(2, 0)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = MotorControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

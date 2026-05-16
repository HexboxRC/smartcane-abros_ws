#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray
from geometry_msgs.msg import Twist  # Import for Twist messages
from motoron import MotoronI2C

class MotorControllerNode(Node):
    def __init__(self):
        super().__init__('motor')
        #super().__init__('motor_controller_node')
        # Initialize Motoron HATs with different I2C addresses
        self.motoron1 = MotoronI2C(address=0x10)
        self.motoron2 = MotoronI2C(address=0x0f)

        self.motoron1.clear_reset_flag()
        self.motoron2.clear_reset_flag()

        # Subscribe to joystick data topic
        self.subscription = self.create_subscription(
            Int16MultiArray,
            'joystick_data',
            self.joystick_callback,
            10)
        
         # Subscribe to /cmd_vel for teleop_twist_keyboard
        self.teleop_subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.teleop_callback,
            10)
        
        self.get_logger().info('MotorControllerNode initialized')

    def joystick_callback(self, msg):
        # Extract joystick values from the message
        x_value = msg.data[0]
        y_value = msg.data[1]
        sw_value = msg.data[2]

        # Map joystick values to motor speeds
        ##max_speed = 200  # Adjust this value as needed
        
        #linear_x = (y_value - 128) / 128.0  # Normalize y_value (-1 to 1)
        #linear_y = (x_value - 128) / 128.0  # Normalize x_value (-1 to 1)
        
        linear_x = x_value
        linear_y = y_value
        angular_z = 0  # Set angular_z to 0 (you can modify this if needed)
        
        
        #works fwd and back -- not lef right swapped  
        self.motor1_speed = int((-linear_x - linear_y))
        self.motor2_speed = int((linear_x - linear_y))
        self.motor3_speed = int((linear_x + linear_y))
        self.motor4_speed = int((-linear_x + linear_y))

        self.set_motor_speeds()

    def teleop_callback(self, msg):
        # Extract linear and angular velocities
        linear_x = msg.linear.x  # Forward/backward
        angular_z = msg.angular.z  # Rotation (left/right)

        # Mecanum wheel calculations (simplified for forward/backward and rotation)
        max_speed = 200  # Adjust as needed

        # Calculate motor speeds for forward/backward movement
        motor1_speed_linear = int(linear_x * max_speed)
        motor2_speed_linear = int(linear_x * max_speed)
        motor3_speed_linear = int(-linear_x * max_speed)  # Opposite direction for back wheels
        motor4_speed_linear = int(-linear_x * max_speed)  # Opposite direction for back wheels

        # Calculate motor speeds for rotation
        motor1_speed_angular = int(-angular_z * max_speed)
        motor2_speed_angular = int(angular_z * max_speed)
        motor3_speed_angular = int(-angular_z * max_speed)
        motor4_speed_angular = int(angular_z * max_speed)

        # Combine linear and angular speeds
        self.motor1_speed = motor1_speed_linear + motor1_speed_angular
        self.motor2_speed = motor2_speed_linear + motor2_speed_angular
        self.motor3_speed = motor3_speed_linear + motor3_speed_angular
        self.motor4_speed = motor4_speed_linear + motor4_speed_angular

        self.set_motor_speeds() 

    def set_motor_speeds(self):
        
        max_speed = 200
        # Clamp motor speeds to the allowed range
        self.motor1_speed = max(min( self.motor1_speed, max_speed), -max_speed)
        self.motor2_speed = max(min( self.motor2_speed, max_speed), -max_speed)
        self.motor3_speedd = max(min( self.motor3_speed, max_speed), -max_speed)
        self.motor4_speed = max(min( self.motor4_speed, max_speed), -max_speed)

        # Set motor speeds
        self.motoron1.set_speed(1, self.motor1_speed)  # Motor 1 on HAT 1
        self.motoron1.set_speed(2, self.motor2_speed)  # Motor 2 on HAT 1
        self.motoron2.set_speed(1, self.motor3_speed)  # Motor 1 on HAT 2
        self.motoron2.set_speed(2, self.motor4_speed)  # Motor 2 on HAT 2

        #self.get_logger().info(f'{'\n'}M1--- W1:{ self.motor1_speed} W2:{ self.motor2_speed} {'\n'} M2---W1:{ self.motor3_speed}, W2:{ self.motor4_speed}')
        self.get_logger().info(f'M1-W1:{ self.motor1_speed} W2:{ self.motor2_speed} M2-W1:{ self.motor3_speed}, W2:{ self.motor4_speed}')

    def destroy_node(self):
        # Stop all motors when destroying the node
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

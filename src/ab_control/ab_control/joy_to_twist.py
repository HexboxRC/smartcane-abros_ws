#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray
from geometry_msgs.msg import Twist

class JoyToTwist(Node):
    def __init__(self):
        super().__init__('joy_to_twist')
        self.declare_parameter('scale_lin', 0.5)  # m/s at full deflection
        self.declare_parameter('scale_ang', 1.0)  # rad/s
        self.scale_lin = float(self.get_parameter('scale_lin').value)
        self.scale_ang = float(self.get_parameter('scale_ang').value)
        self.sub = self.create_subscription(Int16MultiArray, 'joystick_data', self.cb, 10)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

    def cb(self, msg):
        x = float(msg.data[0]) / 32767.0  # assume -32767..+32767
        y = float(msg.data[1]) / 32767.0
        t = Twist()
        t.linear.x  =  y * self.scale_lin
        t.angular.z = -x * self.scale_ang
        self.pub.publish(t)

def main():
    rclpy.init()
    rclpy.spin(JoyToTwist())
    rclpy.shutdown()

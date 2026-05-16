#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import RPi.GPIO as GPIO
import time

class UltrasonicNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_node')
        GPIO.setmode(GPIO.BCM)
        self.TRIG = 23
        self.ECHO = 24
        GPIO.setup(self.TRIG, GPIO.OUT)
        GPIO.setup(self.ECHO, GPIO.IN)

        # Publisher for ultrasonic distance
        self.publisher_ = self.create_publisher(Float32, '/ultrasonic/distance', 10)
        self.timer = self.create_timer(0.5, self.read_distance)
        self.get_logger().info('UltrasonicNode initialized')

    def read_distance(self):
        # Ensure trigger is low
        GPIO.output(self.TRIG, False)
        time.sleep(0.1)

        # Send 10us pulse to trigger
        GPIO.output(self.TRIG, True)
        time.sleep(0.00001)
        GPIO.output(self.TRIG, False)

        # Measure time of pulse
        try:
            while GPIO.input(self.ECHO) == 0:
                pulse_start = time.time()
            while GPIO.input(self.ECHO) == 1:
                pulse_end = time.time()

            pulse_duration = pulse_end - pulse_start

            # Calculate distance
            distance = pulse_duration * 17150  # Speed of sound: 34300 cm/s divided by 2
            distance = round(distance, 2)

            # Publish distance
            msg = Float32()
            msg.data = distance
            self.publisher_.publish(msg)
            self.get_logger().info(f'Distance: {distance} cm')
        except Exception as e:
            self.get_logger().error(f"Error measuring distance: {e}")

    def destroy_node(self):
        GPIO.cleanup()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

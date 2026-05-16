import smbus2 as smbus
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray
import RPi.GPIO as GPIO

class JoystickControllerNode(Node):
    def __init__(self):
        super().__init__('joystick_controller_node')
        self.publisher_ = self.create_publisher(Int16MultiArray, 'joystick_data', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)  # Publish data at 10Hz
        self.bus = smbus.SMBus(1)
        self.PCF8591_ADDRESS = 0x48
        self.get_logger().info('JoystickControllerNode initialized')

        # Initialize GPIO for the joystick switch using BOARD numbering.
        GPIO.setmode(GPIO.BOARD)
        # Configure GPIO pin 37 as input with an internal pull-up resistor.
        GPIO.setup(37, GPIO.IN, pull_up_down=GPIO.PUD_UP)

    def read_analog(self, channel):
        if channel < 0 or channel > 3:
            return -1
        self.bus.write_byte(self.PCF8591_ADDRESS, channel)
        self.bus.read_byte(self.PCF8591_ADDRESS)  # Dummy read to trigger ADC
        return self.bus.read_byte(self.PCF8591_ADDRESS)

    def map_value(self, input_value, input_min, input_max, output_min, output_max):
        # Clamping the input_value to be within the expected range
        input_value = max(min(input_value, input_max), input_min)
        return ((input_value - input_min) / (input_max - input_min)) * (output_max - output_min) + output_min

    def timer_callback(self):
        x_value = self.read_analog(0)
        y_value = self.read_analog(1)
        #sw_value = self.read_analog(2)
        # Remove the ADC reading for the switch; we now read it from GPIO.
        # Read the digital state from GPIO pin 37.
        sw_gpio = GPIO.input(37)
        # With an internal pull-up, GPIO.HIGH means not pressed, GPIO.LOW means pressed.
        # Convert to a binary value: 1 if pressed, 0 if not pressed.
        sw_value = 1 if sw_gpio == GPIO.LOW else 0

        # Map X value to motor speed range (-200 to 200)
        if 135 <= x_value <= 160:
            mapped_x = 0
        elif x_value < 135:
            mapped_x = self.map_value(x_value, 15, 135, -200, 0)
        else:  # x_value > 160
            mapped_x = self.map_value(x_value, 160, 250, 0, 200)

        # Map Y value to motor speed range (-200 to 200)
        if 200 <= y_value <= 210:
            mapped_y = 0
        elif y_value < 200:
            mapped_y = self.map_value(y_value, 10, 200, -200, 0)
        else:  # y_value > 210
            mapped_y = self.map_value(y_value, 210, 255, 0, 200)

        # Create message and publish
        msg = Int16MultiArray()
        msg.data = [int(mapped_x), int(mapped_y), sw_value]
        self.publisher_.publish(msg)
        self.get_logger().info(f'Joystick X: {int(mapped_x)}, Y: {int(mapped_y)}, Switch: {sw_value}')

    def destroy_node(self):
        # Cleanup GPIO on shutdown.
        GPIO.cleanup()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = JoystickControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

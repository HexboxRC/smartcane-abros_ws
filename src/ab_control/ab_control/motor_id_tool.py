import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import time

class MotorIdTool(Node):
    def __init__(self):
        super().__init__('motor_id_tool')
        # We publish to the topic your motor_tel_node or hardware driver uses
        # Assuming your hardware node expects a Float64MultiArray of [fl, fr, bl, br]
        self.publisher_ = self.create_publisher(Float64MultiArray, '/cmd_motor_speeds', 10)
        
    def test_sequence(self):
        wheels = ["FRONT LEFT", "FRONT RIGHT", "BACK LEFT", "BACK RIGHT"]
        
        for i in range(4):
            print(f"\n--- TESTING WHEEL: {wheels[i]} ---")
            print("Action: Spinning for 3 seconds...")
            
            msg = Float64MultiArray()
            speeds = [0.0, 0.0, 0.0, 0.0]
            speeds[i] = 150.0 # Moderate speed
            msg.data = speeds
            
            # Send command for 3 seconds
            end_time = time.time() + 3
            while time.time() < end_time:
                self.publisher_.publish(msg)
                time.sleep(0.1)
                
            # Stop
            msg.data = [0.0, 0.0, 0.0, 0.0]
            self.publisher_.publish(msg)
            print(f"STOPPED. Did the physical {wheels[i]} move?")
            input("Press Enter to test next wheel...")

def main():
    rclpy.init()
    node = MotorIdTool()
    node.test_sequence()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
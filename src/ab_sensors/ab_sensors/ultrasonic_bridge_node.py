import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Float32
from sensor_msgs.msg import Range

class UltraBridge(Node):
    def __init__(self):
        super().__init__('ultrasonic_bridge')
        self.declare_parameter('frame_id', 'ultrasonic_front')
        self.declare_parameter('scale', 'cm')   # 'cm' or 'm'
        self.frame_id = self.get_parameter('frame_id').value
        self.scale = self.get_parameter('scale').value

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )

        self.sub = self.create_subscription(
            Float32, 'ultrasonic/distance', self.cb, sensor_qos
        )
        self.pub = self.create_publisher(Range, 'ultrasonic/front', sensor_qos)

        # Static metadata (tweak as needed)
        self.fov = 0.52
        self.min_r = 0.02
        self.max_r = 4.0

    def to_meters(self, v):
        if self.scale.lower() == 'cm':
            return float(v) / 100.0
        return float(v)

    def clamp(self, x, lo, hi):
        return lo if x < lo else hi if x > hi else x

    def cb(self, msg: Float32):
        rng_m = self.to_meters(msg.data)
        out = Range()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = self.fov
        out.min_range = self.min_r
        out.max_range = self.max_r
        out.range = self.clamp(rng_m, out.min_range, out.max_range)
        self.pub.publish(out)

def main():
    rclpy.init()
    rclpy.spin(UltraBridge())
    rclpy.shutdown()

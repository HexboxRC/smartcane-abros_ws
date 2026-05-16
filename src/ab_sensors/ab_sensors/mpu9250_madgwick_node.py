import math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Imu

from mpu9250_jmdev.mpu_9250_i2c import MPU9250
from ahrs.filters import Madgwick
import numpy as np

G = 9.80665
DEG2RAD = math.pi/180.0

class MPU9250MadgwickNode(Node):
    def __init__(self):
        super().__init__('mpu9250_madgwick_node')
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('addr', 0x68)   # 0x69 if AD0 is HIGH
        self.frame_id = self.get_parameter('frame_id').value
        self.rate_hz  = float(self.get_parameter('rate_hz').value)
        self.addr     = int(self.get_parameter('addr').value)

        # Sensor init (I²C on /dev/i2c-1)
        self.mpu = MPU9250(
            address=self.addr,
            bus=1,
            gfs=0, afs=0, mfs=0  # defaults (±250 dps, ±2g, ±16uT)
        )
        self.mpu.configure()  # sets up AK8963 passthrough etc.

        # Filter
        self.sample_period = 1.0/max(self.rate_hz, 1.0)
        self.filter = Madgwick(sampleperiod=self.sample_period, beta=0.1)
        self.q = np.array([1.0, 0.0, 0.0, 0.0])  # w,x,y,z

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=20
        )
        self.pub = self.create_publisher(Imu, 'imu/data', qos)
        self.timer = self.create_timer(self.sample_period, self.tick)
        self.get_logger().info(f"MPU9250 ready @ {self.rate_hz:.1f} Hz (addr=0x{self.addr:02X})")

    def tick(self):
        try:
            # Read sensors: accel[g], gyro[deg/s], mag[uT]
            ax, ay, az = self.mpu.readAccelerometerMaster()  # g
            gx, gy, gz = self.mpu.readGyroscopeMaster()      # deg/s
            mx, my, mz = self.mpu.readMagnetometerMaster()   # uT

            # Units
            ax_mps2, ay_mps2, az_mps2 = ax*G, ay*G, az*G
            gx_r, gy_r, gz_r = gx*DEG2RAD, gy*DEG2RAD, gz*DEG2RAD

            # Madgwick expects NED by default; our frame is ENU.
            # Many projects use it directly and accept a constant offset.
            # We'll feed as-is for now (works fine for SLAM yaw), tune later.

            self.q = self.filter.updateMARG(
                self.q,
                np.array([gx_r, gy_r, gz_r]),
                np.array([ax, ay, az]),           # Madgwick expects accel in g
                np.array([mx, my, mz])
            )

            # Publish
            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id

            # q = [w,x,y,z]
            w,x,y,z = self.q
            msg.orientation.x = float(x)
            msg.orientation.y = float(y)
            msg.orientation.z = float(z)
            msg.orientation.w = float(w)
            msg.orientation_covariance = [0.03,0,0, 0,0.03,0, 0,0,0.07]

            msg.angular_velocity.x = float(gx_r)
            msg.angular_velocity.y = float(gy_r)
            msg.angular_velocity.z = float(gz_r)
            msg.angular_velocity_covariance = [0.02,0,0, 0,0.02,0, 0,0,0.02]

            msg.linear_acceleration.x = float(ax_mps2)
            msg.linear_acceleration.y = float(ay_mps2)
            msg.linear_acceleration.z = float(az_mps2)
            msg.linear_acceleration_covariance = [0.05,0,0, 0,0.05,0, 0,0,0.05]

            self.pub.publish(msg)

        except Exception as e:
            self.get_logger().throttle(2000.0).warn(f"IMU read error: {e}")

def main():
    rclpy.init()
    rclpy.spin(MPU9250MadgwickNode())
    rclpy.shutdown()

import rclpy, time
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Imu
import os
os.makedirs(os.path.expanduser("~/.config/RTIMULib"), exist_ok=True)
import RTIMU
s = RTIMU.Settings("RTIMULib")   # will use ~/.config/RTIMULib/RTIMULib.ini
imu = RTIMU.RTIMU(s)

class MPU9250Node(Node):
    def __init__(self):
        super().__init__('mpu9250_node')
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate_hz', 50.0)
        self.frame_id = self.get_parameter('frame_id').value
        rate = float(self.get_parameter('rate_hz').value)

        # RTIMULib settings file (auto in ~/.config/RTIMULib/)
        settings_file = "RTIMULib"
        s = RTIMU.Settings(settings_file)
        self.imu = RTIMU.RTIMU(s)
        if not self.imu.IMUInit():
            raise RuntimeError("MPU9250 init failed (check wiring/address)")

        # enable sensors + fusion aggressiveness
        self.imu.setSlerpPower(0.02)
        self.imu.setGyroEnable(True)
        self.imu.setAccelEnable(True)
        self.imu.setCompassEnable(True)  # AK8963

        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=20)
        self.pub = self.create_publisher(Imu, 'imu/data', qos)
        self.dt = max(1.0/rate, 0.005)
        self.timer = self.create_timer(self.dt, self.tick)

    def tick(self):
        if not self.imu.IMURead():
            return
        data = self.imu.getIMUData()   # dict with fusionQPose, gyro, accel
        q = data.get('fusionQPose')    # (w, x, y, z)
        g = data.get('gyro')           # (x, y, z) rad/s
        a = data.get('accel')          # (x, y, z) g -> RTIMULib already in g? convert to m/s^2 if needed

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        if q:
            w, x, y, z = q
            msg.orientation.x = float(x); msg.orientation.y = float(y)
            msg.orientation.z = float(z); msg.orientation.w = float(w)
            msg.orientation_covariance = [0.02,0,0, 0,0.02,0, 0,0,0.05]
        else:
            msg.orientation_covariance[0] = -1.0

        if g:
            msg.angular_velocity.x = float(g[0])
            msg.angular_velocity.y = float(g[1])
            msg.angular_velocity.z = float(g[2])
            msg.angular_velocity_covariance = [0.02,0,0, 0,0.02,0, 0,0,0.02]
        else:
            msg.angular_velocity_covariance[0] = -1.0

        if a:
            # RTIMULib returns accel in g; convert to m/s^2
            g_const = 9.80665
            msg.linear_acceleration.x = float(a[0])*g_const
            msg.linear_acceleration.y = float(a[1])*g_const
            msg.linear_acceleration.z = float(a[2])*g_const
            msg.linear_acceleration_covariance = [0.04,0,0, 0,0.04,0, 0,0,0.04]
        else:
            msg.linear_acceleration_covariance[0] = -1.0

        self.pub.publish(msg)

def main():
    rclpy.init()
    rclpy.spin(MPU9250Node())
    rclpy.shutdown()

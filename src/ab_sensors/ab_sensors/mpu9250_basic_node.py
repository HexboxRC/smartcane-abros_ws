#!/usr/bin/env python3
import struct, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Imu

try:
    # smbus2 is usually present as 'smbus' on Ubuntu
    import smbus2 as smbus
except Exception:
    import smbus

# MPU-9250 I2C addresses
MPU_ADDR = 0x68  # AD0=LOW (use 0x69 if AD0=HIGH)

# Registers
PWR_MGMT_1      = 0x6B
SMPLRT_DIV      = 0x19
CONFIG          = 0x1A
GYRO_CONFIG     = 0x1B
ACCEL_CONFIG    = 0x1C
ACCEL_CONFIG2   = 0x1D
INT_PIN_CFG     = 0x37
INT_ENABLE      = 0x38
ACCEL_XOUT_H    = 0x3B
GYRO_XOUT_H     = 0x43
WHO_AM_I        = 0x75

# Sensitivity (±2g, ±250 dps)
ACCEL_SENS_2G = 16384.0       # LSB/g
GYRO_SENS_250 = 131.0         # LSB/(°/s)
G = 9.80665
DEG2RAD = math.pi/180.0

def _read16s(buf, idx):
    val = struct.unpack('>h', bytes(buf[idx:idx+2]))[0]
    return val

class MPU9250Basic(Node):
    def __init__(self):
        super().__init__('mpu9250_basic_node')
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('addr', 0x68)
        self.frame_id = self.get_parameter('frame_id').value
        self.rate_hz  = float(self.get_parameter('rate_hz').value)
        self.addr     = int(self.get_parameter('addr').value)

        # I2C
        self.bus = smbus.SMBus(1)

        # Init device
        who = self.bus.read_byte_data(self.addr, WHO_AM_I)
        if who not in (0x71, 0x73):  # 0x71=MPU9250, 0x73=MPU9255
            self.get_logger().warn(f"Unexpected WHO_AM_I=0x{who:02X} (addr=0x{self.addr:02X})")

        # Wake up & basic config
        self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0x00)     # clear sleep
        time.sleep(0.05)
        self.bus.write_byte_data(self.addr, SMPLRT_DIV, 0x04)     # ~200 Hz/(1+4)=40Hz base (we’ll poll anyway)
        self.bus.write_byte_data(self.addr, CONFIG, 0x03)         # DLPF ~44Hz
        self.bus.write_byte_data(self.addr, GYRO_CONFIG, 0x00)    # ±250 dps
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG, 0x00)   # ±2 g
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG2, 0x03)  # Accel DLPF ~44Hz
        self.bus.write_byte_data(self.addr, INT_ENABLE, 0x00)

        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=20)
        self.pub = self.create_publisher(Imu, 'imu/data', qos)

        period = 1.0/max(self.rate_hz, 1.0)
        self.timer = self.create_timer(period, self.tick)
        self.get_logger().info(f"MPU9250 basic node @ {self.rate_hz:.1f} Hz on 0x{self.addr:02X}")

    def tick(self):
        # Read accel (6 bytes) + temp (2) + gyro (6) = 14 bytes from ACCEL_XOUT_H
        try:
            data = self.bus.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
        except Exception as e:
            self.get_logger().throttle(2000.0).warn(f"I2C read error: {e}")
            return

        ax = _read16s(data, 0) / ACCEL_SENS_2G
        ay = _read16s(data, 2) / ACCEL_SENS_2G
        az = _read16s(data, 4) / ACCEL_SENS_2G
        gx = _read16s(data, 8) / GYRO_SENS_250
        gy = _read16s(data,10) / GYRO_SENS_250
        gz = _read16s(data,12) / GYRO_SENS_250

        # Convert units
        ax_mps2, ay_mps2, az_mps2 = ax*G, ay*G, az*G
        gx_r, gy_r, gz_r = gx*DEG2RAD, gy*DEG2RAD, gz*DEG2RAD

        # Publish IMU (no orientation fusion here; orientation marked unavailable)
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        # No orientation yet (we’ll add filter later)
        msg.orientation_covariance[0] = -1.0

        msg.angular_velocity.x = gx_r
        msg.angular_velocity.y = gy_r
        msg.angular_velocity.z = gz_r
        msg.angular_velocity_covariance = [0.02,0,0, 0,0.02,0, 0,0,0.02]

        msg.linear_acceleration.x = ax_mps2
        msg.linear_acceleration.y = ay_mps2
        msg.linear_acceleration.z = az_mps2
        msg.linear_acceleration_covariance = [0.05,0,0, 0,0.05,0, 0,0,0.05]

        self.pub.publish(msg)

def main():
    rclpy.init()
    rclpy.spin(MPU9250Basic())
    rclpy.shutdown()

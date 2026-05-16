#!/usr/bin/env python3
import struct, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Imu

try:
    import smbus2 as smbus
except Exception:
    import smbus

MPU_ADDR=0x68; PWR_MGMT_1=0x6B; SMPLRT_DIV=0x19; CONFIG=0x1A; GYRO_CONFIG=0x1B
ACCEL_CONFIG=0x1C; ACCEL_CONFIG2=0x1D; ACCEL_XOUT_H=0x3B; WHO_AM_I=0x75
ACCEL_SENS_2G=16384.0; GYRO_SENS_250=131.0; G=9.80665; DEG2RAD=math.pi/180.0

def _i16(buf,i): return struct.unpack('>h', bytes(buf[i:i+2]))[0]

class MadgwickIMU:
    def __init__(self, beta=0.1, dt=0.02): self.beta=beta; self.dt=dt; self.q=[1.0,0.0,0.0,0.0]
    def updateIMU(self, gx, gy, gz, ax, ay, az):
        # gx,gy,gz rad/s; ax,ay,az in g; implementation adapted (compact) from original algorithm
        q1,q2,q3,q4 = self.q
        # normalize accel
        norm = math.sqrt(ax*ax+ay*ay+az*az)
        if norm < 1e-6: return self.q
        ax,ay,az = ax/norm, ay/norm, az/norm
        # auxiliary vars
        _2q1=2*q1; _2q2=2*q2; _2q3=2*q3; _2q4=2*q4
        _4q1=4*q1; _4q2=4*q2; _4q3=4*q3; _8q2=8*q2; _8q3=8*q3
        q1q1=q1*q1; q2q2=q2*q2; q3q3=q3*q3; q4q4=q4*q4
        # gradient descent step
        s1 = _4q1*q3q3 + _2q3*ax + _4q1*q2q2 - _2q2*ay
        s2 = _4q2*q4q4 - _2q4*ax + 4*q1q1*q2 - _2q1*ay - _4q2 + _8q2*q2q2 + _8q2*q3q3 + _4q2*az
        s3 = 4*q1q1*q3 + _2q1*ax + _4q3*q4q4 - _2q4*ay - _4q3 + _8q3*q2q2 + _8q3*q3q3 + _4q3*az
        s4 = 4*q2q2*q4 - _2q2*ax + 4*q3q3*q4 - _2q3*ay
        norm = math.sqrt(s1*s1 + s2*s2 + s3*s3 + s4*s4)
        if norm > 1e-9: s1,s2,s3,s4 = s1/norm, s2/norm, s3/norm, s4/norm
        # rate of change
        qDot1 = 0.5*(-q2*gx - q3*gy - q4*gz) - self.beta*s1
        qDot2 = 0.5*( q1*gx + q3*gz - q4*gy) - self.beta*s2
        qDot3 = 0.5*( q1*gy - q2*gz + q4*gx) - self.beta*s3
        qDot4 = 0.5*( q1*gz + q2*gy - q3*gx) - self.beta*s4
        # integrate
        q1 += qDot1*self.dt; q2 += qDot2*self.dt; q3 += qDot3*self.dt; q4 += qDot4*self.dt
        # normalize q
        norm = math.sqrt(q1*q1+q2*q2+q3*q3+q4*q4)
        self.q = [q1/norm, q2/norm, q3/norm, q4/norm]
        return self.q

class MPU9250Fused(Node):
    def __init__(self):
        super().__init__('mpu9250_fused_node')
        self.declare_parameter('frame_id','imu_link')
        self.declare_parameter('rate_hz',50.0)
        self.declare_parameter('addr',0x68)
        self.frame_id=self.get_parameter('frame_id').value
        self.rate=float(self.get_parameter('rate_hz').value)
        self.addr=int(self.get_parameter('addr').value)

        self.bus=smbus.SMBus(1)
        who=self.bus.read_byte_data(self.addr, WHO_AM_I)
        if who not in (0x71,0x73): self.get_logger().warn(f"WHO_AM_I=0x{who:02X}")

        self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0x00); time.sleep(0.05)
        self.bus.write_byte_data(self.addr, SMPLRT_DIV, 0x04)
        self.bus.write_byte_data(self.addr, CONFIG, 0x03)
        self.bus.write_byte_data(self.addr, GYRO_CONFIG, 0x00)
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG, 0x00)
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG2, 0x03)

        self.filter = MadgwickIMU(beta=0.1, dt=1.0/max(self.rate,1.0))

        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=20)
        self.pub=self.create_publisher(Imu,'imu/data',qos)
        self.timer=self.create_timer(1.0/max(self.rate,1.0), self.tick)
        self.get_logger().info(f"MPU9250 fused @ {self.rate:.1f} Hz on 0x{self.addr:02X}")

    def tick(self):
        try:
            d=self.bus.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
        except Exception as e:
            self.get_logger().throttle(2000.0).warn(f"I2C read error: {e}")
            return
        ax=_i16(d,0)/ACCEL_SENS_2G; ay=_i16(d,2)/ACCEL_SENS_2G; az=_i16(d,4)/ACCEL_SENS_2G
        gx=_i16(d,8)/GYRO_SENS_250; gy=_i16(d,10)/GYRO_SENS_250; gz=_i16(d,12)/GYRO_SENS_250
        gx_r,gy_r,gz_r = gx*DEG2RAD, gy*DEG2RAD, gz*DEG2RAD

        # Madgwick IMU update uses accel in g
        q = self.filter.updateIMU(gx_r, gy_r, gz_r, ax, ay, az)
        w,x,y,z = q

        msg=Imu()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id=self.frame_id
        msg.orientation.x=x; msg.orientation.y=y; msg.orientation.z=z; msg.orientation.w=w
        msg.orientation_covariance=[0.05,0,0, 0,0.05,0, 0,0,0.08]

        msg.angular_velocity.x=gx_r; msg.angular_velocity.y=gy_r; msg.angular_velocity.z=gz_r
        msg.angular_velocity_covariance=[0.03,0,0, 0,0.03,0, 0,0,0.03]

        msg.linear_acceleration.x=ax*G; msg.linear_acceleration.y=ay*G; msg.linear_acceleration.z=az*G
        msg.linear_acceleration_covariance=[0.06,0,0, 0,0.06,0, 0,0,0.06]

        self.pub.publish(msg)

def main():
    rclpy.init()
    rclpy.spin(MPU9250Fused())
    rclpy.shutdown()

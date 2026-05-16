#!/usr/bin/env python3
# Full MARG fusion for MPU-9250 (gyro+accel+mag via AK8963) with Madgwick
import struct, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Imu

try:
    import smbus2 as smbus
except Exception:
    import smbus

# MPU-9250 (primary)
MPU_ADDR        = 0x68       # 0x69 if AD0=HIGH
PWR_MGMT_1      = 0x6B
SMPLRT_DIV      = 0x19
CONFIG          = 0x1A
GYRO_CONFIG     = 0x1B
ACCEL_CONFIG    = 0x1C
ACCEL_CONFIG2   = 0x1D
INT_PIN_CFG     = 0x37
INT_ENABLE      = 0x38
USER_CTRL       = 0x6A
ACCEL_XOUT_H    = 0x3B
WHO_AM_I        = 0x75

# AK8963 (magnetometer on the MPU-9250 die)
AK8963_ADDR     = 0x0C
AK_WHO_AM_I     = 0x00       # should be 0x48
AK_ST1          = 0x02       # data ready bit[0]
AK_HXL          = 0x03       # HXL, HXH, HYL, HYH, HZL, HZH
AK_ST2          = 0x09       # overflow bit[3]
AK_CNTL1        = 0x0A
AK_CNTL2        = 0x0B
AK_ASAX         = 0x10       # ASAX, ASAY, ASAZ

# constants / scales
ACCEL_SENS_2G   = 16384.0    # LSB/g
GYRO_SENS_250   = 131.0      # LSB/(deg/s)
G               = 9.80665
DEG2RAD         = math.pi/180.0
MAG_SENS_16BIT  = 0.15       # uT per LSB at 16-bit mode

def _i16be(buf, i):  # big-endian 16-bit
    return struct.unpack('>h', bytes(buf[i:i+2]))[0]

def _i16le(buf, i):  # little-endian 16-bit
    return struct.unpack('<h', bytes(buf[i:i+2]))[0]

class MadgwickMARG:
    def __init__(self, beta=0.1, dt=0.02):
        self.beta = beta
        self.dt = dt
        self.q = [1.0, 0.0, 0.0, 0.0]  # w,x,y,z

    def update(self, gx, gy, gz, ax, ay, az, mx, my, mz):
        # Adapted compact Madgwick MARG (expects: gyro rad/s, accel in g, mag any units)
        q1,q2,q3,q4 = self.q
        # normalize accelerometer
        norm = math.sqrt(ax*ax + ay*ay + az*az)
        if norm < 1e-6:
            return self.q
        ax, ay, az = ax/norm, ay/norm, az/norm
        # normalize magnetometer
        norm = math.sqrt(mx*mx + my*my + mz*mz)
        if norm < 1e-6:
            # fallback to IMU-only update if mag missing
            return self.updateIMU(gx, gy, gz, ax, ay, az)
        mx, my, mz = mx/norm, my/norm, mz/norm

        # Reference direction of Earth's magnetic field
        _2q1mx = 2.0*q1*mx
        _2q1my = 2.0*q1*my
        _2q1mz = 2.0*q1*mz
        _2q2mx = 2.0*q2*mx
        hx = mx*(q1*q1 - q2*q2 - q3*q3 + q4*q4) + 2.0*my*(q1*q2 + q3*q4) + 2.0*mz*(q1*q3 - q2*q4)
        hy = 2.0*mx*(q1*q2 - q3*q4) + my*(q2*q2 - q1*q1 + q4*q4 - q3*q3) + 2.0*mz*(q2*q3 + q1*q4)
        _2bx = math.sqrt(hx*hx + hy*hy)
        _2bz = 2.0*mx*(q1*q3 + q2*q4) + 2.0*my*(q3*q4 - q1*q2) + mz*(q1*q1 - q2*q2 - q3*q3 + q4*q4)

        # Gradient descent algorithm corrective step
        s1 = -2.0*(q3*(2*(q2*q4 - q1*q3) - ax) - q2*(2*(q1*q2 + q3*q4) - ay)) + \
             (-_2bz*q3 + _2bx*q4)*(mx) + (_2bx*q3 + _2bz*q4)*(my) + (-_2bx*q2 + _2bz*q1)*(mz)
        s2 =  2.0*(q4*(2*(q2*q4 - q1*q3) - ax) + q1*(2*(q1*q2 + q3*q4) - ay)) + \
             (_2bx*q3 + _2bz*q4)*(mx) + (_2bx*q2 + _2bz*q1)*(my) + (_2bx*q1 - _2bz*q2)*(mz)
        s3 = -2.0*(q1*(2*(q2*q4 - q1*q3) - ax) + q4*(2*(q1*q2 + q3*q4) - ay)) + \
             (-_2bx*q4 + _2bz*q3)*(mx) + (_2bx*q1 - _2bz*q2)*(my) + (_2bx*q2 + _2bz*q1)*(mz)
        s4 =  2.0*(q2*(2*(q2*q4 - q1*q3) - ax) - q3*(2*(q1*q2 + q3*q4) - ay)) + \
             (_2bx*q3 - _2bz*q4)*(mx) + (_2bx*q2 + _2bz*q1)*(my) + (_2bx*q4 - _2bz*q3)*(mz)
        norm = math.sqrt(s1*s1 + s2*s2 + s3*s3 + s4*s4)
        if norm > 1e-9:
            s1, s2, s3, s4 = s1/norm, s2/norm, s3/norm, s4/norm

        # Rate of change of quaternion
        qDot1 = 0.5*(-q2*gx - q3*gy - q4*gz) - self.beta*s1
        qDot2 = 0.5*( q1*gx + q3*gz - q4*gy) - self.beta*s2
        qDot3 = 0.5*( q1*gy - q2*gz + q4*gx) - self.beta*s3
        qDot4 = 0.5*( q1*gz + q2*gy - q3*gx) - self.beta*s4

        # Integrate to yield quaternion
        q1 += qDot1*self.dt
        q2 += qDot2*self.dt
        q3 += qDot3*self.dt
        q4 += qDot4*self.dt
        norm = math.sqrt(q1*q1 + q2*q2 + q3*q3 + q4*q4)
        self.q = [q1/norm, q2/norm, q3/norm, q4/norm]
        return self.q

    def updateIMU(self, gx, gy, gz, ax, ay, az):
        q1,q2,q3,q4 = self.q
        norm = math.sqrt(ax*ax+ay*ay+az*az)
        if norm < 1e-6:
            return self.q
        ax,ay,az = ax/norm, ay/norm, az/norm
        _2q1=2*q1; _2q2=2*q2; _2q3=2*q3; _2q4=2*q4
        _4q1=4*q1; _4q2=4*q2; _4q3=4*q3
        q1q1=q1*q1; q2q2=q2*q2; q3q3=q3*q3; q4q4=q4*q4
        s1 = _4q1*q3q3 + 2*q3*ax + _4q1*q2q2 - 2*q2*ay
        s2 = 4*q2*q4q4 - 2*q4*ax + 4*q1q1*q2 - 2*q1*ay - _4q2 + 8*q2*q2q2 + 8*q2*q3q3 + 4*q2*az
        s3 = 4*q1q1*q3 + 2*q1*ax + 4*q3*q4q4 - 2*q4*ay - _4q3 + 8*q3*q2q2 + 8*q3*q3q3 + 4*q3*az
        s4 = 4*q2*q2*q4 - 2*q2*ax + 4*q3*q3*q4 - 2*q3*ay
        norm = math.sqrt(s1*s1 + s2*s2 + s3*s3 + s4*s4)
        if norm > 1e-9: s1,s2,s3,s4 = s1/norm, s2/norm, s3/norm, s4/norm
        qDot1 = 0.5*(-q2*gx - q3*gy - q4*gz) - self.beta*s1
        qDot2 = 0.5*( q1*gx + q3*gz - q4*gy) - self.beta*s2
        qDot3 = 0.5*( q1*gy - q2*gz + q4*gx) - self.beta*s3
        qDot4 = 0.5*( q1*gz + q2*gy - q3*gx) - self.beta*s4
        q1 += qDot1*self.dt; q2 += qDot2*self.dt; q3 += qDot3*self.dt; q4 += qDot4*self.dt
        norm = math.sqrt(q1*q1 + q2*q2 + q3*q3 + q4*q4)
        self.q = [q1/norm, q2/norm, q3/norm, q4/norm]
        return self.q

class MPU9250MARG(Node):
    def __init__(self):
        super().__init__('mpu9250_marg_node')
        # Params
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('addr', 0x68)   # 0x69 if AD0 HIGH
        self.declare_parameter('beta', 0.1)    # Madgwick beta
        # Optional axis flips for mag if your board orientation is odd
        self.declare_parameter('mag_flip_x', 1.0)
        self.declare_parameter('mag_flip_y', 1.0)
        self.declare_parameter('mag_flip_z', 1.0)

        self.frame_id = self.get_parameter('frame_id').value
        self.rate     = float(self.get_parameter('rate_hz').value)
        self.addr     = int(self.get_parameter('addr').value)
        self.beta     = float(self.get_parameter('beta').value)
        self.mag_fx   = float(self.get_parameter('mag_flip_x').value)
        self.mag_fy   = float(self.get_parameter('mag_flip_y').value)
        self.mag_fz   = float(self.get_parameter('mag_flip_z').value)

        self.bus = smbus.SMBus(1)
        self._last_warn = 0.0

        # ---- Init MPU ----
        who = self.bus.read_byte_data(self.addr, WHO_AM_I)
        if who not in (0x71, 0x73):
            self._warn(f"WHO_AM_I=0x{who:02X} (expected 0x71/0x73)")
        self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0x00); time.sleep(0.05)
        self.bus.write_byte_data(self.addr, SMPLRT_DIV, 0x04)   # not critical (we poll)
        self.bus.write_byte_data(self.addr, CONFIG, 0x03)       # DLPF ~44Hz
        self.bus.write_byte_data(self.addr, GYRO_CONFIG, 0x00)  # ±250 dps
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG, 0x00) # ±2g
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG2, 0x03)
        self.bus.write_byte_data(self.addr, USER_CTRL, 0x00)    # disable I2C master
        self.bus.write_byte_data(self.addr, INT_PIN_CFG, 0x02)  # BYPASS_EN

        # ---- Init AK8963 ----
        self._ak8963_init()

        # Madgwick
        self.filter = MadgwickMARG(beta=self.beta, dt=1.0/max(self.rate,1.0))

        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=20)
        self.pub = self.create_publisher(Imu, 'imu/data', qos)

        self.timer = self.create_timer(1.0/max(self.rate,1.0), self.tick)
        self.get_logger().info(f"MPU9250 MARG @ {self.rate:.1f} Hz (addr=0x{self.addr:02X})")

    def _ak8963_init(self):
        # power down
        self._ak_write(AK_CNTL1, 0x00); time.sleep(0.01)
        # enter fuse ROM
        self._ak_write(AK_CNTL1, 0x0F); time.sleep(0.01)
        # read ASA calibration (sensitivity adjustment)
        asa = self._ak_read_bytes(AK_ASAX, 3)
        self.mag_adj = [ ((asa[i] - 128) / 256.0) + 1.0 for i in range(3) ]
        # power down
        self._ak_write(AK_CNTL1, 0x00); time.sleep(0.01)
        # set 16-bit, continuous mode 2 (100 Hz): 0x16
        self._ak_write(AK_CNTL1, 0x16); time.sleep(0.01)
        # sanity check
        try:
            who = self._ak_read_bytes(AK_WHO_AM_I, 1)[0]
            if who != 0x48:
                self._warn(f"AK8963 WHO_AM_I=0x{who:02X}, expected 0x48")
        except Exception as e:
            self._warn(f"AK8963 WHO_AM_I read failed: {e}")

    def _ak_read_bytes(self, reg, n):
        return self.bus.read_i2c_block_data(AK8963_ADDR, reg, n)

    def _ak_write(self, reg, val):
        self.bus.write_byte_data(AK8963_ADDR, reg, val)

    def tick(self):
        data = self._read_mpu_block()
        if data is None:
            return
        ax = _i16be(data, 0) / ACCEL_SENS_2G
        ay = _i16be(data, 2) / ACCEL_SENS_2G
        az = _i16be(data, 4) / ACCEL_SENS_2G
        gx = _i16be(data, 8) / GYRO_SENS_250
        gy = _i16be(data,10) / GYRO_SENS_250
        gz = _i16be(data,12) / GYRO_SENS_250
        gx_r, gy_r, gz_r = gx*DEG2RAD, gy*DEG2RAD, gz*DEG2RAD

        # Read mag sample if ready
        mx_uT, my_uT, mz_uT = self._read_mag()

        # Apply optional axis flips for your board orientation
        mx_uT *= self.mag_fx; my_uT *= self.mag_fy; mz_uT *= self.mag_fz

        # Madgwick uses accel in g, gyro in rad/s, mag in any units
        q = self.filter.update(gx_r, gy_r, gz_r, ax, ay, az, mx_uT, my_uT, mz_uT)
        w,x,y,z = q

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = x, y, z, w
        msg.orientation_covariance = [0.05,0,0, 0,0.05,0, 0,0,0.08]
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gx_r, gy_r, gz_r
        msg.angular_velocity_covariance = [0.03,0,0, 0,0.03,0, 0,0,0.03]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = ax*G, ay*G, az*G
        msg.linear_acceleration_covariance = [0.06,0,0, 0,0.06,0, 0,0,0.06]
        self.pub.publish(msg)

    def _read_mpu_block(self):
        # robust read with small retries
        for _ in range(3):
            try:
                return self.bus.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
            except OSError as e:
                time.sleep(0.003)
            except Exception as e:
                self._warn(f"MPU read err: {e}")
                return None
        self._warn("MPU read failed after retries")
        return None

    def _read_mag(self):
        # check ST1 DRDY
        try:
            st1 = self._ak_read_bytes(AK_ST1, 1)[0]
            if not (st1 & 0x01):
                return 0.0, 0.0, 0.0
            raw = self._ak_read_bytes(AK_HXL, 7)  # HXL..HZH (little-endian) + ST2
            mx = _i16le(raw, 0)
            my = _i16le(raw, 2)
            mz = _i16le(raw, 4)
            # read ST2 (in raw[6]); if overflow, discard
            if raw[6] & 0x08:
                return 0.0, 0.0, 0.0
            # apply sensitivity adjustment
            mx = mx * self.mag_adj[0]
            my = my * self.mag_adj[1]
            mz = mz * self.mag_adj[2]
            # convert to microtesla
            mx_uT = mx * MAG_SENS_16BIT
            my_uT = my * MAG_SENS_16BIT
            mz_uT = mz * MAG_SENS_16BIT
            return mx_uT, my_uT, mz_uT
        except Exception as e:
            # If mag read fails, just return zeros (filter will still work IMU-only)
            return 0.0, 0.0, 0.0

    def _warn(self, msg, period=2.0):
        now = time.monotonic()
        if now - self._last_warn > period:
            self.get_logger().warn(msg)
            self._last_warn = now

def main():
    rclpy.init()
    rclpy.spin(MPU9250MARG())
    rclpy.shutdown()

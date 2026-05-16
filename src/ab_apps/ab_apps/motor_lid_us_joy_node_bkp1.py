#!/usr/bin/env python3
# src/ab_apps/ab_apps/motor_lid_us_joy_node.py

import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, Float32
from sensor_msgs.msg import LaserScan
from motoron import MotoronI2C

def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v

class MotorLidUsJoyNode(Node):
    """
    Joystick (x,y) -> mecanum mixer -> Motoron speeds

    Features:
    - Startup joystick center calibration
    - Deadband + exponential shaping (kills tiny drift, improves fine control)
    - Per-wheel gain trims + per-wheel inversion (fix straight-line pull)
    - Renormalization so all wheels share equal power headroom
    - Optional obstacle stop using lidar/ultrasonic (toggle with 'obstacle_stops')
    - Watchdog timeout + zero on startup/shutdown
    """

    def __init__(self):
        super().__init__('motor_lid_us_joy_node')

        # ---------------- Parameters ----------------
        p = self.declare_parameter
        # Motoron I2C & limits
        p('addr1', 0x10)                     # Motoron HAT #1 I2C address
        p('addr2', 0x0F)                     # Motoron HAT #2 I2C address
        p('max_speed', 300)                  # Motoron speed units (|speed| <= max_speed)

        # Joystick shaping
        p('deadband', 0.12)                  # stick dead zone (0..1)
        p('expo', 0.35)                      # shaping exponent (0 linear .. 1 strong)
        p('calibration_samples', 40)         # samples to average centers at startup
        p('timeout', 0.30)                   # seconds since last joystick -> stop
        p('require_enable', False)           # if True, requires a button=1 to drive
        p('enable_button_index', -1)         # index in Int16MultiArray for enable flag

        # Axis flips
        p('invert_x', False)                 # strafe/yaw sign flip (here we use x as yaw)
        p('invert_y', False)                 # forward sign flip
        p('invert_yaw', False)               # yaw sign flip

        # Wheel direction flips (if wiring differs)
        p('invert_fl', False)
        p('invert_fr', False)
        p('invert_br', False)
        p('invert_bl', False)

        # Per-wheel gain trims (1.00 default). Tune to correct forward drift: [FL, FR, BR, BL]
        p('wheel_gains', [1.0, 1.0, 1.0, 1.0])

        # Obstacle stops (Option A toggle)
        p('obstacle_stops', True)            # <--- set False in launch to disable all gating
        p('lidar_stop_min_range', 0.35)      # meters
        p('ultra_stop_min_range', 0.30)      # meters

        # Pull parameter values
        self.addr1 = int(self.get_parameter('addr1').value)
        self.addr2 = int(self.get_parameter('addr2').value)
        self.max_speed = int(self.get_parameter('max_speed').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.expo = float(self.get_parameter('expo').value)
        self.n_cal = int(self.get_parameter('calibration_samples').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.require_enable = bool(self.get_parameter('require_enable').value)
        self.enable_idx = int(self.get_parameter('enable_button_index').value)
        self.invert_x = bool(self.get_parameter('invert_x').value)
        self.invert_y = bool(self.get_parameter('invert_y').value)
        self.invert_yaw = bool(self.get_parameter('invert_yaw').value)

        self.inv_wheel = [
            bool(self.get_parameter('invert_fl').value),
            bool(self.get_parameter('invert_fr').value),
            bool(self.get_parameter('invert_br').value),
            bool(self.get_parameter('invert_bl').value),
        ]
        wg = self.get_parameter('wheel_gains').value
        self.wheel_gains = [float(wg[0]), float(wg[1]), float(wg[2]), float(wg[3])]

        self.lidar_stop_min = float(self.get_parameter('lidar_stop_min_range').value)
        self.ultra_stop_min = float(self.get_parameter('ultra_stop_min_range').value)

        # ---------------- Motoron setup ----------------
        self.m1 = MotoronI2C(address=self.addr1)
        self.m2 = MotoronI2C(address=self.addr2)
        self.m1.reinitialize()
        self.m2.reinitialize()
        self.m1.clear_reset_flag()
        self.m2.clear_reset_flag()
        self._all_stop()  # actively zero on startup

        # ---------------- State ----------------
        self.cal_count = 0
        self.cx = 0.0
        self.cy = 0.0
        self.last_msg_time = time.monotonic()
        self.lidar_obstacle = False
        self.ultra_obstacle = False

        # ---------------- I/O ----------------
        self.create_subscription(Int16MultiArray, 'joystick_data', self.joy_cb, 20)
        self.create_subscription(LaserScan, '/scan', self.lidar_cb, 10)
        self.create_subscription(Float32, '/ultrasonic/distance', self.ultra_cb, 10)

        # Watchdog
        self.create_timer(0.05, self._watchdog)  # 20 Hz

        self.get_logger().info(
            f'motor_lid_us_joy_node up: max_speed={self.max_speed}, '
            f'db={self.deadband:.2f}, expo={self.expo:.2f}, calN={self.n_cal}, '
            f'wgains={self.wheel_gains}'
        )

    # ---------------- Utilities ----------------
    def _apply_deadband(self, v: float) -> float:
        if abs(v) <= self.deadband:
            return 0.0
        return math.copysign((abs(v) - self.deadband) / (1.0 - self.deadband), v)

    def _shape(self, v: float) -> float:
        # exponential-like curve for precision near center
        return math.copysign(abs(v) ** (1.0 + self.expo), v)

    def _norm_from_i16(self, raw: int) -> float:
        return clamp(float(raw) / 32767.0, -1.0, 1.0)

    def _all_stop(self):
        try:
            for dev in (self.m1, self.m2):
                dev.set_speed(1, 0)
                dev.set_speed(2, 0)
        except Exception as e:
            self.get_logger().warn(f'all_stop failed: {e}')

    # ---------------- Subscribers ----------------
    def lidar_cb(self, msg: LaserScan):
        # Simple obstacle flag: any valid range < threshold
        rngs = [r for r in msg.ranges if not math.isinf(r) and not math.isnan(r)]
        self.lidar_obstacle = (min(rngs) < self.lidar_stop_min) if rngs else False

    def ultra_cb(self, msg: Float32):
        self.ultra_obstacle = (msg.data > 0.0 and msg.data < self.ultra_stop_min)

    def joy_cb(self, msg: Int16MultiArray):
        data = msg.data
        if len(data) < 2:
            return

        # Normalize joystick to [-1,1], average centers at startup
        x = self._norm_from_i16(data[0])
        y = self._norm_from_i16(data[1])

        if self.cal_count < self.n_cal:
            self.cx += x
            self.cy += y
            self.cal_count += 1
            if self.cal_count == self.n_cal:
                self.cx /= self.n_cal
                self.cy /= self.n_cal
                self.get_logger().info(f'Joystick calibrated: cx={self.cx:.3f}, cy={self.cy:.3f}')
            return  # don't drive during calibration

        # Center offset
        x -= self.cx
        y -= self.cy

        # Optional enable gating (button in the array)
        if self.require_enable and self.enable_idx >= 0 and len(data) > self.enable_idx:
            if not bool(data[self.enable_idx]):
                x = 0.0
                y = 0.0

        # Axis inversions / yaw
        if self.invert_x: x = -x
        if self.invert_y: y = -y

        turn = x
        fwd  = y
        if self.invert_yaw:
            turn = -turn

        # If obstacle gating enabled, block forward
        if bool(self.get_parameter('obstacle_stops').value):
            if (self.lidar_obstacle or self.ultra_obstacle) and fwd > 0.0:
                fwd = 0.0

        # Deadband + shaping
        turn = self._shape(self._apply_deadband(turn))
        fwd  = self._shape(self._apply_deadband(fwd))

        # ---- Mecanum mixer (no strafe input here) ----
        # Order: [FL, FR, BR, BL]
        wl = [
            fwd - turn,   # FL
            fwd + turn,   # FR
            fwd + turn,   # BR
            fwd - turn,   # BL
        ]

        # Apply per-wheel trims and direction flips
        for i in range(4):
            wl[i] *= self.wheel_gains[i]
            if self.inv_wheel[i]:
                wl[i] = -wl[i]

        # Renormalize so max|wl| <= 1.0 (equal power headroom)
        m = max(1.0, max(abs(w) for w in wl))
        wl = [w / m for w in wl]

        # Scale to Motoron units and send
        sp = [int(clamp(w * self.max_speed, -self.max_speed, self.max_speed)) for w in wl]
        try:
            self.m1.set_speed(1, sp[0])  # FL
            self.m1.set_speed(2, sp[1])  # FR
            self.m2.set_speed(1, sp[2])  # BR
            self.m2.set_speed(2, sp[3])  # BL
        except Exception as e:
            self.get_logger().error(f'Motor write failed: {e}')

        self.last_msg_time = time.monotonic()

    # ---------------- Watchdog ----------------
    def _watchdog(self):
        if self.cal_count < self.n_cal:
            self._all_stop()
            return
        if time.monotonic() - self.last_msg_time > self.timeout:
            self._all_stop()

    # ---------------- Shutdown ----------------
    def destroy_node(self):
        try:
            self._all_stop()
        finally:
            super().destroy_node()

def main():
    rclpy.init()
    node = MotorLidUsJoyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

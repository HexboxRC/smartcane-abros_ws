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
    Joystick -> mecanum mixer -> Motoron speeds (ORIGINAL mapping)

      - X axis => STRAFE  (push toward pins => strafe RIGHT)
      - Y axis => FORWARD/BACK
      - Rotation (wz) disabled in this node

    Notes:
      - NO calibration here (assumes joystick_node publishes centered values).
      - Deadband + exponential shaping (optional).
      - Per-wheel gain trims + per-wheel inversion.
      - Renormalization (equal power headroom on all wheels).
      - Global power scaling (power_scale, default 0.40).
      - Optional obstacle stop (forward only) via lidar/ultrasonic.
      - Watchdog timeout; motors zero on startup/shutdown.
    """

    def __init__(self):
        super().__init__('motor_lid_us_joy_node')

        # ---------------- Parameters ----------------
        p = self.declare_parameter
        # Motoron I2C & limits
        p('addr1', 0x10)
        p('addr2', 0x0F)
        p('max_speed', 300)

        # Joystick shaping / behavior (no calibration here)
        p('deadband', 0.12)
        p('expo', 0.35)
        p('timeout', 0.30)
        p('require_enable', False)
        p('enable_button_index', -1)

        # Axis flips (on joystick values BEFORE mapping)
        p('invert_x', False)
        p('invert_y', False)

        # Sensitivity scales
        p('scale_vx', 1.00)   # forward/back
        p('scale_vy', 1.00)   # strafe

        # Global power limit (fraction of max, e.g., 0.40 = 40%)
        p('power_scale', 0.40)

        # Wheel flips (polarity) and trims
        p('invert_fl', False)
        p('invert_fr', False)
        p('invert_br', True)
        p('invert_bl', True)
        p('wheel_gains', [1.0, 1.0, 1.0, 1.0])  # [FL, FR, BR, BL]

        # Obstacle stop
        p('obstacle_stops', False)
        p('lidar_stop_min_range', 0.35)   # meters
        p('ultra_stop_min_range', 0.30)   # meters

        # Pull params
        self.addr1 = int(self.get_parameter('addr1').value)
        self.addr2 = int(self.get_parameter('addr2').value)
        self.max_speed = int(self.get_parameter('max_speed').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.expo = float(self.get_parameter('expo').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.require_enable = bool(self.get_parameter('require_enable').value)
        self.enable_idx = int(self.get_parameter('enable_button_index').value)
        self.invert_x = bool(self.get_parameter('invert_x').value)
        self.invert_y = bool(self.get_parameter('invert_y').value)
        self.scale_vx = float(self.get_parameter('scale_vx').value)
        self.scale_vy = float(self.get_parameter('scale_vy').value)
        self.power_scale = float(self.get_parameter('power_scale').value)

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
        self._all_stop()

        # ---------------- State ----------------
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
            f'Original mapping (X=strafe, Y=forward; no turn). '
            f'max_speed={self.max_speed}, db={self.deadband:.2f}, expo={self.expo:.2f}, '
            f'wgains={self.wheel_gains}, power_scale={self.power_scale:.2f}, '
            f'obstacle_stops={bool(self.get_parameter("obstacle_stops").value)}'
        )

    # ---------------- Utilities ----------------
    def _apply_deadband(self, v: float) -> float:
        if abs(v) <= self.deadband:
            return 0.0
        return math.copysign((abs(v) - self.deadband) / (1.0 - self.deadband), v)

    def _shape(self, v: float) -> float:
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

    # ---------------- Sensor callbacks ----------------
    def lidar_cb(self, msg: LaserScan):
        rngs = [r for r in msg.ranges if not math.isinf(r) and not math.isnan(r)]
        self.lidar_obstacle = (min(rngs) < self.lidar_stop_min) if rngs else False

    def ultra_cb(self, msg: Float32):
        self.ultra_obstacle = (msg.data > 0.0 and msg.data < self.ultra_stop_min)

    # ---------------- Joystick callback ----------------
    def joy_cb(self, msg: Int16MultiArray):
        data = msg.data
        if len(data) < 2:
            return

        # Expect already-centered Int16 in ±32767 from joystick_node
        x = self._norm_from_i16(data[0])  # joystick X
        y = self._norm_from_i16(data[1])  # joystick Y

        # Optional enable gating (deadman)
        if self.require_enable and self.enable_idx >= 0 and len(data) > self.enable_idx:
            if not bool(data[self.enable_idx]):
                x = 0.0
                y = 0.0

        # Axis inversions FIRST
        if self.invert_x: x = -x
        if self.invert_y: y = -y

        # -------- Mapping to robot frame (ORIGINAL) --------
        # vx: forward(+), vy: left(+). Push toward pins (right) => STRAFE RIGHT (vy negative).
        vx = (y * self.scale_vx)
        vy = (-x * self.scale_vy)
        wz = 0.0  # rotation disabled

        # Obstacle gating (forward only) if enabled
        if bool(self.get_parameter('obstacle_stops').value):
            if (self.lidar_obstacle or self.ultra_obstacle) and vx > 0.0:
                vx = 0.0

        # Deadband + shaping on used axes
        vx = self._shape(self._apply_deadband(vx))
        vy = self._shape(self._apply_deadband(vy))

        # -------- Mecanum mixing (x-forward, y-left, z-ccw) --------
        wl = [
            vx + vy - wz,  # FL
            vx - vy + wz,  # FR
            vx - vy + wz,  # BR
            vx + vy - wz,  # BL
        ]

        # Per-wheel trims and direction flips
        for i in range(4):
            wl[i] *= self.wheel_gains[i]
            if self.inv_wheel[i]:
                wl[i] = -wl[i]

        # Renormalize to keep all within [-1,1]
        m = max(1.0, max(abs(w) for w in wl))
        wl = [w / m for w in wl]

        # ---- Global power scaling (40% default) ----
        ps = clamp(self.power_scale, 0.0, 1.0)
        wl = [w * ps for w in wl]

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

if __name__ == '__main__':
    main()

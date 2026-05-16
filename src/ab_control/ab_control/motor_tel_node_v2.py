#!/usr/bin/env python3
# src/ab_control/ab_control/motor_tele_node.py

import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int16MultiArray   ## new
from motoron import MotoronI2C

def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v

class MotorTeleNode(Node):
    """
    Twist (/cmd_vel) -> mecanum mixer -> Motoron speeds
    - linear.x (forward), linear.y (strafe), angular.z (yaw)
    - Per-axis deadband + expo shaping
    - Per-wheel gain trims + direction flips
    - Renormalization (equal power headroom) + ramp limit (optional)
    - Watchdog + zero on startup/shutdown
    """

    def __init__(self):
        super().__init__('motor_tele_node')

        # -------- Parameters --------
        p = self.declare_parameter
        p('addr1', 0x10)
        p('addr2', 0x0F)
        p('max_speed', 300)
        # Axis scaling to normalize Twist into [-1..1] before mixing
        p('max_lin', 0.6)           # m/s for full-scale forward/back
        p('max_strafe', 0.6)        # m/s for full-scale left/right
        p('max_ang', 1.5)           # rad/s for full-scale yaw
        # Deadbands & expo per axis
        p('deadband_lin', 0.03)     # m/s below which we treat as zero
        p('deadband_strafe', 0.03)
        p('deadband_ang', 0.05)     # rad/s
        p('expo_lin', 0.35)
        p('expo_strafe', 0.35)
        p('expo_ang', 0.35)
        p('timeout', 0.30)          # s since last Twist -> stop
        # Wheel direction flips
        p('invert_fl', True)
        p('invert_fr', True)
        p('invert_br', False)
        p('invert_bl', False)
        # Per-wheel trims (fix forward drift)
        p('wheel_gains', [1.0, 1.0, 1.0, 1.0])  # [FL, FR, BR, BL]
        # Optional rate limit (speed units per tick)
        p('slew_per_tick', 100)     # 0=off; else limit delta speed per loop
        p('loop_hz', 50.0)          # control loop frequency if you want timers (not needed here)

        self.addr1 = int(self.get_parameter('addr1').value)
        self.addr2 = int(self.get_parameter('addr2').value)
        self.max_speed = int(self.get_parameter('max_speed').value)
        self.max_lin = float(self.get_parameter('max_lin').value)
        self.max_strafe = float(self.get_parameter('max_strafe').value)
        self.max_ang = float(self.get_parameter('max_ang').value)
        self.db_lin = float(self.get_parameter('deadband_lin').value)
        self.db_strafe = float(self.get_parameter('deadband_strafe').value)
        self.db_ang = float(self.get_parameter('deadband_ang').value)
        self.ex_lin = float(self.get_parameter('expo_lin').value)
        self.ex_strafe = float(self.get_parameter('expo_strafe').value)
        self.ex_ang = float(self.get_parameter('expo_ang').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.inv_wheel = [
            bool(self.get_parameter('invert_fl').value),
            bool(self.get_parameter('invert_fr').value),
            bool(self.get_parameter('invert_br').value),
            bool(self.get_parameter('invert_bl').value),
        ]
        wg = self.get_parameter('wheel_gains').value
        self.wheel_gains = [float(wg[0]), float(wg[1]), float(wg[2]), float(wg[3])]
        self.slew_per_tick = int(self.get_parameter('slew_per_tick').value)

        # Motoron setup
        self.m1 = MotoronI2C(address=self.addr1)
        self.m2 = MotoronI2C(address=self.addr2)
        self.m1.reinitialize()
        self.m2.reinitialize()
        self.m1.clear_reset_flag()
        self.m2.clear_reset_flag()
        self._all_stop()

        self.last_cmd_time = time.monotonic()
        self.last_nav_cmd_time = 0.0   # set ONLY by real cmd_vel (Nav2/teleop), not joystick

        # Last commanded speeds for slew limiting
        self.sp_last = [0, 0, 0, 0]  # [FL, FR, BR, BL]

        # I/O
        self.create_subscription(Twist, 'cmd_vel', self.twist_cb, 20)
        self.create_subscription(Int16MultiArray, 'joystick_data', self._joy_cb, 20)  # <<< NEW
        self.create_timer(0.05, self._watchdog)

        self.get_logger().info(
            f'motor_tele_node up: max_speed={self.max_speed}, trims={self.wheel_gains}'
        )

    # ---------- Helpers ----------
    @staticmethod
    def _deadband(v: float, db: float) -> float:
        return 0.0 if abs(v) <= db else v

    @staticmethod
    def _shape(v: float, expo: float) -> float:
        # map real units to [-1..1] then curve
        sign = 1.0 if v >= 0 else -1.0
        return sign * (abs(v) ** (1.0 + expo))

    def _mix_mecanum(self, vx: float, vy: float, wz: float):
        """
        Inputs are already normalized to [-1..1] after scaling/max_* and shaping.
        Standard mixer (x-forward, y-left, z-ccw):
          FL = vx - vy - wz
          FR = vx + vy + wz
          BR = vx - vy + wz
          BL = vx + vy - wz
        """
        wl = [
            vx - vy - wz,  # FL
            vx + vy + wz,  # FR
            vx - vy + wz,  # BR
            vx + vy - wz,  # BL
        ]
        return wl
        # above replaced with below -- done on 2/27

        # wl = [
        #     vx + vy + wz,  # FL
        #     vx - vy - wz,  # FR
        #     vx + vy - wz,  # BR
        #     vx - vy + wz,  # BL
        # ]
        # return wl

    def _apply_trims_inv(self, wl):
        for i in range(4):
            wl[i] *= self.wheel_gains[i]
            if self.inv_wheel[i]:
                wl[i] = -wl[i]
        return wl

    def _renormalize(self, wl):
        m = max(1.0, max(abs(w) for w in wl))
        return [w / m for w in wl]

    def _to_speed_units(self, wl):
        return [int(clamp(w * self.max_speed, -self.max_speed, self.max_speed)) for w in wl]

    def _slew(self, sp):
        if self.slew_per_tick <= 0:
            return sp
        out = []
        for i in range(4):
            delta = sp[i] - self.sp_last[i]
            delta = clamp(delta, -self.slew_per_tick, self.slew_per_tick)
            out.append(self.sp_last[i] + delta)
        self.sp_last = out[:]
        return out

    def _write_speeds(self, sp):
        try:
            # sp order from mixer: [FL, FR, BR, BL]
            # Hardware reality (verified by physical test):
            #   Motoron 0x10 ch1 = FRONT RIGHT  (sp[1])
            #   Motoron 0x10 ch2 = FRONT LEFT   (sp[0])
            #   Motoron 0x0F ch1 = BACK RIGHT   (sp[2])
            #   Motoron 0x0F ch2 = BACK LEFT    (sp[3])
            self.m1.set_speed(1, sp[1])   # was sp[0] ← FIXED (ch1=FR not FL)
            self.m1.set_speed(2, sp[0])   # was sp[1] ← FIXED (ch2=FL not FR)
            self.m2.set_speed(1, sp[2])   # unchanged ✅
            self.m2.set_speed(2, sp[3])   # unchanged ✅
        except Exception as e:
            self.get_logger().error(f'Motor write failed: {e}')
    
    def _all_stop(self):
        try:
            for dev in (self.m1, self.m2):
                dev.set_speed(1, 0)
                dev.set_speed(2, 0)
        except Exception as e:
            self.get_logger().warn(f'all_stop failed: {e}')

    # ---------- Callbacks ----------
    def twist_cb(self, msg: Twist, _from_joystick: bool = False):
        if not _from_joystick:
            self.last_nav_cmd_time = time.monotonic()   # Nav2 / teleop has priority
        # Apply deadbands in real units
        vx = self._deadband(msg.linear.x, self.db_lin)     # forward (+)
        vy = self._deadband(msg.linear.y, self.db_strafe)  # left (+)
        wz = self._deadband(msg.angular.z, self.db_ang)    # ccw (+)

        # on 2/27 ADDED A NEGATIVE SIGN HERE TO FIX STEERING DIRECTION:
        # vy = -vy

      
        # Normalize to [-1..1] then apply expo shaping
        vx = clamp(vx / self.max_lin, -1.0, 1.0)
        vy = clamp(vy / self.max_strafe, -1.0, 1.0)
        wz = clamp(wz / self.max_ang, -1.0, 1.0)

        vx = self._shape(vx, self.ex_lin)
        vy = self._shape(vy, self.ex_strafe)
        wz = self._shape(wz, self.ex_ang)

        # Mix, trims, renormalize, scale, slew, write
        wl = self._mix_mecanum(vx, vy, wz)
        wl = self._apply_trims_inv(wl)
        wl = self._renormalize(wl)
        sp = self._to_speed_units(wl)
        sp = self._slew(sp)
        self._write_speeds(sp)

        self.last_cmd_time = time.monotonic()

    def _joy_cb(self, msg: Int16MultiArray):          # <<< NEW
        if len(msg.data) < 2:                         # <<< NEW
            return                                    # <<< NEW
        # PRIORITY FIX: if Nav2 or teleop_twist_keyboard sent cmd_vel recently,
        # let it drive — don't let joystick corrupt the velocity commands.
        if time.monotonic() - self.last_nav_cmd_time < self.timeout:
            return
        t = Twist()                                   # <<< NEW
        t.linear.x  =  float(msg.data[1]) / 32767.0 * self.max_lin   # <<< NEW
        t.angular.z = float(msg.data[0]) / 32767.0 * self.max_ang   # <<< NEW
        self.twist_cb(t, _from_joystick=True)

    def _watchdog(self):
        if time.monotonic() - self.last_cmd_time > self.timeout:
            self._all_stop()

    def destroy_node(self):
        try:
            self._all_stop()
        finally:
            super().destroy_node()

def main():
    rclpy.init()
    node = MotorTeleNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
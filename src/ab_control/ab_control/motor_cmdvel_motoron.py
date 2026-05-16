#!/usr/bin/env python3
import time, math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from motoron import MotoronI2C

class MotorCmdVelMotoron(Node):
    def __init__(self):
        super().__init__('motor_cmdvel_motoron')
        # Params
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('timeout', 0.3)             # stop if no cmd
        self.declare_parameter('max_lin', 0.5)             # m/s
        self.declare_parameter('max_ang', 1.0)             # rad/s
        self.declare_parameter('accel_lin', 0.5)           # m/s^2
        self.declare_parameter('accel_ang', 1.5)           # rad/s^2
        self.declare_parameter('track', 0.20)              # wheel-to-wheel (m)
        self.declare_parameter('max_wheel_speed', 0.8)     # m/s -> PWM scaling
        self.declare_parameter('max_pwm', 255)             # Motoron speed scale
        # Inversions for wiring:
        self.declare_parameter('invert_fl', False)
        self.declare_parameter('invert_fr', False)
        self.declare_parameter('invert_br', False)
        self.declare_parameter('invert_bl', False)
        # Motoron addresses (two boards, 2 channels each)
        self.declare_parameter('addr_front', 0x10)
        self.declare_parameter('addr_back',  0x0F)

        # Read params
        self.dt = 1.0 / float(self.get_parameter('rate_hz').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.max_lin = float(self.get_parameter('max_lin').value)
        self.max_ang = float(self.get_parameter('max_ang').value)
        self.accel_lin = float(self.get_parameter('accel_lin').value)
        self.accel_ang = float(self.get_parameter('accel_ang').value)
        self.track = float(self.get_parameter('track').value)
        self.max_wheel = float(self.get_parameter('max_wheel_speed').value)
        self.max_pwm = int(self.get_parameter('max_pwm').value)
        self.inv = {
            'fl': bool(self.get_parameter('invert_fl').value),
            'fr': bool(self.get_parameter('invert_fr').value),
            'br': bool(self.get_parameter('invert_br').value),
            'bl': bool(self.get_parameter('invert_bl').value),
        }
        addr_front = int(self.get_parameter('addr_front').value)
        addr_back  = int(self.get_parameter('addr_back').value)

        # Motoron init (two boards)
        self.m1 = MotoronI2C(address=addr_front); self.m1.clear_reset_flag()
        self.m2 = MotoronI2C(address=addr_back);  self.m2.clear_reset_flag()

        # State
        self.last_cmd = Twist()
        self.t_last = time.monotonic()
        self.v_est = 0.0; self.w_est = 0.0

        # ROS I/O
        self.sub = self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.timer = self.create_timer(self.dt, self.loop)
        self.get_logger().info("motor_cmdvel_motoron: listening to /cmd_vel")

    def on_cmd(self, msg: Twist):
        self.last_cmd = msg
        self.t_last = time.monotonic()

    def loop(self):
        now = time.monotonic()
        timeout = (now - self.t_last > self.timeout)

        # desired refs
        v_ref = 0.0; w_ref = 0.0
        if not timeout:
            v_ref = max(-self.max_lin, min(self.max_lin, self.last_cmd.linear.x))
            w_ref = max(-self.max_ang, min(self.max_ang, self.last_cmd.angular.z))

        # first-order ramp
        step_v = self.accel_lin * self.dt
        step_w = self.accel_ang * self.dt
        self.v_est = self._ramp(self.v_est, v_ref, step_v)
        self.w_est = self._ramp(self.w_est, w_ref, step_w)

        # differential kinematics (4 wheels share left/right)
        vL = self.v_est - 0.5*self.track*self.w_est
        vR = self.v_est + 0.5*self.track*self.w_est

        # map m/s → pwm
        pwmL = int(max(-self.max_pwm, min(self.max_pwm, self.max_pwm * vL / self.max_wheel)))
        pwmR = int(max(-self.max_pwm, min(self.max_pwm, self.max_pwm * vR / self.max_wheel)))

        # per-wheel, with optional inversion
        fl = -pwmL if self.inv['fl'] else pwmL
        fr = -pwmR if self.inv['fr'] else pwmR
        br = -pwmR if self.inv['br'] else pwmR
        bl = -pwmL if self.inv['bl'] else pwmL

        # apply (front board ch1=FL, ch2=FR) ; (back board ch1=BR, ch2=BL)
        self.m1.set_speed(1, fl)
        self.m1.set_speed(2, fr)
        self.m2.set_speed(1, br)
        self.m2.set_speed(2, bl)

    def _ramp(self, cur, target, step):
        if target > cur: return min(target, cur + step)
        else:            return max(target, cur - step)

    def destroy_node(self):
        # stop all motors
        try:
            for b,ch in ((self.m1,1),(self.m1,2),(self.m2,1),(self.m2,2)):
                b.set_speed(ch, 0)
        except Exception:
            pass
        super().destroy_node()

def main():
    rclpy.init()
    rclpy.spin(MotorCmdVelMotoron())
    rclpy.shutdown()

#!/usr/bin/env python3
# joystick_simple_node.py
# Hardcoded from YOUR measured hardware:
#   Center: X=163  Y=188
#   Forward:  Y=200 (+12 from center)
#   Backward: Y=40  (-148 from center)
#   Left:     X=177 (+14 from center)
#   Right:    X=12  (-151 from center)
# Uses SEPARATE spans per direction so both sides reach ±32767

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray
try:
    from smbus2 import SMBus
except Exception:
    from smbus import SMBus

def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v

class JoystickSimpleNode(Node):
    def __init__(self):
        super().__init__('joystick_node')

        # ---- Hardcoded measured values ----
        self.I2C_ADDR = 0x48
        self.CH_X     = 0
        self.CH_Y     = 1
        self.CX       = 163.0   # measured center X
        self.CY       = 188.0   # measured center Y
        # Each direction gets its own span so BOTH sides reach ±32767
        self.X_LEFT_SPAN  =  14.0  # raw 163→177  (left push)
        self.X_RIGHT_SPAN = 151.0  # raw 163→12   (right push)
        self.Y_FWD_SPAN   =  12.0  # raw 188→200  (forward push)
        self.Y_BWD_SPAN   = 148.0  # raw 188→40   (backward push)

        self.DEADZONE  = 0.02   # tiny — fwd only has 12 ADC units
        self.EMA_ALPHA = 0.40   # snappy response

        self.bus = SMBus(1)
        self.pub = self.create_publisher(Int16MultiArray, 'joystick_data', 10)
        self.create_timer(1.0 / 20.0, self._tick)
        self.x_ema = 0.0
        self.y_ema = 0.0
        self.get_logger().info('joystick_simple_node ready')

    def _read_adc(self, ch):
        ctrl = 0x40 | (ch & 0x03)
        self.bus.write_byte(self.I2C_ADDR, ctrl)
        self.bus.read_byte(self.I2C_ADDR)           # discard stale
        return float(self.bus.read_byte(self.I2C_ADDR))

    def _normalize(self, raw, center, pos_span, neg_span):
        delta = raw - center
        if delta >= 0:
            v = delta / pos_span  if pos_span > 0 else 0.0
        else:
            v = delta / neg_span  if neg_span > 0 else 0.0
        v = clamp(v, -1.0, 1.0)
        if abs(v) < self.DEADZONE:
            return 0.0
        sign = 1.0 if v > 0 else -1.0
        return sign * (abs(v) - self.DEADZONE) / (1.0 - self.DEADZONE)

    def _tick(self):
        try:
            ax = self._read_adc(self.CH_X)
            ay = self._read_adc(self.CH_Y)
        except Exception as e:
            self.get_logger().warn(f'I2C error: {e}')
            return

        xs = self._normalize(ax, self.CX, self.X_LEFT_SPAN,  self.X_RIGHT_SPAN)
        ys = self._normalize(ay, self.CY, self.Y_FWD_SPAN,   self.Y_BWD_SPAN)

        self.x_ema = (1 - self.EMA_ALPHA) * self.x_ema + self.EMA_ALPHA * xs
        self.y_ema = (1 - self.EMA_ALPHA) * self.y_ema + self.EMA_ALPHA * ys

        msg = Int16MultiArray()
        msg.data = [
            int(clamp(self.x_ema * 32767, -32767, 32767)),
            int(clamp(self.y_ema * 32767, -32767, 32767)),
        ]
        # Debug print — remove once confirmed
        print(f"X: {msg.data[0]:7d}   Y: {msg.data[1]:7d}")
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = JoystickSimpleNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
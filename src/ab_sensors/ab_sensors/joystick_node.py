#!/usr/bin/env python3
# src/ab_sensors/ab_sensors/joystick_node.py

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray

try:
    from smbus2 import SMBus
except Exception:
    from smbus import SMBus  # type: ignore


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


class JoystickNode(Node):
    """
    PCF8591 joystick reader.

    - Reads two channels from PCF8591 (X/Y)
    - Calibrates electrical center on startup
    - Uses piecewise scaling so min -> -1, max -> +1 even if range is asymmetric
    - Applies deadzone around center
    - Optional axis inversion
    - EMA smoothing
    - Publishes Int16MultiArray [x, y] scaled to ±32767
    """

    def __init__(self) -> None:
        super().__init__("joystick_node")

        p = self.declare_parameter

        # I2C / ADC
        p("i2c_bus", 1)
        p("i2c_addr", 0x48)
        p("chan_x", 0)               # PCF8591 channel for X (0–3)
        p("chan_y", 1)               # PCF8591 channel for Y (0–3)

        # Behaviour
        p("invert_x", False)
        p("invert_y", False)
        p("publish_hz", 20.0)
        p("calibration_samples", 40)
        p("ema_alpha", 0.25)         # 0..1 (higher = less smoothing)

        # Your measured raw ranges (can be overridden in params if needed)
        # X range: ~13 .. 252, Y range: ~19 .. 253
        p("min_x", 13.0)
        p("max_x", 252.0)
        p("min_y", 19.0)
        p("max_y", 253.0)

        # Fractional deadzone in normalized [-1, 1] units
        p("deadzone", 0.15)

        # Read back parameters
        self.bus_id = int(self.get_parameter("i2c_bus").value)
        self.addr = int(self.get_parameter("i2c_addr").value)
        self.ch_x = int(self.get_parameter("chan_x").value)
        self.ch_y = int(self.get_parameter("chan_y").value)

        self.invert_x = bool(self.get_parameter("invert_x").value)
        self.invert_y = bool(self.get_parameter("invert_y").value)

        self.hz = float(self.get_parameter("publish_hz").value)
        self.n_cal = int(self.get_parameter("calibration_samples").value)
        self.alpha = float(self.get_parameter("ema_alpha").value)

        self.min_x = float(self.get_parameter("min_x").value)
        self.max_x = float(self.get_parameter("max_x").value)
        self.min_y = float(self.get_parameter("min_y").value)
        self.max_y = float(self.get_parameter("max_y").value)

        self.deadzone = float(self.get_parameter("deadzone").value)

        # I2C bus
        self.bus = SMBus(self.bus_id)

        # ROS pubs / timers
        self.pub = self.create_publisher(Int16MultiArray, "joystick_data", 20)
        self.timer = self.create_timer(1.0 / self.hz, self._tick)

        # Calibration / smoothing state
        self.cal_count = 0
        self.cx = 128.0  # center X (raw units)
        self.cy = 128.0  # center Y (raw units)
        self.x_ema = 0.0
        self.y_ema = 0.0

        self.get_logger().info(
            "joystick_node up: PCF8591@0x%02X bus=%d ch=(%d,%d) "
            "X_range=[%.1f,%.1f] Y_range=[%.1f,%.1f] deadzone=%.2f"
            % (
                self.addr,
                self.bus_id,
                self.ch_x,
                self.ch_y,
                self.min_x,
                self.max_x,
                self.min_y,
                self.max_y,
                self.deadzone,
            )
        )

    # ------------- Low-level ADC read -------------

    def _read_adc(self, ch: int) -> int:
        control = 0x40 | (ch & 0x03)
        self.bus.write_byte(self.addr, control)
        _ = self.bus.read_byte(self.addr)     # dummy read
        val = self.bus.read_byte(self.addr)   # real conversion
        return val

    # ------------- Normalization helpers -------------

    def _apply_deadzone(self, v: float) -> float:
        dz = self.deadzone
        if abs(v) < dz:
            return 0.0
        if v > 0.0:
            return (v - dz) / (1.0 - dz)
        else:
            return (v + dz) / (1.0 - dz)

    def _scale_axis_piecewise(
        self, raw: float, center: float, min_val: float, max_val: float
    ) -> float:
        """
        Symmetric normalization:
        Use the SMALLER of (center-to-max, center-to-min) for both directions.
        This ensures full deflection is reachable symmetrically even when the
        pot center is electrically off-center (which ours is).
        """
        span_pos = 255.0 - center      # ADC headroom above center
        span_neg = center              # ADC headroom below center
        span = max(1.0, min(span_pos, span_neg))   # use the smaller one

        v = (raw - center) / span
        v = clamp(v, -1.0, 1.0)
        return self._apply_deadzone(v)

    # ------------- Main timer callback -------------

    def _tick(self) -> None:
        try:
            ax = float(self._read_adc(self.ch_x))
            ay = float(self._read_adc(self.ch_y))
        except Exception as e:
            self.get_logger().warn(f"I2C read failed: {e}")
            return

        # ---- Center calibration phase ----
        if self.cal_count < self.n_cal:
            # Simple EMA towards true center
            self.cx += (ax - self.cx) * 0.05
            self.cy += (ay - self.cy) * 0.05
            self.cal_count += 1

            if self.cal_count == self.n_cal:
                self.get_logger().info(
                    f"Joystick centers calibrated: cx={self.cx:.2f}, cy={self.cy:.2f}"
                )
            return

        # ---- Normal operation ----

        # Scale raw -> [-1, 1] (piecewise)
        xs = self._scale_axis_piecewise(ax, self.cx, self.min_x, self.max_x)
        ys = self._scale_axis_piecewise(ay, self.cy, self.min_y, self.max_y)

        # Optional inversion
        if self.invert_x:
            xs = -xs
        if self.invert_y:
            ys = -ys

        # EMA smoothing
        self.x_ema = (1.0 - self.alpha) * self.x_ema + self.alpha * xs
        self.y_ema = (1.0 - self.alpha) * self.y_ema + self.alpha * ys

        # Map to Int16 range
        msg = Int16MultiArray()
        msg.data = [
            int(clamp(self.x_ema * 32767.0, -32767.0, 32767.0)),
            int(clamp(self.y_ema * 32767.0, -32767.0, 32767.0)),
        ]
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = JoystickNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

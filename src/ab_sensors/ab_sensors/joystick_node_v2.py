#!/usr/bin/env python3
# src/ab_sensors/ab_sensors/joystick_node_v2.py
#
# v2 changes vs joystick_node.py  (original file untouched):
#   1. Calibration now collects N real ADC samples and averages them
#      (old code drifted an EMA from the hardcoded guess cx=128 -- inaccurate)
#   2. PCF8591 read uses 3 bus operations (write + 2 reads) so the value
#      returned is always fresh for the selected channel
#   3. Default ema_alpha lowered to 0.15 (was 0.25) for smoother output
#   4. All other logic / parameters identical to v1 so the launch file
#      can override any param the same way

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray

try:
    from smbus2 import SMBus
except Exception:
    from smbus import SMBus  # type: ignore


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


class JoystickNodeV2(Node):
    """
    PCF8591 joystick reader  (v2 — improved calibration & ADC reads).

    Topic published: joystick_data  (Int16MultiArray [x, y] in ±32767)
    """

    def __init__(self) -> None:
        super().__init__("joystick_node")   # keep same node name as v1

        p = self.declare_parameter

        # I2C / ADC
        p("i2c_bus",  1)
        p("i2c_addr", 0x48)
        p("chan_x", 0)
        p("chan_y", 1)

        # Behaviour
        p("invert_x", False)
        p("invert_y", False)  #chagned .. 
        p("publish_hz", 20.0)
        p("calibration_samples", 40)
        p("ema_alpha", 0.30)          # v2: lowered from 0.25 -> smoother

        # Known raw ranges (match hardware measurement)
        p("min_x",  12.0)
        p("max_x", 177.0)
        p("min_y",  40.0)
        p("max_y", 200.0)

        # Fractional deadzone in normalised [-1, 1] space
        p("deadzone", 0.04)

        # ---- read back ----
        self.bus_id  = int(self.get_parameter("i2c_bus").value)
        self.addr    = int(self.get_parameter("i2c_addr").value)
        self.ch_x    = int(self.get_parameter("chan_x").value)
        self.ch_y    = int(self.get_parameter("chan_y").value)

        self.invert_x = bool(self.get_parameter("invert_x").value)
        self.invert_y = bool(self.get_parameter("invert_y").value)

        self.hz    = float(self.get_parameter("publish_hz").value)
        self.n_cal = int(self.get_parameter("calibration_samples").value)
        self.alpha = float(self.get_parameter("ema_alpha").value)

        self.min_x = float(self.get_parameter("min_x").value)
        self.max_x = float(self.get_parameter("max_x").value)
        self.min_y = float(self.get_parameter("min_y").value)
        self.max_y = float(self.get_parameter("max_y").value)

        self.deadzone = float(self.get_parameter("deadzone").value)

        self.bus = SMBus(self.bus_id)

        self.pub   = self.create_publisher(Int16MultiArray, "joystick_data", 20)
        self.timer = self.create_timer(1.0 / self.hz, self._tick)

        # v2 calibration state: accumulate real samples, then average
        self.cal_count = 0
        self.cal_sum_x = 0.0
        self.cal_sum_y = 0.0
        self.cx = None          # None = calibration not done yet
        self.cy = None

        self.x_ema = 0.0
        self.y_ema = 0.0

        self.get_logger().info(
            "joystick_node_v2 up: PCF8591@0x%02X bus=%d ch=(%d,%d) "
            "X_range=[%.1f,%.1f] Y_range=[%.1f,%.1f] deadzone=%.2f  "
            "collecting %d calibration samples..."
            % (
                self.addr, self.bus_id,
                self.ch_x, self.ch_y,
                self.min_x, self.max_x,
                self.min_y, self.max_y,
                self.deadzone, self.n_cal,
            )
        )

    # ------------------------------------------------------------------ #
    #  ADC read  (v2: 3-step read for PCF8591 channel stability)
    # ------------------------------------------------------------------ #

    def _read_adc(self, ch: int) -> int:
        control = 0x40 | (ch & 0x03)
        self.bus.write_byte(self.addr, control)
        _  = self.bus.read_byte(self.addr)    # discard: prev-channel residue
        val = self.bus.read_byte(self.addr)   # fresh conversion for `ch`
        return val

    # ------------------------------------------------------------------ #
    #  Normalisation helpers  (unchanged from v1)
    # ------------------------------------------------------------------ #

    def _apply_deadzone(self, v: float) -> float:
        dz = self.deadzone
        if abs(v) < dz:
            return 0.0
        return (v - dz) / (1.0 - dz) if v > 0.0 else (v + dz) / (1.0 - dz)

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

    # ------------------------------------------------------------------ #
    #  Main timer callback
    # ------------------------------------------------------------------ #

    def _tick(self) -> None:
        try:
            ax = float(self._read_adc(self.ch_x))
            ay = float(self._read_adc(self.ch_y))
        except Exception as e:
            self.get_logger().warn(f"I2C read failed: {e}")
            return

        # ---- v2 calibration: accumulate real samples, then compute mean ----
        if self.cal_count < self.n_cal:
            self.cal_sum_x += ax
            self.cal_sum_y += ay
            self.cal_count += 1

            if self.cal_count == self.n_cal:
                self.cx = self.cal_sum_x / self.n_cal
                self.cy = self.cal_sum_y / self.n_cal
                # Seed EMA at centre (zero output)
                self.x_ema = 0.0
                self.y_ema = 0.0
                self.get_logger().info(
                    f"Joystick v2 calibrated: cx={self.cx:.2f}  cy={self.cy:.2f}"
                )
            return   # don't publish during calibration

        # ---- Normal operation ----
        xs = self._scale_axis_piecewise(ax, self.cx, self.min_x, self.max_x)
        ys = self._scale_axis_piecewise(ay, self.cy, self.min_y, self.max_y)

        if self.invert_x:
            xs = -xs
        if self.invert_y:
            ys = -ys

        # EMA smoothing
        self.x_ema = (1.0 - self.alpha) * self.x_ema + self.alpha * xs
        self.y_ema = (1.0 - self.alpha) * self.y_ema + self.alpha * ys

        msg = Int16MultiArray()
        msg.data = [
            int(clamp(self.x_ema * 32767.0, -32767.0, 32767.0)),
            int(clamp(self.y_ema * 32767.0, -32767.0, 32767.0)),
        ]
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = JoystickNodeV2()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# joystick_raw.py  — just prints raw ADC values, no ROS, no scaling
# Run:  python3 joystick_raw.py

from smbus2 import SMBus
import time

I2C_BUS  = 1
I2C_ADDR = 0x48
CH_X     = 0
CH_Y     = 1

def read_adc(bus, ch):
    control = 0x40 | (ch & 0x03)
    bus.write_byte(I2C_ADDR, control)
    bus.read_byte(I2C_ADDR)          # discard
    return bus.read_byte(I2C_ADDR)   # real value

bus = SMBus(I2C_BUS)
print("Reading raw joystick values (Ctrl+C to stop)...")
print("Move stick and watch the numbers\n")

while True:
    x = read_adc(bus, CH_X)
    y = read_adc(bus, CH_Y)
    print(f"X: {x:3d}   Y: {y:3d}")
    time.sleep(0.1)
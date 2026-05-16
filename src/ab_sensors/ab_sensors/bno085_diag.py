#!/usr/bin/env python3
import argparse, time, math, sys
import board, busio
from adafruit_bno08x.i2c import BNO08X_I2C
from adafruit_bno08x import (
    BNO_REPORT_ROTATION_VECTOR,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_ACCELEROMETER,
)

def fmt_vec(v, n=3):
    if v is None: return "None"
    return "(" + ", ".join(f"{x:.{n}f}" for x in v) + ")"

def main():
    ap = argparse.ArgumentParser(description="BNO085 I2C diagnostic")
    ap.add_argument("--addr", type=lambda x:int(x,0), default=0x4B, help="I2C address (e.g. 0x4B or 75)")
    ap.add_argument("--rate", type=float, default=50.0, help="target sample rate (Hz)")
    ap.add_argument("--secs", type=float, default=0.0, help="duration (0=run forever)")
    ap.add_argument("--quiet", action="store_true", help="less verbose")
    args = ap.parse_args()

    print(f"[INFO] Opening I2C, addr=0x{args.addr:02X}, rate={args.rate} Hz")
    i2c = busio.I2C(board.SCL, board.SDA)
    bno = BNO08X_I2C(i2c, address=args.addr)

    # Enable features
    bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)
    bno.enable_feature(BNO_REPORT_GYROSCOPE)
    bno.enable_feature(BNO_REPORT_ACCELEROMETER)

    period_us = int(1e6/args.rate) if args.rate>0 else 20000
    # Try to set report intervals if firmware supports it
    try:
        bno.set_feature_command(BNO_REPORT_ROTATION_VECTOR, period_us)
        bno.set_feature_command(BNO_REPORT_GYROSCOPE,       period_us)
        bno.set_feature_command(BNO_REPORT_ACCELEROMETER,   period_us)
        print(f"[INFO] Requested report interval: {period_us} us")
    except Exception:
        print("[WARN] set_feature_command() not supported; continuing.")

    print("[INFO] Reading… move the board; press Ctrl+C to stop.")
    hdr = f"{'t(s)':>7}  {'Quat (w,x,y,z)':>32}  {'Gyro(rad/s)':>26}  {'Accel(m/s^2)':>28}  Hz"
    print(hdr)
    print("-"*len(hdr))

    t0 = time.monotonic()
    last_print = t0
    last_change = t0
    last_q = None
    count = 0
    window = []

    try:
        while True:
            now = time.monotonic()
            # exit if duration reached
            if args.secs>0 and (now - t0) >= args.secs:
                break

            # If firmware supports it, only read when new data is ready
            try:
                if hasattr(bno, "data_available") and not bno.data_available:
                    time.sleep(0.001)
                    continue
            except Exception:
                pass

            q = None
            g = None
            a = None
            err = None
            try:
                q = bno.quaternion          # (w,x,y,z) or None
            except Exception as e:
                err = f"quat err: {e}"
            try:
                g = bno.gyro                # (x,y,z) rad/s
            except Exception as e:
                err = (err or "") + f" | gyro err: {e}"
            try:
                a = bno.acceleration        # (x,y,z) m/s^2
            except Exception as e:
                err = (err or "") + f" | accel err: {e}"

            count += 1
            window.append(now)
            while window and now - window[0] > 1.0:
                window.pop(0)
            hz = len(window)/(window[-1]-window[0]) if len(window)>1 else 0.0

            # detect change in quaternion (if not None)
            if q and (last_q is None or any(abs(q[i]-last_q[i])>1e-4 for i in range(4))):
                last_change = now
                last_q = q

            if not args.quiet or (now - last_print) >= 0.1:
                print(f"{now-t0:7.2f}  {fmt_vec(q,4):>32}  {fmt_vec(g,3):>26}  {fmt_vec(a,3):>28}  {hz:4.1f}")
                last_print = now

            # warn if no change for > 3s
            if now - last_change > 3.0:
                print("[WARN] Quaternion not changing for 3+ seconds. Check PS0/PS1, BOOT (low), wiring, reset.")
                last_change = now  # avoid spamming

            # pacing
            time.sleep(0.001)

    except KeyboardInterrupt:
        pass

    print(f"\n[INFO] Samples: {count}, runtime: {time.monotonic()-t0:.2f}s")
    print("[INFO] Done.")

if __name__ == "__main__":
    try:
        main()
    except ValueError as e:
        print(f"[ERROR] {e}")
        sys.exit(1)

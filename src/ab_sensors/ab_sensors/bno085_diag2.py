#!/usr/bin/env python3
import time, sys, argparse
import board, busio

# Adafruit libs
from adafruit_bno08x.i2c import BNO08X_I2C
from adafruit_bno08x import (
    BNO_REPORT_ROTATION_VECTOR,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_ACCELEROMETER,
)

def fmt(v, n=4):
    if v is None: return "None"
    return "(" + ", ".join(f"{x:.{n}f}" for x in v) + ")"

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--addr", type=lambda x:int(x,0), default=0x4B)
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--secs", type=float, default=0.0)
    args = ap.parse_args()

    print(f"[INFO] I2C addr=0x{args.addr:02X} rate={args.rate}Hz  (PS0=GND, PS1=GND confirmed)")
    i2c = busio.I2C(board.SCL, board.SDA)
    b = BNO08X_I2C(i2c, address=args.addr)

    # --- optional reset helps some boards clear boot noise ---
    try:
        if hasattr(b, "reset"):
            print("[INFO] soft reset…")
            b.reset()
            time.sleep(0.6)  # allow reboot
    except Exception as e:
        print(f"[WARN] reset failed/unsupported: {e}")

    # --- drain noisy packets for a short time ---
    t_drain = time.monotonic() + 0.5
    while time.monotonic() < t_drain:
        try:
            # access a property to make the driver process packets
            _ = b.quaternion
        except KeyError as e:
            # ignore unknown report ids (e.g., 120)
            pass
        except Exception:
            pass
        time.sleep(0.005)

    # --- enable features; handle firmware API differences gracefully ---
    print("[INFO] enabling ROTATION_VECTOR…")
    try:
        b.enable_feature(BNO_REPORT_ROTATION_VECTOR)
    except KeyError:
        pass
    except Exception as e:
        print(f"[WARN] enable ROTATION_VECTOR: {e}")

    # These are optional; comment out if you only need orientation
    for rep, name in [(BNO_REPORT_GYROSCOPE,"GYRO"), (BNO_REPORT_ACCELEROMETER,"ACCEL")]:
        try:
            b.enable_feature(rep)
            print(f"[INFO] enabling {name}… ok")
        except Exception as e:
            print(f"[WARN] enabling {name}: {e}")

    print("[INFO] reading for 10s (Ctrl+C to stop). Move the board.")
    hdr = f"{'t(s)':>6}  {'Quat(w,x,y,z)':>35}  {'Gyro(rad/s)':>26}  {'Accel(m/s^2)':>28}  Hz"
    print(hdr)
    print("-"*len(hdr))

    t0 = time.monotonic()
    last_q = None
    last_change = t0
    ts = []

    try:
        while True:
            now = time.monotonic()
            if args.secs and (now - t0 >= args.secs):
                break

            # Some firmwares expose 'data_available'; if present, respect it
            try:
                if hasattr(b, "data_available") and not b.data_available:
                    time.sleep(0.002)
                    continue
            except Exception:
                pass

            q = g = a = None
            try:
                q = b.quaternion  # (w,x,y,z) or None
            except KeyError:
                # ignore spurious report ids
                continue
            except Exception:
                pass

            try:
                g = b.gyro        # (x,y,z) rad/s
            except Exception:
                pass

            try:
                a = b.acceleration # (x,y,z) m/s^2
            except Exception:
                pass

            ts.append(now)
            while len(ts) > 1 and (now - ts[0]) > 1.0:
                ts.pop(0)
            hz = (len(ts)-1)/(ts[-1]-ts[0]) if len(ts) > 1 else 0.0

            if q and (last_q is None or any(abs(q[i]-last_q[i]) > 1e-4 for i in range(4))):
                last_change = now
                last_q = q

            print(f"{now-t0:6.2f}  {fmt(q):>35}  {fmt(g,3):>26}  {fmt(a,3):>28}  {hz:4.1f}")

            if now - last_change > 3.0:
                print("[WARN] Quaternion not changing for 3+ s — check BOOT low, PS0/PS1, power-cycle, wiring.")
                last_change = now

            time.sleep(0.01)

    except KeyboardInterrupt:
        pass

    print(f"[INFO] runtime={time.monotonic()-t0:.2f}s")
    print("[INFO] done.")

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print("[FATAL]", e)
        sys.exit(1)

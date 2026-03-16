from __future__ import annotations
import time
from collections import deque
from airtoy_motion.client import AirToyMotionClient
from airtoy_motion.math3d import classify_horizontal, quat_mean, relative_yaw_deg

SOCKET_PATH = "/tmp/airtoy_motion.sock"
CALIBRATION_SECONDS = 1.0
STREAM_RATE_HZ = 60.0
SMOOTHING_WINDOW = 5
DEADZONE_DEG = 18.0
YAW_SIGN = 1.0

def main():
    with AirToyMotionClient(SOCKET_PATH) as client:
        print(client.hello())
        client.subscribe(groups=["quat"], rate_hz=STREAM_RATE_HZ)

        print("Look straight at the screen.")
        ref_quats = []
        t_end = time.time() + CALIBRATION_SECONDS

        for sample in client.iter_motion(timeout=2.0):
            if sample.quat is not None:
                ref_quats.append(sample.quat)
            if time.time() >= t_end:
                break

        if not ref_quats: raise RuntimeError("Calibration failed (no frames sent).")

        q_ref = quat_mean(ref_quats)
        print("Calibration complete. Turn your head left/right. Ctrl+C to stop.")

        history, last_print = deque(maxlen=SMOOTHING_WINDOW), None
        for sample in client.iter_motion(timeout=2.0):
            if sample.quat is None: continue

            yaw = relative_yaw_deg(q_ref, sample.quat, yaw_sign=YAW_SIGN)
            history.append(yaw)
            yaw_smoothed = sum(history) / len(history)
            label = classify_horizontal(yaw_smoothed, deadzone_deg=DEADZONE_DEG)

            line = f"yaw={yaw_smoothed:+6.1f}°  looking={label:<6}"
            if line != last_print:
                print("\r" + line, end="", flush=True)
                last_print = line

if __name__ == "__main__": main()
# This demo moves your mouse to the place where your head is aiming on your screen
from __future__ import annotations
import argparse
import time
from collections import deque
import Quartz
from airtoy_motion.client import AirToyMotionClient
from airtoy_motion.math3d import euler_deg_from_quat, quat_conjugate, quat_mean, quat_mul
import tkinter as tk

SOCKET_PATH = "/tmp/airtoy_motion.sock"

def clamp(x: float, lo: float, hi: float) -> float: return lo if x < lo else hi if x > hi else x

def main_display_bounds() -> tuple[float, float, float, float]:
    display_id = Quartz.CGMainDisplayID()
    rect = Quartz.CGDisplayBounds(display_id)
    return (
        float(rect.origin.x),
        float(rect.origin.y),
        float(rect.size.width),
        float(rect.size.height),
    )


def relative_euler_deg(q_ref: dict[str, float], q_cur: dict[str, float]):
    return euler_deg_from_quat(quat_mul(quat_conjugate(q_ref), q_cur))


class RealCursorController:
    def move_to(self, x: float, y: float) -> None:
        Quartz.CGWarpMouseCursorPosition((x, y))

    def close(self):
        pass


class FakeCursorController:
    def __init__(self, size: int = 26, color: str = "#00E5FF") -> None:
        pad = 2
        self.size = size
        self.root = tk.Tk()
        self.root.overrideredirect(True)
        self.root.attributes("-topmost", True)
        self.root.configure(bg="black")
        self.canvas = tk.Canvas(self.root, width=size, height=size, highlightthickness=0, bd=0, bg="black")
        self.canvas.pack()
        self.canvas.create_oval(pad, pad, size - pad, size - pad, fill=color, outline="white", width=2)
        self.root.update()

    def move_to(self, x: float, y: float):
        left = int(x - self.size / 2)
        top = int(y - self.size / 2)
        self.root.geometry(f"{self.size}x{self.size}+{left}+{top}")
        self.root.update_idletasks()
        self.root.update()

    def close(self):
        try:
            self.root.destroy()
        except Exception:
            pass


def choose_controller(mode: str):
    if mode == "real":
        return RealCursorController()
    if mode == "fake":
        return FakeCursorController()
    raise ValueError(f"unknown mode: {mode}")


def solve_3x3(A: list[list[float]], b: list[float]) -> list[float]:
    m = [
        [float(A[0][0]), float(A[0][1]), float(A[0][2]), float(b[0])],
        [float(A[1][0]), float(A[1][1]), float(A[1][2]), float(b[1])],
        [float(A[2][0]), float(A[2][1]), float(A[2][2]), float(b[2])],
    ]

    for col in range(3):
        pivot = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-9:
            raise RuntimeError("Calibration solve failed: singular system.")
        if pivot != col:
            m[col], m[pivot] = m[pivot], m[col]

        div = m[col][col]
        for j in range(col, 4):
            m[col][j] /= div

        for r in range(3):
            if r == col:
                continue
            factor = m[r][col]
            if factor == 0.0:
                continue
            for j in range(col, 4):
                m[r][j] -= factor * m[col][j]

    return [m[0][3], m[1][3], m[2][3]]


def fit_affine(samples: list[dict[str, float]]) -> tuple[list[float], list[float]]:
    # x = ax0 + ax1*u + ax2*v
    # y = ay0 + ay1*u + ay2*v
    ata = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    atbx = [0.0, 0.0, 0.0]
    atby = [0.0, 0.0, 0.0]

    for s in samples:
        row = [1.0, s["u"], s["v"]]
        x = s["x"]
        y = s["y"]

        for i in range(3):
            for j in range(3):
                ata[i][j] += row[i] * row[j]
            atbx[i] += row[i] * x
            atby[i] += row[i] * y

    coeff_x = solve_3x3(ata, atbx)
    coeff_y = solve_3x3(ata, atby)
    return coeff_x, coeff_y


def apply_affine(coeff: list[float], u: float, v: float) -> float:
    return coeff[0] + coeff[1] * u + coeff[2] * v


def collect_avg_quat(client: AirToyMotionClient, seconds: float) -> tuple[dict[str, float], list[dict[str, float]]]:
    quats: list[dict[str, float]] = []
    t_end = time.time() + seconds

    for sample in client.iter_motion(timeout=2.0):
        if sample.quat is not None:
            quats.append(sample.quat)
        if time.time() >= t_end:
            break

    if not quats:
        raise RuntimeError("No quaternion samples received during calibration.")

    return quat_mean(quats), quats


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--socket", default=SOCKET_PATH)
    parser.add_argument("--mode", choices=["real", "fake"], default="real")
    parser.add_argument("--rate-hz", type=float, default=60.0)
    parser.add_argument("--calibration-seconds", type=float, default=1.0)
    parser.add_argument("--settle-seconds", type=float, default=0.35)
    parser.add_argument("--smooth", type=int, default=5)
    parser.add_argument("--margin", type=float, default=0.14)
    parser.add_argument("--yaw-sign", type=float, default=-1.0)
    parser.add_argument("--pitch-sign", type=float, default=-1.0)
    parser.add_argument("--deadzone-yaw-deg", type=float, default=0.6)
    parser.add_argument("--deadzone-pitch-deg", type=float, default=0.6)
    parser.add_argument("--vertical-axis", choices=["pitch", "roll"], default="pitch")
    args = parser.parse_args()

    x0, y0, w, h = main_display_bounds()
    cx = x0 + w / 2.0
    cy = y0 + h / 2.0
    mx = args.margin * w
    my = args.margin * h

    controller = choose_controller(args.mode)

    try:
        with AirToyMotionClient(args.socket) as client:
            print(client.hello())
            client.subscribe(groups=["quat"], rate_hz=args.rate_hz)

            print(f"Mode: {args.mode}")
            print("4-part calibration starting.")
            print("For each target, aim your HEAD at the cursor and hold steady.")

            targets = [
                ("LEFT",   x0 + mx,     cy),
                ("RIGHT",  x0 + w - mx, cy),
                ("TOP",    cx,          y0 + my),
                ("BOTTOM", cx,          y0 + h - my),
            ]

            target_quats: list[tuple[str, float, float, dict[str, float], list[dict[str, float]]]] = []

            for name, tx, ty in targets:
                print(f"\nLook at {name}")
                controller.move_to(tx, ty)
                time.sleep(args.settle_seconds)
                avg_q, raw_quats = collect_avg_quat(client, args.calibration_seconds)
                target_quats.append((name, tx, ty, avg_q, raw_quats))
                print(f"Captured {name}")

            all_quats: list[dict[str, float]] = []
            for _, _, _, _, raw_quats in target_quats:
                all_quats.extend(raw_quats)

            q_ref = quat_mean(all_quats)

            calib_rows: list[dict[str, float]] = []
            for name, tx, ty, avg_q, _ in target_quats:
                rel = relative_euler_deg(q_ref, avg_q)
                u = float(rel["yaw"]) * args.yaw_sign
                v = float(rel[args.vertical_axis]) * args.pitch_sign
                calib_rows.append({"name": name, "u": u, "v": v, "x": tx, "y": ty})

            coeff_x, coeff_y = fit_affine(calib_rows)

            center_u = sum(r["u"] for r in calib_rows) / len(calib_rows)
            center_v = sum(r["v"] for r in calib_rows) / len(calib_rows)

            print("\nCalibration complete.")
            print("Calibration samples:")
            for r in calib_rows:
                print(
                    f"  {r['name']:>6}  u={r['u']:+7.2f}  v={r['v']:+7.2f}  "
                    f"-> ({int(r['x'])},{int(r['y'])})"
                )

            print("\nAffine map:")
            print(f"  x = {coeff_x[0]:+.3f} + {coeff_x[1]:+.3f}*u + {coeff_x[2]:+.3f}*v")
            print(f"  y = {coeff_y[0]:+.3f} + {coeff_y[1]:+.3f}*u + {coeff_y[2]:+.3f}*v")
            print("\nMove your head to steer the cursor. Ctrl+C to stop.")

            u_hist = deque(maxlen=max(1, args.smooth))
            v_hist = deque(maxlen=max(1, args.smooth))
            last_print_t = 0.0

            for sample in client.iter_motion(timeout=2.0):
                if sample.quat is None:
                    continue

                rel = relative_euler_deg(q_ref, sample.quat)

                u = float(rel["yaw"]) * args.yaw_sign
                v = float(rel[args.vertical_axis]) * args.pitch_sign

                if abs(u - center_u) < args.deadzone_yaw_deg:
                    u = center_u
                if abs(v - center_v) < args.deadzone_pitch_deg:
                    v = center_v

                u_hist.append(u)
                v_hist.append(v)

                u_s = sum(u_hist) / len(u_hist)
                v_s = sum(v_hist) / len(v_hist)

                px = apply_affine(coeff_x, u_s, v_s)
                py = apply_affine(coeff_y, u_s, v_s)

                px = clamp(px, x0, x0 + w)
                py = clamp(py, y0, y0 + h)

                controller.move_to(px, py)

                now = time.time()
                if now - last_print_t > 0.08:
                    print(
                        f"\r"
                        f"u={u_s:+6.1f}°  "
                        f"v={v_s:+6.1f}°  "
                        f"cursor=({int(px):4d},{int(py):4d})",
                        end="",
                        flush=True,
                    )
                    last_print_t = now

    finally:
        controller.close()

if __name__ == "__main__": main()
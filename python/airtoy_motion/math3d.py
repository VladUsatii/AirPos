from __future__ import annotations
import math
from typing import Iterable, Mapping

def _qtuple(q: Mapping[str, float]): return ( float(q["x"]), float(q["y"]), float(q["z"]), float(q["w"]) )

def quat_normalize(q: Mapping[str, float]) -> dict[str, float]:
    x, y, z, w = _qtuple(q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0: raise ValueError("zero quaternion")
    return {"x": x / n, "y": y / n, "z": z / n, "w": w / n}

def quat_conjugate(q: Mapping[str, float]) -> dict[str, float]:
    x, y, z, w = _qtuple(q)
    return {"x": -x, "y": -y, "z": -z, "w": w}

def quat_mul(a: Mapping[str, float], b: Mapping[str, float]) -> dict[str, float]:
    ax, ay, az, aw = _qtuple(a)
    bx, by, bz, bw = _qtuple(b)
    return {
        "x": aw * bx + ax * bw + ay * bz - az * by,
        "y": aw * by - ax * bz + ay * bw + az * bx,
        "z": aw * bz + ax * by - ay * bx + az * bw,
        "w": aw * bw - ax * bx - ay * by - az * bz,
    }

def quat_mean(quats: Iterable[Mapping[str, float]]) -> dict[str, float]:
    sx = sy = sz = sw = 0.0
    count = 0

    for q in quats:
        qn = quat_normalize(q)
        sx += qn["x"]
        sy += qn["y"]
        sz += qn["z"]
        sw += qn["w"]
        count += 1

    if count == 0: raise ValueError("no quaternions to average")
    return quat_normalize({"x": sx / count, "y": sy / count, "z": sz / count, "w": sw / count})


def euler_deg_from_quat(q: Mapping[str, float]) -> dict[str, float]:
    qn = quat_normalize(q)
    x, y, z, w = _qtuple(qn)

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0: pitch = math.copysign(math.pi / 2.0, sinp)
    else: pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return { "roll": math.degrees(roll), "pitch": math.degrees(pitch), "yaw": math.degrees(yaw) }

def relative_yaw_deg(q_ref, q_cur, *, yaw_sign=1.0) -> float:
    q_ref_n = quat_normalize(q_ref)
    q_cur_n = quat_normalize(q_cur)
    q_rel = quat_mul(quat_conjugate(q_ref_n), q_cur_n)
    return yaw_sign * euler_deg_from_quat(q_rel)["yaw"]

def classify_horizontal(yaw_deg: float, *, deadzone_deg: float = 18.0) -> str:
    if abs(yaw_deg) <= deadzone_deg: return "screen"
    return "left" if yaw_deg > 0.0 else "right"
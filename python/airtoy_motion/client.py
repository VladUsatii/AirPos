from __future__ import annotations
import json, select, socket
from dataclasses import dataclass
from typing import Iterable, Iterator, Mapping, Sequence
from .math3d import euler_deg_from_quat, relative_yaw_deg

@dataclass(frozen=True)
class MotionSample:
    raw: dict

    @property
    def seq(self): return self.raw.get("seq")

    @property
    def quat(self): return self.raw.get("quat")

    @property
    def gravity(self): return self.raw.get("gravity_g")

    @property
    def rotation_rate(self): return self.raw.get("rotation_rate_rad_s")

    @property
    def user_accel(self): return self.raw.get("user_accel_g")

    def euler_deg(self):
        if self.quat is None: raise ValueError("sample has no quaternion")
        return euler_deg_from_quat(self.quat)

    def yaw_deg_from(self, q_ref: Mapping[str, float], *, yaw_sign: float = 1.0) -> float:
        if self.quat is None: raise ValueError("sample has no quaternion")
        return relative_yaw_deg(q_ref, self.quat, yaw_sign=yaw_sign)

class AirToyMotionClient:
    def __init__(self, socket_path: str = "/tmp/airtoy_motion.sock") -> None:
        self.socket_path = socket_path
        self.sock: socket.socket | None = None
        self._buf = bytearray()

    def __enter__(self) -> "AirToyMotionClient": return self.connect()
    def __exit__(self, exc_type, exc, tb) -> None: self.close()

    def connect(self) -> "AirToyMotionClient":
        if self.sock is not None: return self
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(self.socket_path)
        self.sock = sock
        return self

    def close(self) -> None:
        if self.sock is not None:
            try: self.sock.close()
            finally:
                self.sock = None
                self._buf.clear()

    def _require_sock(self) -> socket.socket:
        if self.sock is None: raise RuntimeError("client is not connected")
        return self.sock

    def _send(self, obj: dict) -> None:
        sock = self._require_sock()
        data = (json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8")
        sock.sendall(data)

    def _recv_line(self, timeout: float | None = None) -> str:
        sock = self._require_sock()

        while True:
            nl = self._buf.find(b"\n")
            if nl >= 0:
                line = bytes(self._buf[:nl])
                del self._buf[: nl + 1]
                return line.decode("utf-8")

            rlist, _, _ = select.select([sock], [], [], timeout)
            if not rlist: raise TimeoutError("timed out waiting for socket data")

            chunk = sock.recv(4096)
            if not chunk: raise ConnectionError("socket closed by producer")
            self._buf.extend(chunk)

    def recv_packet(self, timeout=None) -> dict:
        line = self._recv_line(timeout=timeout)
        return json.loads(line)

    def hello(self) -> dict:
        self._send({"op": "hello"})
        while True:
            pkt = self.recv_packet(timeout=2.0)
            if pkt.get("type") == "hello": return pkt

    def ping(self) -> dict:
        self._send({"op": "ping"})
        while True:
            pkt = self.recv_packet(timeout=2.0)
            if pkt.get("type") == "pong": return pkt

    def subscribe(self, groups: Sequence[str] = ("all",), rate_hz: float | None = None) -> dict:
        req: dict = {"op": "subscribe", "groups": list(groups)}
        if rate_hz is not None:
            req["rate_hz"] = float(rate_hz)
        self._send(req)

        while True:
            pkt = self.recv_packet(timeout=2.0)
            if pkt.get("type") == "control_ack" and pkt.get("op") == "subscribe":
                return pkt

    def unsubscribe(self) -> dict:
        self._send({"op": "unsubscribe"})
        while True:
            pkt = self.recv_packet(timeout=2.0)
            if pkt.get("type") == "control_ack" and pkt.get("op") == "unsubscribe":
                return pkt

    def snapshot(self, groups: Sequence[str] = ("all",), timeout: float = 2.0) -> MotionSample:
        self._send({"op": "snapshot", "groups": list(groups)})
        while True:
            pkt = self.recv_packet(timeout=timeout)
            if pkt.get("type") == "motion_snapshot": return MotionSample(pkt)
            if pkt.get("type") == "control_error": raise RuntimeError(pkt)

    def iter_motion(self, timeout=None) -> Iterator[MotionSample]:
        while True:
            pkt = self.recv_packet(timeout=timeout)
            if pkt.get("type") in ("motion", "motion_snapshot"): yield MotionSample(pkt)
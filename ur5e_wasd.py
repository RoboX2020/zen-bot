#!/usr/bin/env python3
"""
UR5e Keyboard (WASD) Jog Controller.

Modes:
  - extctrl (default): Works in Manual + Local mode with the UR External Control URCap.
    Launches extctrl_bridge.py via /usr/bin/python3 (firewall-allowed on macOS) on
    ports 50002 & 50003 and reads live pose/state passively from port 30003.
    Never touches RTDE input registers, avoiding fieldbus conflicts/C207A0.
  - rtde: Uses RTDE input registers (port 30004) + wasd_rtde.script.
  - direct: Sends speedl/movel directly on port 30003 (requires Remote Control).

Zero external pip dependencies.
"""

import argparse
import curses
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

DEFAULT_IP = "192.168.1.103"
DASHBOARD_PORT = 29999
REALTIME_PORT = 30003
RTDE_PORT = 30004
EXTCTRL_PORT = 50002
MOTION_PORT = 50003

SPEED_PRESETS = [
    ("Fine", 0.015, 0.08, 0.002, 0.02),
    ("Slow", 0.040, 0.18, 0.005, 0.05),
    ("Medium", 0.080, 0.30, 0.015, 0.10),
    ("Fast", 0.150, 0.50, 0.030, 0.18),
]

# Key -> (vx, vy, vz, wx, wy, wz) unit directions
KEY_AXES: Dict[str, Tuple[float, float, float, float, float, float]] = {
    "w": (1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "a": (0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    "d": (0.0, -1.0, 0.0, 0.0, 0.0, 0.0),
    "q": (0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    "e": (0.0, 0.0, -1.0, 0.0, 0.0, 0.0),
    "u": (0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
    "o": (0.0, 0.0, 0.0, -1.0, 0.0, 0.0),
    "i": (0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
    "k": (0.0, 0.0, 0.0, 0.0, -1.0, 0.0),
    "j": (0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    "l": (0.0, 0.0, 0.0, 0.0, 0.0, -1.0),
}

ROBOT_MODES = {
    -1: "NO_CONTROLLER",
    0: "DISCONNECTED",
    1: "CONFIRM_SAFETY",
    2: "BOOTING",
    3: "POWER_OFF",
    4: "POWER_ON",
    5: "IDLE",
    6: "BACKDRIVE",
    7: "RUNNING",
    8: "UPDATING_FIRMWARE",
}

SAFETY_MODES = {
    1: "NORMAL",
    2: "REDUCED",
    3: "PROTECTIVE_STOP",
    4: "RECOVERY",
    5: "SAFEGUARD_STOP",
    6: "SYSTEM_EMERGENCY_STOP",
    7: "ROBOT_EMERGENCY_STOP",
    8: "VIOLATION",
    9: "FAULT",
}

RUNTIME_STATES = {
    0: "STOPPING",
    1: "STOPPED",
    2: "PLAYING",
    3: "PAUSING",
    4: "PAUSED",
    5: "RESUMING",
}


def build_extctrl_script(reg_base: int) -> str:
    return f"""def wasd_rtde():
  lh = -1
  st = 0
  while (True):
    h = read_input_integer_register({reg_base + 1})
    if (h != lh):
      lh = h
      st = 0
    else:
      st = st + 1
    end
    if (read_input_integer_register({reg_base}) == 1 and st < 15):
      v = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      i = 0
      while (i < 6):
        v[i] = read_input_float_register({reg_base} + i)
        i = i + 1
      end
      speedl(v, 0.8, 0.04)
    else:
      stopl(1.5)
      sync()
    end
  end
end
wasd_rtde()
"""


# ---------------------------------------------------------------------------
# 3D Rotation helpers (Rodrigues / axis-angle)
# ---------------------------------------------------------------------------

def rotvec_to_mat(rx: float, ry: float, rz: float) -> List[List[float]]:
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-12:
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    kx, ky, kz = rx / theta, ry / theta, rz / theta
    c = math.cos(theta)
    s = math.sin(theta)
    v = 1.0 - c
    return [
        [kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s],
        [ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s],
        [kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c],
    ]


def mat_mul(A: List[List[float]], B: List[List[float]]) -> List[List[float]]:
    return [
        [sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def mat_vec(M: List[List[float]], v: Tuple[float, float, float]) -> Tuple[float, float, float]:
    return (
        M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
        M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
        M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
    )


def mat_to_rotvec(R: List[List[float]]) -> Tuple[float, float, float]:
    trace = R[0][0] + R[1][1] + R[2][2]
    cos_theta = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
    theta = math.acos(cos_theta)
    if theta < 1e-12:
        return (0.0, 0.0, 0.0)
    if abs(theta - math.pi) < 1e-6:
        xx = max(0.0, (R[0][0] + 1.0) * 0.5)
        yy = max(0.0, (R[1][1] + 1.0) * 0.5)
        zz = max(0.0, (R[2][2] + 1.0) * 0.5)
        if xx >= yy and xx >= zz:
            x = math.sqrt(xx)
            y = (R[0][1] + R[1][0]) / (4.0 * x)
            z = (R[0][2] + R[2][0]) / (4.0 * x)
        elif yy >= xx and yy >= zz:
            y = math.sqrt(yy)
            x = (R[0][1] + R[1][0]) / (4.0 * y)
            z = (R[1][2] + R[2][1]) / (4.0 * y)
        else:
            z = math.sqrt(zz)
            x = (R[0][2] + R[2][0]) / (4.0 * z)
            y = (R[1][2] + R[2][1]) / (4.0 * z)
        norm = math.sqrt(x * x + y * y + z * z) or 1.0
        return (theta * x / norm, theta * y / norm, theta * z / norm)

    denom = 2.0 * math.sin(theta)
    return (
        (R[2][1] - R[1][2]) / denom * theta,
        (R[0][2] - R[2][0]) / denom * theta,
        (R[1][0] - R[0][1]) / denom * theta,
    )


# ---------------------------------------------------------------------------
# Robot State & Networking
# ---------------------------------------------------------------------------

@dataclass
class RobotState:
    connected: bool = False
    last_packet_time: float = 0.0
    q_actual: Tuple[float, ...] = (0.0,) * 6
    tcp_actual: Tuple[float, ...] = (0.0,) * 6
    tcp_speed: Tuple[float, ...] = (0.0,) * 6
    robot_mode: int = -1
    safety_mode: int = 0
    runtime_state: int = 1
    program_state_str: str = "UNKNOWN"
    remote_control: Optional[bool] = None
    ext_ctrl_sent: bool = False
    motion_connected: bool = False
    reg_base: int = 24
    last_error: str = ""
    last_command: str = ""
    lock: threading.Lock = field(default_factory=threading.Lock)


def detect_local_ip(robot_ip: str) -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((robot_ip, DASHBOARD_PORT))
            return s.getsockname()[0]
    except Exception:
        return "192.168.1.100"


def dashboard_cmd(host: str, cmd: str, timeout: float = 1.5) -> str:
    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    res = socket.getaddrinfo(host, DASHBOARD_PORT, family, socket.SOCK_STREAM)
    af, socktype, proto, _, sa = res[0]
    with socket.socket(af, socktype, proto) as s:
        s.settimeout(timeout)
        s.connect(sa)
        s.recv(1024)
        s.sendall((cmd.strip() + "\n").encode("utf-8"))
        return s.recv(4096).decode("utf-8", errors="replace").strip()


class UR5eClient:
    def __init__(self, ip: str, mode: str = "extctrl", dry_run: bool = False) -> None:
        self.ip = ip
        self.mode = mode  # "extctrl", "rtde", or "direct"
        self.dry_run = dry_run
        self.host_ip = detect_local_ip(ip)
        self.state = RobotState()
        self._stop_event = threading.Event()
        self._cmd_lock = threading.Lock()
        self._desired_vel: Tuple[float, float, float, float, float, float] = (0.0,) * 6
        self._move_active: bool = False
        self._step_until: float = 0.0
        self._rt_sock: Optional[socket.socket] = None
        self._rt_lock = threading.Lock()
        self._bridge_proc: Optional[subprocess.Popen] = None
        self._bridge_lock = threading.Lock()
        self._threads: List[threading.Thread] = []

    def start(self) -> None:
        if self.dry_run:
            with self.state.lock:
                self.state.connected = True
                self.state.remote_control = self.mode == "direct"
                self.state.robot_mode = 7
                self.state.safety_mode = 1
                self.state.runtime_state = 2
                self.state.program_state_str = "PLAYING (DRY RUN)"
                self.state.motion_connected = self.mode == "extctrl"
                self.state.tcp_actual = (0.30, -0.20, 0.35, 0.0, math.pi, 0.0)
            return

        self.refresh_dashboard()
        self._stop_event.clear()

        if self.mode == "extctrl":
            self._start_bridge()
            t_rt = threading.Thread(target=self._realtime_rx_loop, daemon=True)
            t_db = threading.Thread(target=self._dashboard_poll_loop, daemon=True)
            self._threads.extend([t_rt, t_db])
            t_rt.start()
            t_db.start()
        elif self.mode == "rtde":
            t_ext = threading.Thread(target=self._rtde_extctrl_server_loop, daemon=True)
            t_rtde = threading.Thread(target=self._rtde_loop, daemon=True)
            self._threads.extend([t_ext, t_rtde])
            t_ext.start()
            t_rtde.start()
        else:
            t_rt = threading.Thread(target=self._realtime_rx_loop, daemon=True)
            t_db = threading.Thread(target=self._dashboard_poll_loop, daemon=True)
            self._threads.extend([t_rt, t_db])
            t_rt.start()
            t_db.start()

    def stop(self) -> None:
        self.send_stop()
        self._stop_event.set()
        with self._bridge_lock:
            proc = self._bridge_proc
            self._bridge_proc = None
        if proc is not None:
            try:
                if proc.stdin:
                    proc.stdin.write(json.dumps({"cmd": "quit"}) + "\n")
                    proc.stdin.flush()
            except Exception:
                pass
            try:
                proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        with self._rt_lock:
            if self._rt_sock is not None:
                try:
                    self._rt_sock.close()
                except Exception:
                    pass
                self._rt_sock = None

    def _start_bridge(self) -> None:
        bridge_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "extctrl_bridge.py")
        py_bin = "/usr/bin/python3" if os.path.exists("/usr/bin/python3") else sys.executable
        proc = subprocess.Popen(
            [py_bin, bridge_path, self.host_ip, str(EXTCTRL_PORT), str(MOTION_PORT)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        with self._bridge_lock:
            self._bridge_proc = proc
        t_rd = threading.Thread(target=self._bridge_stdout_loop, args=(proc,), daemon=True)
        self._threads.append(t_rd)
        t_rd.start()

    def _bridge_stdout_loop(self, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        for line in proc.stdout:
            if self._stop_event.is_set():
                break
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except Exception:
                with self.state.lock:
                    self.state.last_error = f"Bridge: {line}"
                continue
            ev = msg.get("event")
            with self.state.lock:
                if ev == "extctrl_sent":
                    self.state.ext_ctrl_sent = True
                elif ev == "motion_connected":
                    self.state.motion_connected = True
                    self.state.last_error = ""
                elif ev == "motion_disconnected":
                    self.state.motion_connected = False
                elif ev == "error":
                    self.state.last_error = str(msg.get("message", ""))

    def _push_bridge_cmd(self, active: bool, vel: Tuple[float, ...], dur: float = 0.0) -> None:
        with self._bridge_lock:
            proc = self._bridge_proc
        if proc is None or proc.stdin is None:
            return
        payload = json.dumps({"active": active, "vel": list(vel), "dur": dur}) + "\n"
        try:
            proc.stdin.write(payload)
            proc.stdin.flush()
        except Exception:
            pass

    def refresh_dashboard(self) -> None:
        if self.dry_run:
            return
        try:
            rc = dashboard_cmd(self.ip, "is in remote control")
            ps = dashboard_cmd(self.ip, "programState")
            with self.state.lock:
                self.state.remote_control = rc.lower().endswith("true")
                self.state.program_state_str = ps
                self.state.last_error = ""
        except Exception as exc:
            with self.state.lock:
                self.state.last_error = f"Dashboard {self.ip}:29999 failed: {exc}"

    def _dashboard_poll_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                ps = dashboard_cmd(self.ip, "programState", timeout=1.0)
                with self.state.lock:
                    self.state.program_state_str = ps
            except Exception:
                pass
            for _ in range(10):
                if self._stop_event.is_set():
                    return
                time.sleep(0.1)

    def dashboard_action(self, cmd: str) -> str:
        if self.dry_run:
            with self.state.lock:
                self.state.last_command = f"[DRY] dashboard: {cmd}"
            return "DRY RUN"
        try:
            reply = dashboard_cmd(self.ip, cmd)
            if "not allowed" in reply.lower():
                with self.state.lock:
                    self.state.last_error = f"Dashboard '{cmd}': {reply}"
            self.refresh_dashboard()
            return reply
        except Exception as exc:
            with self.state.lock:
                self.state.last_error = f"Dashboard '{cmd}' failed: {exc}"
            return str(exc)

    def _recv_exact(self, sock: socket.socket, n: int) -> Optional[bytes]:
        chunks = []
        remaining = n
        while remaining > 0 and not self._stop_event.is_set():
            chunk = sock.recv(remaining)
            if not chunk:
                return None
            chunks.append(chunk)
            remaining -= len(chunk)
        return b"".join(chunks) if remaining == 0 else None

    def _realtime_rx_loop(self) -> None:
        while not self._stop_event.is_set():
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(2.0)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.connect((self.ip, REALTIME_PORT))
                with self._rt_lock:
                    self._rt_sock = sock
                with self.state.lock:
                    self.state.connected = True
                    self.state.last_error = ""

                while not self._stop_event.is_set():
                    hdr = self._recv_exact(sock, 4)
                    if not hdr:
                        break
                    (pkt_len,) = struct.unpack("!i", hdr)
                    if pkt_len < 4 or pkt_len > 16384:
                        break
                    body = self._recv_exact(sock, pkt_len - 4)
                    if not body:
                        break
                    pkt = hdr + body
                    if len(pkt) >= 820:
                        q_actual = struct.unpack_from("!6d", pkt, 252)
                        tcp_actual = struct.unpack_from("!6d", pkt, 444)
                        tcp_speed = struct.unpack_from("!6d", pkt, 492)
                        robot_mode = int(round(struct.unpack_from("!d", pkt, 756)[0]))
                        safety_mode = int(round(struct.unpack_from("!d", pkt, 812)[0]))
                        with self.state.lock:
                            self.state.q_actual = q_actual
                            self.state.tcp_actual = tcp_actual
                            self.state.tcp_speed = tcp_speed
                            self.state.robot_mode = robot_mode
                            self.state.safety_mode = safety_mode
                            self.state.last_packet_time = time.time()
            except Exception as exc:
                with self.state.lock:
                    self.state.connected = False
                    self.state.last_error = f"RT {self.ip}:{REALTIME_PORT}: {exc}"
                time.sleep(1.0)
            finally:
                with self._rt_lock:
                    if self._rt_sock is sock:
                        self._rt_sock = None
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass

    def _rtde_extctrl_server_loop(self) -> None:
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.settimeout(1.0)
            srv.bind(("0.0.0.0", EXTCTRL_PORT))
            srv.listen(2)
        except Exception:
            return
        try:
            while not self._stop_event.is_set():
                try:
                    conn, _addr = srv.accept()
                except socket.timeout:
                    continue
                try:
                    with self.state.lock:
                        reg_base = self.state.reg_base
                    conn.sendall(build_extctrl_script(reg_base).encode("utf-8"))
                    with self.state.lock:
                        self.state.ext_ctrl_sent = True
                except Exception:
                    pass
                finally:
                    try:
                        conn.close()
                    except Exception:
                        pass
        finally:
            srv.close()

    def _rtde_send_ctrl(self, sock: socket.socket, cmd: int, payload: bytes = b"") -> bytes:
        sock.sendall(struct.pack("!HB", len(payload) + 3, cmd) + payload)
        while True:
            hdr = self._recv_exact(sock, 3)
            if not hdr:
                raise ConnectionError("RTDE connection closed during handshake")
            size, rcmd = struct.unpack("!HB", hdr)
            body = self._recv_exact(sock, size - 3) if size > 3 else b""
            if body is None:
                raise ConnectionError("RTDE truncated handshake packet")
            if rcmd == cmd:
                return body

    def _rtde_loop(self) -> None:
        out_vars = b"actual_q,actual_TCP_pose,actual_TCP_speed,robot_mode,safety_mode,runtime_state"
        hb = 0
        while not self._stop_event.is_set():
            sock = None
            in_id = 0
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(2.0)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.connect((self.ip, RTDE_PORT))

                ver_rep = self._rtde_send_ctrl(sock, 86, struct.pack("!H", 2))
                if not ver_rep or ver_rep[0] != 1:
                    raise RuntimeError("RTDE protocol v2 rejected")

                out_rep = self._rtde_send_ctrl(sock, 79, struct.pack("!d", 50.0) + out_vars)
                out_id = out_rep[0]
                if out_id == 0:
                    raise RuntimeError(f"RTDE output setup failed: {out_rep[1:]!r}")

                chosen_base = 24
                last_in_err = b""
                for base in (24, 30, 36, 0, 6, 12, 18):
                    dvars = ",".join(f"input_double_register_{i}" for i in range(base, base + 6))
                    ivars = f"input_int_register_{base},input_int_register_{base + 1}"
                    in_rep = self._rtde_send_ctrl(sock, 73, (dvars + "," + ivars).encode())
                    if in_rep[0] != 0:
                        in_id = in_rep[0]
                        chosen_base = base
                        break
                    last_in_err = in_rep[1:]
                if in_id == 0:
                    raise RuntimeError(f"RTDE input setup failed: {last_in_err!r}")

                start_rep = self._rtde_send_ctrl(sock, 83)
                if not start_rep or start_rep[0] != 1:
                    raise RuntimeError("RTDE start rejected")

                with self.state.lock:
                    self.state.connected = True
                    self.state.reg_base = chosen_base
                    self.state.last_error = ""

                last_tx = 0.0
                while not self._stop_event.is_set():
                    now = time.time()
                    if now - last_tx >= 0.02:
                        with self._cmd_lock:
                            if self._step_until > 0.0 and now >= self._step_until:
                                self._move_active = False
                                self._step_until = 0.0
                                self._desired_vel = (0.0,) * 6
                            vel = self._desired_vel
                            active = 1 if self._move_active else 0
                        hb = (hb + 1) % 1_000_000
                        payload = struct.pack("!B6d2i", in_id, *vel, active, hb)
                        sock.sendall(struct.pack("!HB", len(payload) + 3, 85) + payload)
                        last_tx = now

                    sock.settimeout(0.02)
                    try:
                        hdr = sock.recv(3)
                    except socket.timeout:
                        continue
                    if not hdr:
                        break
                    while len(hdr) < 3:
                        more = sock.recv(3 - len(hdr))
                        if not more:
                            hdr = b""
                            break
                        hdr += more
                    if not hdr:
                        break
                    size, rcmd = struct.unpack("!HB", hdr)
                    sock.settimeout(1.0)
                    body = self._recv_exact(sock, size - 3) if size > 3 else b""
                    if body is None:
                        break
                    if rcmd == 85 and len(body) >= 157 and body[0] == out_id:
                        vals = struct.unpack_from("!B6d6d6diiI", body, 0)
                        with self.state.lock:
                            self.state.q_actual = vals[1:7]
                            self.state.tcp_actual = vals[7:13]
                            self.state.tcp_speed = vals[13:19]
                            self.state.robot_mode = vals[19]
                            self.state.safety_mode = vals[20]
                            self.state.runtime_state = vals[21]
                            self.state.program_state_str = RUNTIME_STATES.get(vals[21], str(vals[21]))
                            self.state.last_packet_time = time.time()
            except Exception as exc:
                with self.state.lock:
                    self.state.connected = False
                    self.state.last_error = f"RTDE {self.ip}:{RTDE_PORT}: {exc}"
                time.sleep(0.8)
            finally:
                if sock is not None:
                    if in_id:
                        try:
                            sock.sendall(struct.pack("!HB6d2i", 3 + 57, 85, in_id, 0, 0, 0, 0, 0, 0, 0, hb))
                        except Exception:
                            pass
                    try:
                        sock.close()
                    except Exception:
                        pass

    def _send_direct_script(self, script: str) -> bool:
        line = script.rstrip() + "\n"
        with self.state.lock:
            self.state.last_command = line.strip()
        if self.dry_run:
            return True
        with self._rt_lock:
            sock = self._rt_sock
            if sock is None:
                return False
            try:
                sock.sendall(line.encode("utf-8"))
                return True
            except Exception as exc:
                with self.state.lock:
                    self.state.last_error = f"Send failed: {exc}"
                return False

    def send_speedl(
        self,
        vel: Tuple[float, float, float, float, float, float],
        acc: float = 0.6,
        dt: float = 0.25,
    ) -> bool:
        v_str = ", ".join(f"{x:.4f}" for x in vel)
        if self.mode == "extctrl":
            if not self.dry_run:
                self._push_bridge_cmd(True, vel)
            with self.state.lock:
                self.state.last_command = f"extctrl speedl([{v_str}])"
            return True
        if self.mode == "rtde":
            with self._cmd_lock:
                self._desired_vel = vel
                self._move_active = True
                self._step_until = 0.0
            with self.state.lock:
                self.state.last_command = f"rtde speedl([{v_str}])"
            return True
        return self._send_direct_script(f"speedl([{v_str}], a={acc:.3f}, t={dt:.3f})")

    def send_stop(self, acc: float = 1.5) -> bool:
        if self.mode == "extctrl":
            if not self.dry_run:
                self._push_bridge_cmd(False, (0.0,) * 6)
            with self.state.lock:
                self.state.last_command = "extctrl stop"
            return True
        if self.mode == "rtde":
            with self._cmd_lock:
                self._desired_vel = (0.0,) * 6
                self._move_active = False
                self._step_until = 0.0
            with self.state.lock:
                self.state.last_command = "rtde stop (m=0)"
            return True
        return self._send_direct_script(f"stopl({acc:.3f})")

    def send_step_jog(
        self,
        delta: Tuple[float, float, float, float, float, float],
        lin_speed: float,
        ang_speed: float,
        tool_frame: bool,
    ) -> bool:
        with self.state.lock:
            tcp = self.state.tcp_actual
        dx, dy, dz, drx, dry, drz = delta

        if self.mode in ("extctrl", "rtde"):
            lin_dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            ang_dist = math.sqrt(drx * drx + dry * dry + drz * drz)
            dur = max(
                lin_dist / max(lin_speed, 1e-4) if lin_dist > 0 else 0.0,
                ang_dist / max(ang_speed, 1e-4) if ang_dist > 0 else 0.0,
                0.04,
            )
            vel = (dx / dur, dy / dur, dz / dur, drx / dur, dry / dur, drz / dur)
            if tool_frame:
                R = rotvec_to_mat(tcp[3], tcp[4], tcp[5])
                vel = (*mat_vec(R, vel[:3]), *mat_vec(R, vel[3:]))
            if self.mode == "extctrl":
                if not self.dry_run:
                    self._push_bridge_cmd(True, vel, dur=dur)
                with self.state.lock:
                    self.state.last_command = f"extctrl step {dur*1000:.0f}ms"
                return True
            with self._cmd_lock:
                self._desired_vel = vel
                self._move_active = True
                self._step_until = time.time() + dur
            with self.state.lock:
                self.state.last_command = f"rtde step {dur*1000:.0f}ms"
            return True

        R_cur = rotvec_to_mat(tcp[3], tcp[4], tcp[5])
        if tool_frame:
            tdx, tdy, tdz = mat_vec(R_cur, (dx, dy, dz))
            R_new = mat_mul(R_cur, rotvec_to_mat(drx, dry, drz))
        else:
            tdx, tdy, tdz = dx, dy, dz
            R_new = mat_mul(rotvec_to_mat(drx, dry, drz), R_cur)

        nrx, nry, nrz = mat_to_rotvec(R_new)
        pose = (tcp[0] + tdx, tcp[1] + tdy, tcp[2] + tdz, nrx, nry, nrz)
        p_str = ", ".join(f"{x:.5f}" for x in pose)
        return self._send_direct_script(f"movel(p[{p_str}], a=0.500, v=0.150)")


# ---------------------------------------------------------------------------
# Velocity computation from active keys
# ---------------------------------------------------------------------------

def compute_velocity(
    active_keys: Set[str],
    lin_speed: float,
    ang_speed: float,
    tool_frame: bool,
    tcp_pose: Tuple[float, ...],
) -> Tuple[float, float, float, float, float, float]:
    vx = vy = vz = wx = wy = wz = 0.0
    for k in active_keys:
        vec = KEY_AXES.get(k)
        if vec is None:
            continue
        vx += vec[0]
        vy += vec[1]
        vz += vec[2]
        wx += vec[3]
        wy += vec[4]
        wz += vec[5]

    lin_norm = math.sqrt(vx * vx + vy * vy + vz * vz)
    if lin_norm > 1.0:
        vx, vy, vz = vx / lin_norm, vy / lin_norm, vz / lin_norm
    ang_norm = math.sqrt(wx * wx + wy * wy + wz * wz)
    if ang_norm > 1.0:
        wx, wy, wz = wx / ang_norm, wy / ang_norm, wz / ang_norm

    lin_v = (vx * lin_speed, vy * lin_speed, vz * lin_speed)
    ang_v = (wx * ang_speed, wy * ang_speed, wz * ang_speed)

    if tool_frame:
        R = rotvec_to_mat(tcp_pose[3], tcp_pose[4], tcp_pose[5])
        lin_v = mat_vec(R, lin_v)
        ang_v = mat_vec(R, ang_v)

    return (*lin_v, *ang_v)


# ---------------------------------------------------------------------------
# Tkinter GUI Controller (instant KeyPress + KeyRelease)
# ---------------------------------------------------------------------------

def run_gui(client: UR5eClient) -> None:
    import tkinter as tk

    root = tk.Tk()
    root.title(f"UR5e WASD Control ({client.mode.upper()}) — {client.ip}")
    root.geometry("740x540")
    root.configure(bg="#11161d")

    active_keys: Set[str] = set()
    release_timers: Dict[str, str] = {}
    preset_idx = [1]  # Slow default
    tool_frame = [False]
    step_mode = [False]
    was_moving = [False]

    def stop_all() -> None:
        for tid in list(release_timers.values()):
            try:
                root.after_cancel(tid)
            except Exception:
                pass
        release_timers.clear()
        active_keys.clear()
        client.send_stop()
        was_moving[0] = False

    def on_key_press(event: "tk.Event") -> None:
        k = (event.keysym or "").lower()
        if k in ("plus", "equal", "bracketright"):
            preset_idx[0] = min(len(SPEED_PRESETS) - 1, preset_idx[0] + 1)
            return
        if k in ("minus", "underscore", "bracketleft"):
            preset_idx[0] = max(0, preset_idx[0] - 1)
            return
        if k == "t":
            stop_all()
            tool_frame[0] = not tool_frame[0]
            return
        if k == "m":
            stop_all()
            step_mode[0] = not step_mode[0]
            return
        if k == "space":
            stop_all()
            return
        if k == "p":
            client.dashboard_action("power on")
            time.sleep(0.2)
            client.dashboard_action("brake release")
            return
        if k == "r":
            client.refresh_dashboard()
            return
        if k == "x":
            client.dashboard_action("unlock protective stop")
            return
        if k == "escape":
            stop_all()
            root.destroy()
            return

        if k in KEY_AXES:
            if k in release_timers:
                try:
                    root.after_cancel(release_timers.pop(k))
                except Exception:
                    pass
            if step_mode[0]:
                _, lin_spd, ang_spd, lin_step, ang_step = SPEED_PRESETS[preset_idx[0]]
                vec = KEY_AXES[k]
                delta = (
                    vec[0] * lin_step,
                    vec[1] * lin_step,
                    vec[2] * lin_step,
                    vec[3] * ang_step,
                    vec[4] * ang_step,
                    vec[5] * ang_step,
                )
                client.send_step_jog(delta, lin_spd, ang_spd, tool_frame[0])
            else:
                active_keys.add(k)

    def _finalize_release(k: str) -> None:
        release_timers.pop(k, None)
        active_keys.discard(k)
        if not active_keys and was_moving[0]:
            client.send_stop()
            was_moving[0] = False

    def on_key_release(event: "tk.Event") -> None:
        k = (event.keysym or "").lower()
        if k in KEY_AXES and not step_mode[0]:
            if k in release_timers:
                try:
                    root.after_cancel(release_timers[k])
                except Exception:
                    pass
            release_timers[k] = root.after(30, lambda key=k: _finalize_release(key))

    root.bind("<KeyPress>", on_key_press)
    root.bind("<KeyRelease>", on_key_release)
    root.bind("<FocusOut>", lambda _e: stop_all())

    status_var = tk.StringVar()
    pose_var = tk.StringVar()
    joints_var = tk.StringVar()
    cmd_var = tk.StringVar()
    err_var = tk.StringVar()

    font_mono = ("Menlo", 12)
    font_title = ("Menlo", 15, "bold")

    tk.Label(root, text="UR5e WASD KEYBOARD CONTROLLER", font=font_title, fg="#58a6ff", bg="#11161d").pack(pady=(12, 6))

    help_text = (
        "XYZ Move:   W(+X) S(-X)   A(+Y) D(-Y)   Q(+Z) E(-Z)\n"
        "Orient:     U/O (Rx +/-)  I/K (Ry +/-)  J/L (Rz +/-)\n"
        "Controls:   [+/-] Speed   [T] Base/Tool Frame   [M] Hold/Step\n"
        "Safety:     [SPACE] STOP  [P] Power+Brakes  [X] Unlock P-Stop\n"
        "            [R] Refresh   [ESC] Quit"
    )
    tk.Label(root, text=help_text, font=("Menlo", 11), fg="#c9d1d9", bg="#161b22", justify="left", padx=12, pady=10).pack(fill="x", padx=16, pady=6)

    for var, color in [
        (status_var, "#7ee787"),
        (pose_var, "#f0f6fc"),
        (joints_var, "#d2a8ff"),
        (cmd_var, "#8b949e"),
        (err_var, "#ff7b72"),
    ]:
        tk.Label(root, textvariable=var, font=font_mono, fg=color, bg="#11161d", justify="left", anchor="w").pack(fill="x", padx=18, pady=3)

    def tick() -> None:
        name, lin_spd, ang_spd, lin_step, _ = SPEED_PRESETS[preset_idx[0]]
        with client.state.lock:
            connected = client.state.connected
            tcp = client.state.tcp_actual
            q = client.state.q_actual
            rm = ROBOT_MODES.get(client.state.robot_mode, str(client.state.robot_mode))
            sm = SAFETY_MODES.get(client.state.safety_mode, str(client.state.safety_mode))
            prog_str = client.state.program_state_str
            rc = client.state.remote_control
            ext_sent = client.state.ext_ctrl_sent
            mot_conn = client.state.motion_connected
            err = client.state.last_error
            last_cmd = client.state.last_command

        if not step_mode[0]:
            if active_keys:
                vel = compute_velocity(active_keys, lin_spd, ang_spd, tool_frame[0], tcp)
                client.send_speedl(vel, acc=max(0.4, lin_spd * 5.0), dt=0.25)
                was_moving[0] = True
            elif was_moving[0]:
                client.send_stop()
                was_moving[0] = False

        frame_str = "TOOL" if tool_frame[0] else "BASE"
        mode_str = f"STEP ({lin_step*1000:.0f}mm)" if step_mode[0] else f"HOLD ({lin_spd*1000:.0f}mm/s)"
        held = ",".join(sorted(active_keys)).upper() or "-"
        ready = (client.mode == "extctrl" and mot_conn) or (client.mode != "extctrl" and "PLAYING" in prog_str)
        warn = "" if ready else "  <-- Press STOP then PLAY on Teach Pendant!"
        status_var.set(
            f"Link: {'OK' if connected else 'DOWN'} ({client.mode.upper()}) | Robot: {rm} | Safety: {sm}\n"
            f"Program: {prog_str}{warn}\n"
            f"Bridge: 50002={'SENT' if ext_sent else 'waiting'}  50003={'CONNECTED' if mot_conn else 'waiting'} | Remote: {rc}\n"
            f"Preset: {name} | {mode_str} | Frame: {frame_str} | Keys: {held}"
        )
        pose_var.set(
            f"TCP (m,rad): X={tcp[0]:+.4f}  Y={tcp[1]:+.4f}  Z={tcp[2]:+.4f}  "
            f"Rx={tcp[3]:+.3f}  Ry={tcp[4]:+.3f}  Rz={tcp[5]:+.3f}"
        )
        q_deg = [math.degrees(x) for x in q]
        joints_var.set("Joints (deg): " + "  ".join(f"J{idx+1}={val:+.1f}" for idx, val in enumerate(q_deg)))
        cmd_var.set(f"Last cmd: {last_cmd}")
        err_var.set(err)
        root.after(40, tick)

    root.protocol("WM_DELETE_WINDOW", lambda: (stop_all(), root.destroy()))
    root.after(40, tick)
    root.mainloop()


# ---------------------------------------------------------------------------
# Terminal Curses Controller (--cli fallback)
# ---------------------------------------------------------------------------

def run_cli(client: UR5eClient) -> None:
    def _curses_main(stdscr: "curses.window") -> None:
        curses.curs_set(0)
        stdscr.nodelay(True)
        stdscr.timeout(40)

        preset_idx = 1
        tool_frame = False
        step_mode = False
        key_last_seen: Dict[str, float] = {}
        was_moving = False
        hold_ttl = 0.42

        while True:
            now = time.time()
            ch = stdscr.getch()
            while ch != -1:
                if ch == 27:
                    client.send_stop()
                    return
                if ch == ord(" "):
                    key_last_seen.clear()
                    client.send_stop()
                    was_moving = False
                elif ch in (ord("+"), ord("="), ord("]")):
                    preset_idx = min(len(SPEED_PRESETS) - 1, preset_idx + 1)
                elif ch in (ord("-"), ord("_"), ord("[")):
                    preset_idx = max(0, preset_idx - 1)
                elif ch in (ord("t"), ord("T")):
                    key_last_seen.clear()
                    client.send_stop()
                    tool_frame = not tool_frame
                elif ch in (ord("m"), ord("M")):
                    key_last_seen.clear()
                    client.send_stop()
                    step_mode = not step_mode
                elif ch in (ord("p"), ord("P")):
                    client.dashboard_action("power on")
                    time.sleep(0.2)
                    client.dashboard_action("brake release")
                elif ch in (ord("r"), ord("R")):
                    client.refresh_dashboard()
                elif ch in (ord("x"), ord("X")):
                    client.dashboard_action("unlock protective stop")
                elif 0 <= ch < 256:
                    k = chr(ch).lower()
                    if k in KEY_AXES:
                        if step_mode:
                            _, lin_spd, ang_spd, lin_step, ang_step = SPEED_PRESETS[preset_idx]
                            vec = KEY_AXES[k]
                            delta = (
                                vec[0] * lin_step,
                                vec[1] * lin_step,
                                vec[2] * lin_step,
                                vec[3] * ang_step,
                                vec[4] * ang_step,
                                vec[5] * ang_step,
                            )
                            client.send_step_jog(delta, lin_spd, ang_spd, tool_frame)
                        else:
                            key_last_seen[k] = now
                ch = stdscr.getch()

            active_keys = {k for k, ts in key_last_seen.items() if now - ts <= hold_ttl}
            key_last_seen = {k: key_last_seen[k] for k in active_keys}

            name, lin_spd, ang_spd, lin_step, _ = SPEED_PRESETS[preset_idx]
            with client.state.lock:
                connected = client.state.connected
                tcp = client.state.tcp_actual
                q = client.state.q_actual
                rm = ROBOT_MODES.get(client.state.robot_mode, str(client.state.robot_mode))
                sm = SAFETY_MODES.get(client.state.safety_mode, str(client.state.safety_mode))
                prog_str = client.state.program_state_str
                rc = client.state.remote_control
                ext_sent = client.state.ext_ctrl_sent
                mot_conn = client.state.motion_connected
                err = client.state.last_error
                last_cmd = client.state.last_command

            if not step_mode:
                if active_keys:
                    vel = compute_velocity(active_keys, lin_spd, ang_spd, tool_frame, tcp)
                    client.send_speedl(vel, acc=max(0.4, lin_spd * 5.0), dt=0.25)
                    was_moving = True
                elif was_moving:
                    client.send_stop()
                    was_moving = False

            stdscr.erase()
            frame_str = "TOOL" if tool_frame else "BASE"
            mode_str = f"STEP ({lin_step*1000:.0f}mm)" if step_mode else f"HOLD ({lin_spd*1000:.0f}mm/s)"
            held = ",".join(sorted(active_keys)).upper() or "-"
            ready = (client.mode == "extctrl" and mot_conn) or (client.mode != "extctrl" and "PLAYING" in prog_str)
            warn = "" if ready else " <-- Press STOP then PLAY on Teach Pendant!"
            lines = [
                f"UR5e WASD CONTROL ({client.mode.upper()} CLI) — {client.ip}",
                "--------------------------------------------------------------------",
                "XYZ: W(+X) S(-X)  A(+Y) D(-Y)  Q(+Z) E(-Z)",
                "Rot: U/O(Rx) I/K(Ry) J/L(Rz) | +/- Speed | T Frame | M Mode",
                "SPACE Stop | P Power+Brakes | X Unlock P-Stop | R Refresh | ESC Quit",
                "--------------------------------------------------------------------",
                f"Link: {'OK' if connected else 'DOWN'} | Robot: {rm} | Safety: {sm} | Remote: {rc}",
                f"Program: {prog_str}{warn}",
                f"Bridge: 50002={'SENT' if ext_sent else 'waiting'} 50003={'CONNECTED' if mot_conn else 'waiting'}",
                f"Preset: {name} | {mode_str} | Frame: {frame_str} | Keys: {held}",
                f"TCP: X={tcp[0]:+.4f} Y={tcp[1]:+.4f} Z={tcp[2]:+.4f} Rx={tcp[3]:+.3f} Ry={tcp[4]:+.3f} Rz={tcp[5]:+.3f}",
                "Joints (deg): " + " ".join(f"J{idx+1}={math.degrees(v):+.1f}" for idx, v in enumerate(q)),
                f"Cmd: {last_cmd}",
                f"Err: {err}" if err else "",
            ]
            for row, text in enumerate(lines):
                try:
                    stdscr.addstr(row, 0, text[: curses.COLS - 1])
                except curses.error:
                    pass
            stdscr.refresh()

    curses.wrapper(_curses_main)


def main() -> int:
    parser = argparse.ArgumentParser(description="UR5e WASD keyboard controller")
    parser.add_argument("--ip", default=DEFAULT_IP, help=f"UR5e IPv4 address (default: {DEFAULT_IP})")
    parser.add_argument(
        "--mode",
        choices=["extctrl", "rtde", "direct"],
        default="extctrl",
        help="Control backend: extctrl (External Control URCap, default), rtde, or direct",
    )
    parser.add_argument("--cli", action="store_true", help="Force terminal curses mode instead of Tkinter GUI")
    parser.add_argument("--dry-run", action="store_true", help="Run without connecting to a real robot")
    args = parser.parse_args()

    client = UR5eClient(args.ip, mode=args.mode, dry_run=args.dry_run)
    client.start()
    try:
        use_cli = args.cli
        if not use_cli:
            try:
                import tkinter  # noqa: F401
            except ImportError:
                print("Tkinter not available in this Python; falling back to --cli mode.")
                use_cli = True

        if use_cli:
            run_cli(client)
        else:
            run_gui(client)
    finally:
        client.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())

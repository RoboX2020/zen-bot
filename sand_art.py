#!/usr/bin/env python3
"""
UR5e Japanese Sand Art (Karesansui) Terminal CLI.

Features:
  - Interactive terminal CLI to calibrate sand board corners & Z height
  - Built-in terminal WASD/QE jogger (or use ur5e_wasd.py / Freedrive)
  - Unicode Braille ASCII preview before drawing
  - Smooth blended movel() streaming via External Control (50002) + Motion Socket (50003)
  - Works in Manual + Local mode without needing the Remote Control password
"""

import argparse
import curses
import json
import math
import os
import shlex
import socket
import struct
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import cursive_font as cf
import sand_patterns as sp

DEFAULT_IP = "192.168.1.103"
DASHBOARD_PORT = 29999
REALTIME_PORT = 30003
EXTCTRL_PORT = 50002
MOTION_PORT = 50003

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(BASE_DIR, "board_config.json")
ROUTINES_DIR = os.path.join(BASE_DIR, "routines")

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

JOG_KEYS = {
    "w": (1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "a": (0.0, 1.0, 0.0, 0.0, 0.0, 0.0),
    "d": (0.0, -1.0, 0.0, 0.0, 0.0, 0.0),
    "q": (0.0, 0.0, 1.0, 0.0, 0.0, 0.0),
    "e": (0.0, 0.0, -1.0, 0.0, 0.0, 0.0),
}
JOG_STEPS = [0.0005, 0.001, 0.002, 0.005, 0.015]  # 0.5, 1, 2 (default), 5, 15 mm
JOG_SPEEDS = [0.006, 0.015, 0.035, 0.080]        # 6, 15 (default), 35, 80 mm/s


def detect_local_ip(robot_ip: str) -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((robot_ip, DASHBOARD_PORT))
            return s.getsockname()[0]
    except Exception:
        return "192.168.1.100"


def dashboard_cmd(host: str, cmd: str, timeout: float = 1.5) -> str:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(timeout)
        s.connect((host, DASHBOARD_PORT))
        s.recv(1024)
        s.sendall((cmd.strip() + "\n").encode("utf-8"))
        return s.recv(4096).decode("utf-8", errors="replace").strip()


class SandRobot:
    def __init__(self, ip: str, dry_run: bool = False) -> None:
        self.ip = ip
        self.dry_run = dry_run
        self.host_ip = detect_local_ip(ip)
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()

        self.rt_connected = False
        self.q_actual: Tuple[float, ...] = (0.0,) * 6
        self.tcp_actual: Tuple[float, ...] = (0.5, -0.2, 0.25, 0.0, math.pi, 0.0)
        self.tcp_speed: Tuple[float, ...] = (0.0,) * 6
        self.robot_mode = 7 if dry_run else -1
        self.safety_mode = 1 if dry_run else 0
        self.program_state = "PLAYING (DRY RUN)" if dry_run else "UNKNOWN"
        self.di_bits = 0
        self.do_bits = 0

        self.bridge_listening = False
        self.bridge_error = ""
        self.extctrl_sent = False
        self.motion_connected = dry_run
        self.remaining_wps = 0
        self.queue_done_ev = threading.Event()
        self._proc: Optional[subprocess.Popen] = None

    def start(self) -> None:
        if self.dry_run:
            self.rt_connected = True
            return
        self.stop_ev.clear()
        threading.Thread(target=self._rt_loop, daemon=True).start()
        threading.Thread(target=self._dash_loop, daemon=True).start()
        self.start_bridge()

    def stop(self) -> None:
        self.send_stop()
        self.stop_ev.set()
        self._stop_bridge()

    def _stop_bridge(self) -> None:
        proc = self._proc
        self._proc = None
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

    def start_bridge(self) -> bool:
        if self.dry_run:
            self.bridge_listening = True
            self.motion_connected = True
            return True
        if self._proc is not None and self._proc.poll() is None and self.bridge_listening:
            return True
        self._stop_bridge()
        with self.lock:
            self.bridge_listening = False
            self.bridge_error = ""
            self.extctrl_sent = False
            self.motion_connected = False

        bridge_path = os.path.join(BASE_DIR, "sand_bridge.py")
        py_bin = "/usr/bin/python3" if os.path.exists("/usr/bin/python3") else sys.executable
        proc = subprocess.Popen(
            [py_bin, bridge_path, self.host_ip, str(EXTCTRL_PORT), str(MOTION_PORT)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        self._proc = proc
        threading.Thread(target=self._bridge_reader, args=(proc,), daemon=True).start()
        deadline = time.time() + 1.0
        while time.time() < deadline:
            with self.lock:
                if self.bridge_listening or self.bridge_error:
                    break
            time.sleep(0.05)
        with self.lock:
            return self.bridge_listening

    def _bridge_reader(self, proc: subprocess.Popen) -> None:
        assert proc.stdout is not None
        for line in proc.stdout:
            if self.stop_ev.is_set():
                break
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except Exception:
                continue
            ev = msg.get("event")
            with self.lock:
                if ev == "listening":
                    self.bridge_listening = True
                    self.bridge_error = ""
                elif ev == "bind_failed":
                    self.bridge_listening = False
                    self.bridge_error = f"Port {msg.get('port')} busy ({msg.get('message')})"
                elif ev == "extctrl_sent":
                    self.extctrl_sent = True
                elif ev == "motion_connected":
                    self.motion_connected = True
                    self.bridge_error = ""
                elif ev == "motion_disconnected":
                    self.motion_connected = False
                elif ev == "wp_progress":
                    self.remaining_wps = int(msg.get("remaining", 0))
                elif ev == "queue_empty":
                    self.remaining_wps = 0
                    self.queue_done_ev.set()
                elif ev == "error":
                    self.bridge_error = str(msg.get("message", ""))

    def _bridge_send(self, obj: dict) -> None:
        proc = self._proc
        if proc is None or proc.stdin is None or proc.poll() is not None:
            return
        try:
            proc.stdin.write(json.dumps(obj) + "\n")
            proc.stdin.flush()
        except Exception:
            pass

    def send_speedl(self, vel: Tuple[float, float, float, float, float, float]) -> None:
        if self.dry_run:
            return
        self._bridge_send({"cmd": "speedl", "vel": list(vel)})

    def send_idle(self) -> None:
        if self.dry_run:
            return
        self._bridge_send({"cmd": "idle"})

    def send_stop(self) -> None:
        if self.dry_run:
            self.queue_done_ev.set()
            return
        self._bridge_send({"cmd": "stop"})

    def start_freedrive(self) -> None:
        if self.dry_run:
            return
        self._bridge_send({"cmd": "freedrive"})

    def end_freedrive(self) -> None:
        if self.dry_run:
            return
        self._bridge_send({"cmd": "end_freedrive"})

    def set_digital_out(self, pin_code: int, state: bool) -> None:
        if self.dry_run:
            bit = pin_code if pin_code < 10 else (pin_code - 2 if pin_code < 20 else pin_code - 4)
            with self.lock:
                if state:
                    self.do_bits |= (1 << bit)
                else:
                    self.do_bits &= ~(1 << bit)
            return
        self._bridge_send({"cmd": "set_do", "pin": pin_code, "state": bool(state)})

    def get_digital_in(self, bit_idx: int) -> bool:
        with self.lock:
            return bool((self.di_bits >> bit_idx) & 1)

    def get_digital_out(self, bit_idx: int) -> bool:
        with self.lock:
            return bool((self.do_bits >> bit_idx) & 1)

    def enqueue_waypoints(self, wps: List[List[float]]) -> None:
        self.queue_done_ev.clear()
        with self.lock:
            self.remaining_wps = len(wps)
        if self.dry_run:
            return
        # Send in batches of 100 to avoid oversized stdin lines
        for i in range(0, len(wps), 100):
            self._bridge_send({"cmd": "enqueue", "waypoints": wps[i : i + 100]})

    def _recv_exact(self, sock: socket.socket, n: int) -> Optional[bytes]:
        chunks = []
        rem = n
        while rem > 0 and not self.stop_ev.is_set():
            chunk = sock.recv(rem)
            if not chunk:
                return None
            chunks.append(chunk)
            rem -= len(chunk)
        return b"".join(chunks) if rem == 0 else None

    def _rt_loop(self) -> None:
        while not self.stop_ev.is_set():
            sock = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(2.0)
                sock.connect((self.ip, REALTIME_PORT))
                with self.lock:
                    self.rt_connected = True
                while not self.stop_ev.is_set():
                    hdr = self._recv_exact(sock, 4)
                    if not hdr:
                        break
                    (plen,) = struct.unpack("!i", hdr)
                    if plen < 4 or plen > 16384:
                        break
                    body = self._recv_exact(sock, plen - 4)
                    if not body:
                        break
                    pkt = hdr + body
                    if len(pkt) >= 820:
                        q = struct.unpack_from("!6d", pkt, 252)
                        tcp = struct.unpack_from("!6d", pkt, 444)
                        spd = struct.unpack_from("!6d", pkt, 492)
                        di = int(round(struct.unpack_from("!d", pkt, 684)[0]))
                        rm = int(round(struct.unpack_from("!d", pkt, 756)[0]))
                        sm = int(round(struct.unpack_from("!d", pkt, 812)[0]))
                        do = int(round(struct.unpack_from("!d", pkt, 1044)[0])) if len(pkt) >= 1052 else 0
                        with self.lock:
                            self.q_actual = q
                            self.tcp_actual = tcp
                            self.tcp_speed = spd
                            self.di_bits = di
                            self.do_bits = do
                            self.robot_mode = rm
                            self.safety_mode = sm
            except Exception:
                with self.lock:
                    self.rt_connected = False
                time.sleep(1.0)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except Exception:
                        pass

    def _dash_loop(self) -> None:
        while not self.stop_ev.is_set():
            try:
                ps = dashboard_cmd(self.ip, "programState", timeout=1.0)
                with self.lock:
                    self.program_state = ps
            except Exception:
                pass
            for _ in range(10):
                if self.stop_ev.is_set():
                    return
                time.sleep(0.1)


# ---------------------------------------------------------------------------
# Board Config Persistence
# ---------------------------------------------------------------------------

def default_config() -> dict:
    return {
        "corners": {
            "bl": [0.35, -0.25, 0.15, 0.0, math.pi, 0.0],
            "tr": [0.65, 0.05, 0.15, 0.0, math.pi, 0.0],
        },
        "calibrated": False,
        "z_fixed": None,         # float meters if fixed Z set, else None (uses corner Z plane)
        "z_offset_m": 0.0,       # fine offset relative to surface / z_fixed
        "z_lift_m": 0.025,       # 25mm travel lift above sand
        "margin_m": 0.015,       # 15mm inside tray walls
        "draw_speed_mps": sp.GOOD_DRAW_SPEED_MPS,
        "travel_speed_mps": sp.GOOD_TRAVEL_SPEED_MPS,
        "accel_mps2": sp.GOOD_ACCEL_MPS2,
        "blend_m": sp.GOOD_BLEND_M,
        "curve_step_m": sp.GOOD_CURVE_STEP_M,
        "orientation": None,     # [rx, ry, rz] captured from corners
        "rotate_deg": 0,         # 0, 90, 180, 270 rotation on the board
        "mirror": False,         # True to flip horizontally if needed
        "home_pose": None,       # optional [x, y, z, rx, ry, rz] home position
        "auto_home": True,       # return to home_pose after drawing completes
        "positions": {},         # named waypoints: name -> [x, y, z, rx, ry, rz]
    }


def load_config() -> dict:
    cfg = default_config()
    if os.path.exists(CONFIG_PATH):
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            loaded = json.load(f)
        cfg.update(loaded)
    # Hardcode the tuned smooth motion profile so every startup glides smoothly without tuning
    cfg["draw_speed_mps"] = sp.GOOD_DRAW_SPEED_MPS
    cfg["travel_speed_mps"] = sp.GOOD_TRAVEL_SPEED_MPS
    cfg["accel_mps2"] = sp.GOOD_ACCEL_MPS2
    cfg["blend_m"] = sp.GOOD_BLEND_M
    cfg["curve_step_m"] = sp.GOOD_CURVE_STEP_M
    # Keep strictly 2 opposite corners (bl, tr)
    raw_c = cfg.get("corners", {})
    cfg["corners"] = {
        "bl": list(raw_c.get("bl", cfg["corners"]["bl"])),
        "tr": list(raw_c.get("tr", cfg["corners"]["tr"])),
    }
    return cfg


def save_config(cfg: dict) -> None:
    with open(CONFIG_PATH, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)


# ---------------------------------------------------------------------------
# Built-in Terminal Curses Jogger
# ---------------------------------------------------------------------------

def run_terminal_jog(robot: SandRobot, prompt_label: str = "Jog to position") -> Optional[Tuple[float, ...]]:
    if not robot.bridge_listening:
        if not robot.start_bridge():
            print("Cannot jog here: port 50002/50003 is held by another process (e.g. ur5e_wasd.py).")
            print("Either jog using ur5e_wasd.py, or press ESC in ur5e_wasd.py and run 'reconnect'.")
            return None

    captured: Optional[Tuple[float, ...]] = None

    def _curses_jog(stdscr: "curses.window") -> None:
        nonlocal captured
        curses.curs_set(0)
        stdscr.nodelay(True)
        stdscr.timeout(30)
        step_mode = True
        step_idx = 2   # 2.0 mm per press default
        spd_idx = 1    # 15 mm/s default in Hold mode
        last_seen: Dict[str, float] = {}
        was_moving = False
        ttl = 0.14     # short hold TTL so taps don't overshoot in Hold mode
        last_step_time = 0.0
        with robot.lock:
            target_tcp = list(robot.tcp_actual)

        while True:
            now = time.time()
            ch = stdscr.getch()
            while ch != -1:
                if ch in (10, 13):  # Enter -> capture & return
                    robot.send_idle()
                    with robot.lock:
                        captured = robot.tcp_actual
                    return
                if ch == 27:  # ESC -> cancel
                    robot.send_idle()
                    return
                if ch == ord(" "):
                    last_seen.clear()
                    robot.send_stop()
                    was_moving = False
                    with robot.lock:
                        target_tcp = list(robot.tcp_actual)
                elif ch in (ord("m"), ord("M")):
                    last_seen.clear()
                    robot.send_stop()
                    was_moving = False
                    step_mode = not step_mode
                    with robot.lock:
                        target_tcp = list(robot.tcp_actual)
                elif ch in (ord("+"), ord("="), ord("]")):
                    if step_mode:
                        step_idx = min(len(JOG_STEPS) - 1, step_idx + 1)
                    else:
                        spd_idx = min(len(JOG_SPEEDS) - 1, spd_idx + 1)
                elif ch in (ord("-"), ord("_"), ord("[")):
                    if step_mode:
                        step_idx = max(0, step_idx - 1)
                    else:
                        spd_idx = max(0, spd_idx - 1)
                elif 0 <= ch < 256:
                    k = chr(ch).lower()
                    if k in JOG_KEYS:
                        if step_mode:
                            with robot.lock:
                                rem = robot.remaining_wps
                                cur_tcp = robot.tcp_actual
                                spd_now = math.sqrt(sum(v * v for v in robot.tcp_speed[:3]))
                            if rem == 0 and spd_now < 0.002 and (now - last_step_time) > 0.35:
                                target_tcp = list(cur_tcp)
                            if rem < 2:
                                step_m = JOG_STEPS[step_idx]
                                vec = JOG_KEYS[k]
                                target_tcp[0] += vec[0] * step_m
                                target_tcp[1] += vec[1] * step_m
                                target_tcp[2] += vec[2] * step_m
                                last_step_time = now
                                step_v = min(0.06, max(0.012, step_m * 4.5))
                                robot.enqueue_waypoints([[
                                    target_tcp[0], target_tcp[1], target_tcp[2],
                                    target_tcp[3], target_tcp[4], target_tcp[5],
                                    step_v, 0.35, 0.0,
                                ]])
                        else:
                            last_seen[k] = now
                ch = stdscr.getch()

            if not step_mode:
                active = {k for k, ts in last_seen.items() if now - ts <= ttl}
                last_seen = {k: last_seen[k] for k in active}
                spd = JOG_SPEEDS[spd_idx]

                if active:
                    vx = vy = vz = 0.0
                    for k in active:
                        vec = JOG_KEYS[k]
                        vx += vec[0]
                        vy += vec[1]
                        vz += vec[2]
                    norm = math.hypot(vx, math.hypot(vy, vz))
                    if norm > 1.0:
                        vx, vy, vz = vx / norm, vy / norm, vz / norm
                    robot.send_speedl((vx * spd, vy * spd, vz * spd, 0.0, 0.0, 0.0))
                    was_moving = True
                elif was_moving:
                    robot.send_idle()
                    was_moving = False
            else:
                active = set()

            with robot.lock:
                tcp = robot.tcp_actual
                mot = robot.motion_connected
                prog = robot.program_state

            stdscr.erase()
            held = ",".join(sorted(active)).upper() or "-"
            mode_line = (
                f"Mode: STEP ({JOG_STEPS[step_idx]*1000:.1f} mm/press)"
                if step_mode
                else f"Mode: HOLD ({JOG_SPEEDS[spd_idx]*1000:.0f} mm/s) | Keys: {held}"
            )
            lines = [
                f"JOG MODE: {prompt_label}",
                "------------------------------------------------------------",
                "Move: W(+X) S(-X)  A(+Y) D(-Y)  Q(+Z) E(-Z)",
                "[+/-] Step/Speed | [M] Toggle STEP/HOLD | [SPACE] Stop",
                "[ENTER] Capture Pose & Return | [ESC] Back",
                "------------------------------------------------------------",
                f"Motion 50003: {'CONNECTED' if mot else 'WAITING (press Play on pendant)'} | Prog: {prog}",
                mode_line,
                f"TCP: X={tcp[0]*1000:+.1f}mm  Y={tcp[1]*1000:+.1f}mm  Z={tcp[2]*1000:+.1f}mm",
                f"Ori: Rx={tcp[3]:+.3f}  Ry={tcp[4]:+.3f}  Rz={tcp[5]:+.3f}",
            ]
            for r, t in enumerate(lines):
                try:
                    stdscr.addstr(r, 0, t[: curses.COLS - 1])
                except curses.error:
                    pass
            stdscr.refresh()

    curses.wrapper(_curses_jog)
    return captured


# ---------------------------------------------------------------------------
# CLI Helpers & Commands
# ---------------------------------------------------------------------------

def ensure_bridge_ready(robot: SandRobot) -> bool:
    if robot.dry_run:
        return True
    if not robot.bridge_listening:
        if not robot.start_bridge():
            with robot.lock:
                err = robot.bridge_error
            print(f"[!] Bridge not listening: {err}")
            print("    Close ur5e_wasd.py (press ESC in its window) and try again.")
            return False
    with robot.lock:
        mot = robot.motion_connected
        prog = robot.program_state
    if not mot:
        print(f"[!] Waiting for UR5e External Control on port 50002/50003 (Program: {prog})...")
        print("    On Teach Pendant: press Stop (if paused) then Play (▶) on External Control.")
        deadline = time.time() + 20.0
        while time.time() < deadline:
            with robot.lock:
                if robot.motion_connected:
                    print("[OK] UR5e motion socket connected!")
                    return True
            time.sleep(0.25)
        print("[!] Timed out waiting for UR5e to press Play / connect on 50003.")
        return False
    return True


def print_status(robot: SandRobot, cfg: dict) -> None:
    with robot.lock:
        rt = robot.rt_connected
        tcp = robot.tcp_actual
        q = robot.q_actual
        rm = ROBOT_MODES.get(robot.robot_mode, str(robot.robot_mode))
        sm = SAFETY_MODES.get(robot.safety_mode, str(robot.safety_mode))
        ps = robot.program_state
        bl = robot.bridge_listening
        be = robot.bridge_error
        es = robot.extctrl_sent
        mc = robot.motion_connected

    print(f"Robot IP: {robot.ip} | RT(30003): {'OK' if rt else 'DOWN'} | Mode: {rm} | Safety: {sm}")
    print(f"Program : {ps}")
    print(f"Bridge  : listen={'YES' if bl else 'NO'} | 50002={'SENT' if es else 'waiting'} | 50003={'CONNECTED' if mc else 'waiting'}")
    if be:
        print(f"Bridge err: {be}")
    print(f"TCP (mm): X={tcp[0]*1000:+.2f}  Y={tcp[1]*1000:+.2f}  Z={tcp[2]*1000:+.2f} | Ori=({tcp[3]:+.3f}, {tcp[4]:+.3f}, {tcp[5]:+.3f})")
    print("Joints  : " + "  ".join(f"J{i+1}={math.degrees(v):+.1f}°" for i, v in enumerate(q)))
    hp = cfg.get("home_pose")
    h_str = f"({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm) auto={'ON' if cfg.get('auto_home', True) else 'OFF'}" if hp else "Not set"
    print(f"Board   : calibrated={cfg.get('calibrated', False)} | Home: {h_str}")


def check_board_geometry(cfg: dict) -> Optional[str]:
    c = sp.expand_corners(
        cfg["corners"],
        rotate_deg=int(cfg.get("rotate_deg", 0)),
        mirror=bool(cfg.get("mirror", False)),
    )
    edges = [
        ("W(BL-BR)", sp.dist3d(c["bl"], c["br"])),
        ("H(BL-TL)", sp.dist3d(c["bl"], c["tl"])),
    ]
    bad = [f"{name}={d*1000:.1f}mm" for name, d in edges if d < 0.020]
    if bad:
        return "Board width/height < 20mm: " + ", ".join(bad)
    return None


def print_board(cfg: dict) -> None:
    corners = cfg["corners"]
    rot_deg = int(cfg.get("rotate_deg", 0))
    mirror = bool(cfg.get("mirror", False))
    w_m, h_m = sp.board_dimensions(corners, rotate_deg=rot_deg, mirror=mirror)
    z_vals = [corners[k][2] for k in ("bl", "tr")]
    print(f"Board calibrated : {cfg.get('calibrated', False)} ({CONFIG_PATH})")
    warn = check_board_geometry(cfg)
    if warn:
        print(f"[!] WARNING      : {warn}")
    print(f"Dimensions       : {w_m*1000:.1f} mm (W) x {h_m*1000:.1f} mm (H)")
    print(f"Margin           : {cfg['margin_m']*1000:.1f} mm (usable: {max(0, w_m-2*cfg['margin_m'])*1000:.1f} x {max(0, h_m-2*cfg['margin_m'])*1000:.1f} mm)")
    if cfg.get("z_fixed") is not None:
        print(f"Draw Z           : FIXED {cfg['z_fixed']*1000:.2f} mm + offset {cfg['z_offset_m']*1000:+.2f} mm")
    else:
        print(f"Draw Z           : CORNER PLANE ({min(z_vals)*1000:.2f}..{max(z_vals)*1000:.2f} mm) + offset {cfg['z_offset_m']*1000:+.2f} mm")
    print(f"Lift clearance   : +{cfg['z_lift_m']*1000:.1f} mm above draw Z")
    print(f"Speed / Accel    : draw={cfg['draw_speed_mps']*1000:.0f} mm/s, travel={cfg['travel_speed_mps']*1000:.0f} mm/s, acc={cfg['accel_mps2']*1000:.0f} mm/s²")
    print(f"Smoothness       : blend={cfg.get('blend_m', 0.005)*1000:.1f} mm, curve_step={cfg.get('curve_step_m', 0.008)*1000:.1f} mm")
    print(f"Orientation      : rotate={rot_deg}°, mirror={'ON' if mirror else 'OFF'}")
    for idx, (k, tag) in enumerate([("bl", "Corner 1 (BL)"), ("tr", "Corner 2 (TR)")], 1):
        c = corners[k]
        print(f"  {tag}: X={c[0]*1000:+.2f}  Y={c[1]*1000:+.2f}  Z={c[2]*1000:+.2f} mm")
    hp = cfg.get("home_pose")
    if hp:
        print(f"  Home         : X={hp[0]*1000:+.2f}  Y={hp[1]*1000:+.2f}  Z={hp[2]*1000:+.2f} mm (auto-return={'ON' if cfg.get('auto_home', True) else 'OFF'})")
    else:
        print("  Home         : Not set (run 'set-home')")
    pos_map = cfg.get("positions") or {}
    if pos_map:
        print(f"  Waypoints    : {len(pos_map)} saved ({', '.join(sorted(pos_map))})")


def run_freedrive_capture(robot: SandRobot, prompt_label: str = "Move robot by hand") -> Optional[Tuple[float, ...]]:
    """Enable UR5e Freedrive so user can position the arm by hand, then capture on Enter."""
    bridge_ok = robot.dry_run or (robot.bridge_listening and robot.motion_connected)
    if not bridge_ok and not robot.dry_run:
        # Try starting/waiting briefly; if unavailable, still allow pendant Freedrive capture
        if robot.bridge_listening or robot.start_bridge():
            with robot.lock:
                bridge_ok = robot.motion_connected

    if bridge_ok:
        robot.start_freedrive()
        print(f"\n[FREEDRIVE ON] {prompt_label}")
        print("  Move the robot arm freely with your hand!")
    else:
        print(f"\n[FREEDRIVE] {prompt_label}")
        print("  (External Control not playing — hold the Freedrive button on Teach Pendant to move by hand.)")

    stop_disp = threading.Event()

    def _show_live() -> None:
        while not stop_disp.is_set():
            with robot.lock:
                t = robot.tcp_actual
            sys.stdout.write(
                f"\r  Live TCP: X={t[0]*1000:+.1f}  Y={t[1]*1000:+.1f}  Z={t[2]*1000:+.1f} mm  "
                f"Ori=({t[3]:+.2f},{t[4]:+.2f},{t[5]:+.2f})  [Enter=SAVE, c=Cancel] "
            )
            sys.stdout.flush()
            time.sleep(0.1)

    t_disp = threading.Thread(target=_show_live, daemon=True)
    t_disp.start()
    captured: Optional[Tuple[float, ...]] = None
    try:
        ans = input().strip().lower()
        if ans not in ("c", "cancel", "q"):
            with robot.lock:
                captured = robot.tcp_actual
    except (EOFError, KeyboardInterrupt):
        captured = None
    finally:
        stop_disp.set()
        t_disp.join(timeout=0.3)
        print()
        if bridge_ok:
            robot.end_freedrive()
    return captured


def normalize_corner_key(raw: str) -> Optional[str]:
    k = raw.strip().lower()
    if k in ("1", "c1", "bl"):
        return "bl"
    if k in ("2", "c2", "tr"):
        return "tr"
    return None


def capture_pose_prompt(robot: SandRobot, label: str, existing: Optional[List[float]] = None) -> Optional[List[float]]:
    while True:
        with robot.lock:
            tcp = robot.tcp_actual
        ans = input(
            f"  [{label}] Live TCP=({tcp[0]*1000:+.1f}, {tcp[1]*1000:+.1f}, {tcp[2]*1000:+.1f} mm).\n"
            f"    Enter=capture live, 'j'=jog, 'f'=freedrive (hand), 'x y z'=manual mm, 'c'=cancel: "
        ).strip()
        low = ans.lower()
        if low == "":
            return [float(x) for x in tcp]
        if low == "j":
            res = run_terminal_jog(robot, f"Move to {label}")
            if res is not None:
                return [float(x) for x in res]
        elif low in ("f", "free", "freedrive"):
            res = run_freedrive_capture(robot, f"Move to {label}")
            if res is not None:
                return [float(x) for x in res]
        elif low == "c":
            return None
        else:
            parts = ans.replace(",", " ").split()
            if len(parts) == 3:
                try:
                    x, y, z = (float(p) / 1000.0 for p in parts)
                    ori = existing[3:6] if existing and len(existing) >= 6 else list(tcp[3:6])
                    return [x, y, z, float(ori[0]), float(ori[1]), float(ori[2])]
                except ValueError:
                    pass
            print("    Invalid input. Press Enter, 'j', 'f', 'c', or enter 'X Y Z' in mm.")


def _reference_draw_z(cfg: dict) -> float:
    if cfg.get("z_fixed") is not None:
        return float(cfg["z_fixed"])
    c = cfg["corners"]
    return 0.5 * (float(c["bl"][2]) + float(c["tr"][2]))


def _edit_z_settings(robot: SandRobot, cfg: dict) -> None:
    while True:
        with robot.lock:
            cur_z_mm = robot.tcp_actual[2] * 1000.0
        cur_cfg = f"FIXED {cfg['z_fixed']*1000:.2f} mm" if cfg.get("z_fixed") is not None else "CORNER PLANE"
        z_mode = input(
            f"\nDraw Z ({cur_cfg}, live Z={cur_z_mm:+.1f} mm):\n"
            f"  [Enter]=keep, 'j'=jog, 'f'=freedrive, 'here'=use live Z, 'auto'=corner plane, or Z in mm: "
        ).strip().lower()
        if z_mode == "":
            break
        if z_mode == "j":
            res = run_terminal_jog(robot, "Jog Z to sand surface (Q/E up/down, Enter=set draw Z)")
            if res is not None:
                cfg["z_fixed"] = float(res[2])
                print(f"  -> Draw Z set to {cfg['z_fixed']*1000:.2f} mm")
                break
        elif z_mode in ("f", "free", "freedrive"):
            res = run_freedrive_capture(robot, "Move stylus to sand surface")
            if res is not None:
                cfg["z_fixed"] = float(res[2])
                print(f"  -> Draw Z set to {cfg['z_fixed']*1000:.2f} mm")
                break
        elif z_mode == "here":
            with robot.lock:
                cfg["z_fixed"] = float(robot.tcp_actual[2])
            print(f"  -> Draw Z set to {cfg['z_fixed']*1000:.2f} mm")
            break
        elif z_mode == "auto":
            cfg["z_fixed"] = None
            print("  -> Draw Z set to corner plane.")
            break
        else:
            try:
                cfg["z_fixed"] = float(z_mode) / 1000.0
                print(f"  -> Draw Z set to {cfg['z_fixed']*1000:.2f} mm")
                break
            except ValueError:
                print("  Invalid input.")

    ref_z = _reference_draw_z(cfg)
    lift_in = input(
        f"Travel lift clearance above draw Z in mm [{cfg['z_lift_m']*1000:.0f}] ('j'=jog, 'f'=freedrive): "
    ).strip().lower()
    if lift_in == "j":
        res = run_terminal_jog(robot, f"Jog Z above draw height ({ref_z*1000:.1f} mm), Enter=set lift")
        if res is not None:
            lift_m = float(res[2]) - ref_z
            if lift_m < 0.002:
                print(f"  [!] Jogged Z ({res[2]*1000:.1f} mm) is not above draw Z ({ref_z*1000:.1f} mm); keeping {cfg['z_lift_m']*1000:.1f} mm.")
            else:
                cfg["z_lift_m"] = lift_m
                print(f"  -> Lift clearance set to +{cfg['z_lift_m']*1000:.1f} mm")
    elif lift_in in ("f", "free", "freedrive"):
        res = run_freedrive_capture(robot, f"Move arm above draw height ({ref_z*1000:.1f} mm)")
        if res is not None:
            lift_m = float(res[2]) - ref_z
            if lift_m < 0.002:
                print(f"  [!] Pose Z ({res[2]*1000:.1f} mm) is not above draw Z ({ref_z*1000:.1f} mm); keeping {cfg['z_lift_m']*1000:.1f} mm.")
            else:
                cfg["z_lift_m"] = lift_m
                print(f"  -> Lift clearance set to +{cfg['z_lift_m']*1000:.1f} mm")
    elif lift_in:
        try:
            cfg["z_lift_m"] = max(0.003, float(lift_in) / 1000.0)
        except ValueError:
            print("  Invalid lift value, keeping previous.")

    marg_in = input(f"Safety margin from tray edges in mm [{cfg['margin_m']*1000:.0f}]: ").strip()
    if marg_in:
        try:
            cfg["margin_m"] = max(0.0, float(marg_in) / 1000.0)
        except ValueError:
            print("  Invalid margin value, keeping previous.")


def cmd_calibrate(robot: SandRobot, cfg: dict) -> None:
    while True:
        print("\n=== 2-Corner Rectangle Sand Tray Calibration ===")
        print_board(cfg)
        choice = input(
            "\nEdit: [1] Corner 1 (BL)  [2] Corner 2 (TR)  [a] Both corners  [z] Z/Lift/Margin  [Enter] Save & Done  [c] Cancel: "
        ).strip().lower()
        if choice == "":
            cfg["calibrated"] = True
            if cfg.get("orientation") is None:
                cfg["orientation"] = cfg["corners"]["bl"][3:6]
            save_config(cfg)
            print("Calibration saved!")
            return
        if choice == "c":
            print("Exited calibration without saving.")
            return
        if choice == "1":
            pose = capture_pose_prompt(robot, "Corner 1 (BL)", cfg["corners"]["bl"])
            if pose is not None:
                cfg["corners"]["bl"] = pose
                cfg["orientation"] = pose[3:6]
                cfg["calibrated"] = True
                save_config(cfg)
        elif choice == "2":
            pose = capture_pose_prompt(robot, "Corner 2 (TR)", cfg["corners"]["tr"])
            if pose is not None:
                cfg["corners"]["tr"] = pose
                cfg["calibrated"] = True
                save_config(cfg)
        elif choice == "a":
            p1 = capture_pose_prompt(robot, "Corner 1 (BL)", cfg["corners"]["bl"])
            if p1 is None:
                continue
            p2 = capture_pose_prompt(robot, "Corner 2 (TR)", cfg["corners"]["tr"])
            if p2 is None:
                continue
            cfg["corners"]["bl"] = p1
            cfg["corners"]["tr"] = p2
            cfg["orientation"] = p1[3:6]
            cfg["calibrated"] = True
            _edit_z_settings(robot, cfg)
            save_config(cfg)
            print("\nCalibration saved!")
            print_board(cfg)
            return
        elif choice == "z":
            _edit_z_settings(robot, cfg)
            save_config(cfg)
        else:
            print("Invalid choice.")


def resolve_pattern(arg: str, w_mm: float, h_mm: float) -> Tuple[str, List[sp.Stroke2D]]:
    if arg.startswith("file:"):
        path = arg[5:]
        return path, sp.load_json_strokes(path)
    if arg.startswith("text:"):
        txt = arg[5:].strip()
        if not txt:
            raise ValueError("Text cannot be empty.")
        return f"cursive ({txt})", cf.generate_cursive_strokes(txt, w_mm, h_mm)
    if arg in sp.PATTERNS:
        desc, fn = sp.PATTERNS[arg]
        return f"{arg} ({desc})", fn(w_mm, h_mm)
    raise KeyError(f"Unknown pattern '{arg}'. Run 'list' to see options.")


def cmd_write(
    robot: SandRobot,
    cfg: dict,
    text: str = "",
    preview_only: bool = False,
    auto_confirm: bool = False,
) -> bool:
    if not text.strip():
        text = input("Enter cursive text (use \\n for new line): ").strip()
    if not text:
        print("Cancelled (empty text).")
        return False
    text = text.replace("\\n", "\n")
    fl_ans = input("Add underline flourish? (y/N): ").strip().lower() if (not preview_only and not auto_confirm) else "n"
    flourish = fl_ans == "y"

    w_m, h_m = sp.board_dimensions(
        cfg["corners"],
        rotate_deg=int(cfg.get("rotate_deg", 0)),
        mirror=bool(cfg.get("mirror", False)),
    )
    w_eff_mm = max(10.0, (w_m - 2.0 * cfg["margin_m"]) * 1000.0)
    h_eff_mm = max(10.0, (h_m - 2.0 * cfg["margin_m"]) * 1000.0)
    strokes = cf.generate_cursive_strokes(text, w_eff_mm, h_eff_mm, flourish=flourish)
    if not strokes:
        print("No drawable strokes generated for that text.")
        return False

    with robot.lock:
        cur_tcp = robot.tcp_actual
    wps, stats = sp.build_ur_waypoints(strokes, cfg, current_tcp=None if preview_only else cur_tcp)
    print(f"\nCalligraphy: {text!r}")
    print(sp.render_ascii_preview(strokes, w_eff_mm, h_eff_mm))
    print(
        f"Strokes: {int(stats['strokes'])} | Waypoints: {int(stats['waypoints'])} | "
        f"Draw: {stats['draw_mm']:.0f} mm | Est time: {stats['est_sec']:.1f} s | "
        f"Lift: +{cfg['z_lift_m']*1000:.0f} mm"
    )
    if preview_only:
        return True
    if not auto_confirm:
        if not cfg.get("calibrated"):
            ans = input("[!] Board has NOT been calibrated yet! Continue anyway? (y/N): ").strip().lower()
            if ans != "y":
                return False
        geom_warn = check_board_geometry(cfg)
        if geom_warn:
            print(f"[!] {geom_warn}")
            ans = input("    Continue anyway? (y/N): ").strip().lower()
            if ans != "y":
                return False
        confirm = input("Type 'draw' or press Enter to WRITE (anything else cancels): ").strip().lower()
        if confirm not in ("", "draw", "write", "y", "yes"):
            print("Cancelled.")
            return False
    ok = _execute_waypoints(robot, wps)
    if ok and cfg.get("home_pose") and cfg.get("auto_home", True):
        if not cmd_home(robot, cfg):
            return False
    return ok


def cmd_preview(cfg: dict, pat_arg: str) -> Optional[Tuple[str, List[sp.Stroke2D], List[List[float]], Dict[str, float]]]:
    w_m, h_m = sp.board_dimensions(
        cfg["corners"],
        rotate_deg=int(cfg.get("rotate_deg", 0)),
        mirror=bool(cfg.get("mirror", False)),
    )
    w_eff_mm = max(10.0, (w_m - 2.0 * cfg["margin_m"]) * 1000.0)
    h_eff_mm = max(10.0, (h_m - 2.0 * cfg["margin_m"]) * 1000.0)
    try:
        label, strokes = resolve_pattern(pat_arg, w_eff_mm, h_eff_mm)
    except Exception as exc:
        print(f"Error: {exc}")
        return None
    wps, stats = sp.build_ur_waypoints(strokes, cfg)
    print(f"\nPattern: {label}")
    print(sp.render_ascii_preview(strokes, w_eff_mm, h_eff_mm))
    print(
        f"Strokes: {int(stats['strokes'])} | Waypoints: {int(stats['waypoints'])} | "
        f"Draw: {stats['draw_mm']:.0f} mm | Travel: {stats['travel_mm']:.0f} mm | "
        f"Est time: {stats['est_sec']:.1f} s"
    )
    if not cfg.get("calibrated"):
        print("[!] WARNING: Board is NOT calibrated yet (using placeholder corners). Run 'calibrate' first!")
    return label, strokes, wps, stats


def cmd_draw(robot: SandRobot, cfg: dict, pat_arg: str, auto_confirm: bool = False) -> bool:
    if not auto_confirm:
        if not cfg.get("calibrated"):
            ans = input("[!] Board has NOT been calibrated yet! Continue anyway? (y/N): ").strip().lower()
            if ans != "y":
                return False
        geom_warn = check_board_geometry(cfg)
        if geom_warn:
            print(f"[!] {geom_warn}")
            ans = input("    Two corners look identical/too close. Continue anyway? (y/N): ").strip().lower()
            if ans != "y":
                return False

    w_m, h_m = sp.board_dimensions(
        cfg["corners"],
        rotate_deg=int(cfg.get("rotate_deg", 0)),
        mirror=bool(cfg.get("mirror", False)),
    )
    w_eff_mm = max(10.0, (w_m - 2.0 * cfg["margin_m"]) * 1000.0)
    h_eff_mm = max(10.0, (h_m - 2.0 * cfg["margin_m"]) * 1000.0)
    try:
        label, strokes = resolve_pattern(pat_arg, w_eff_mm, h_eff_mm)
    except Exception as exc:
        print(f"Error: {exc}")
        return False

    with robot.lock:
        cur_tcp = robot.tcp_actual
    wps, stats = sp.build_ur_waypoints(strokes, cfg, current_tcp=cur_tcp)
    print(f"\nPattern: {label}")
    print(sp.render_ascii_preview(strokes, w_eff_mm, h_eff_mm))
    print(
        f"Strokes: {int(stats['strokes'])} | Waypoints: {int(stats['waypoints'])} | "
        f"Draw: {stats['draw_mm']:.0f} mm | Est time: {stats['est_sec']:.1f} s | "
        f"Lift: +{cfg['z_lift_m']*1000:.0f} mm"
    )

    if not auto_confirm:
        confirm = input("Type 'draw' or press Enter to START (anything else cancels): ").strip().lower()
        if confirm not in ("", "draw", "y", "yes"):
            print("Cancelled.")
            return False

    if not ensure_bridge_ready(robot):
        return False
    ok = _execute_waypoints(robot, wps)
    if ok and cfg.get("home_pose") and cfg.get("auto_home", True):
        if not cmd_home(robot, cfg):
            return False
    return ok


def _execute_waypoints(robot: SandRobot, wps: List[List[float]]) -> bool:
    if not ensure_bridge_ready(robot):
        return False

    total = len(wps)
    robot.enqueue_waypoints(wps)
    print("Drawing... Press Ctrl+C at ANY time to STOP immediately.")
    try:
        if robot.dry_run:
            for step in range(0, total + 1, max(1, total // 10)):
                pct = min(100, int(100 * step / max(1, total)))
                sys.stdout.write(f"\r  [DRY RUN] {step}/{total} ({pct}%)   ")
                sys.stdout.flush()
                time.sleep(0.05)
            print("\nDone (dry run).")
            return True

        still_since: Optional[float] = None
        while True:
            with robot.lock:
                rem = robot.remaining_wps
                tcp = robot.tcp_actual
                spd = math.sqrt(sum(v * v for v in robot.tcp_speed[:3]))
                mot = robot.motion_connected
            done = total - rem
            pct = int(100 * done / max(1, total))
            bar_n = int(24 * done / max(1, total))
            bar = "#" * bar_n + "-" * (24 - bar_n)
            sys.stdout.write(
                f"\r  [{bar}] {done}/{total} ({pct}%) | TCP=({tcp[0]*1000:+.0f},{tcp[1]*1000:+.0f},{tcp[2]*1000:+.0f})mm "
            )
            sys.stdout.flush()
            if not mot:
                print("\n[!] UR5e motion socket disconnected.")
                return False
            if robot.queue_done_ev.is_set():
                if spd < 0.002:
                    if still_since is None:
                        still_since = time.time()
                    elif time.time() - still_since >= 0.60:
                        print("\n[OK] Drawing complete!")
                        return True
                else:
                    still_since = None
            time.sleep(0.08)
    except KeyboardInterrupt:
        robot.send_stop()
        print("\n[!] ABORTED by user — sent stopl(1.5) to UR5e!")
        return False


def cmd_home(robot: SandRobot, cfg: dict) -> bool:
    hp = cfg.get("home_pose")
    if not hp or len(hp) < 6:
        print("[!] Home position is not set. Run 'set-home' first.")
        return False
    if not ensure_bridge_ready(robot):
        return False
    with robot.lock:
        cur = robot.tcp_actual
    orient = cfg.get("orientation") or cfg["corners"]["bl"][3:6]
    crx, cry, crz = float(orient[0]), float(orient[1]), float(orient[2])
    hrx, hry, hrz = float(hp[3]), float(hp[4]), float(hp[5])
    tv = float(cfg["travel_speed_mps"])
    acc = max(0.15, float(cfg["accel_mps2"]))
    safe_z = max(float(cur[2]), _reference_draw_z(cfg) + float(cfg["z_lift_m"]), float(hp[2]))

    wps: List[List[float]] = []
    prev = (float(cur[0]), float(cur[1]), float(cur[2]))
    up_pt = (prev[0], prev[1], safe_z)
    above_home = (float(hp[0]), float(hp[1]), safe_z)
    home_xyz = (float(hp[0]), float(hp[1]), float(hp[2]))
    d_up = sp.dist3d(prev, up_pt)
    d_across = sp.dist3d(up_pt, above_home)
    d_down = sp.dist3d(above_home, home_xyz)
    if d_up > 0.001:
        r_up = min(0.008, 0.4 * min(d_up, d_across)) if d_across > 0.005 else 0.0
        wps.append([up_pt[0], up_pt[1], up_pt[2], crx, cry, crz, tv, acc, r_up])
        prev = up_pt
    if d_across > 0.001:
        r_across = min(0.008, 0.4 * min(d_across, d_down)) if d_down > 0.005 else 0.0
        wps.append([above_home[0], above_home[1], above_home[2], crx, cry, crz, tv, acc, r_across])
        prev = above_home
    if sp.dist3d(prev, home_xyz) > 0.0005 or not wps:
        wps.append([home_xyz[0], home_xyz[1], home_xyz[2], hrx, hry, hrz, tv, acc, 0.0])

    print(f"Returning to HOME ({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm)...")
    if robot.dry_run:
        print("[OK] Arrived at HOME (dry run).")
        return True
    try:
        robot.enqueue_waypoints(wps)
        robot.queue_done_ev.wait(timeout=30.0)
        still_since: Optional[float] = None
        deadline = time.time() + 10.0
        while time.time() < deadline:
            with robot.lock:
                spd = math.sqrt(sum(v * v for v in robot.tcp_speed[:3]))
            if spd < 0.002:
                if still_since is None:
                    still_since = time.time()
                elif time.time() - still_since >= 0.35:
                    break
            else:
                still_since = None
            time.sleep(0.05)
        print("[OK] Arrived at HOME!")
        return True
    except KeyboardInterrupt:
        robot.send_stop()
        print("\n[!] Home move aborted — sent stopl(1.5).")
        return False


def cmd_goto(robot: SandRobot, cfg: dict, target: str) -> None:
    if not cfg.get("calibrated"):
        print("[!] Board is not calibrated yet. Run 'calibrate' first.")
        return
    uv_map = {
        "bl": (0.0, 0.0),
        "br": (1.0, 0.0),
        "tr": (1.0, 1.0),
        "tl": (0.0, 1.0),
        "center": (0.5, 0.5),
    }
    if target not in uv_map:
        print("Usage: goto <bl|br|tr|tl|center>")
        return
    if not ensure_bridge_ready(robot):
        return
    u, v = uv_map[target]
    z_fixed = float(cfg["z_fixed"]) if cfg.get("z_fixed") is not None else None
    xyz = sp.map_uv_to_xyz(
        u, v, cfg["corners"], float(cfg["margin_m"]), z_fixed, float(cfg["z_offset_m"]),
        rotate_deg=int(cfg.get("rotate_deg", 0)),
        mirror=bool(cfg.get("mirror", False)),
    )
    lift = float(cfg["z_lift_m"])
    with robot.lock:
        cur = robot.tcp_actual
    orient = cfg.get("orientation") or cfg["corners"]["bl"][3:6]
    rx, ry, rz = float(orient[0]), float(orient[1]), float(orient[2])
    tv = float(cfg["travel_speed_mps"])
    acc = max(0.15, float(cfg["accel_mps2"]))

    safe_z = max(float(cur[2]), float(xyz[2]) + lift)
    wps: List[List[float]] = []
    lift_pt = (float(cur[0]), float(cur[1]), safe_z)
    goal_pt = (float(xyz[0]), float(xyz[1]), float(xyz[2]) + lift)
    d_lift = safe_z - float(cur[2])
    d_across = sp.dist3d(lift_pt, goal_pt)
    if d_lift > 0.001:
        r_lift = min(0.008, 0.4 * min(d_lift, d_across)) if d_across > 0.005 else 0.0
        wps.append([lift_pt[0], lift_pt[1], lift_pt[2], rx, ry, rz, tv, acc, r_lift])
    wps.append([goal_pt[0], goal_pt[1], goal_pt[2], rx, ry, rz, tv, acc, 0.0])
    print(f"Moving safely above {target.upper()} ({xyz[0]*1000:+.1f}, {xyz[1]*1000:+.1f}, {(xyz[2]+lift)*1000:+.1f} mm)...")
    robot.enqueue_waypoints(wps)
    if not robot.dry_run:
        robot.queue_done_ev.wait(timeout=15.0)
        time.sleep(0.3)
    print("Arrived above target.")


def _sanitize_pos_name(raw: str) -> str:
    return "".join(ch for ch in raw.strip().lower() if ch.isalnum() or ch in ("-", "_"))


def cmd_list_positions(cfg: dict) -> None:
    pos_map = cfg.get("positions") or {}
    if not pos_map:
        print("No saved waypoints yet. Run 'save-pos <name> [jog|free|here]' to save one.")
        return
    print("\nSaved waypoints (move with 'move <name>'):")
    for name in sorted(pos_map):
        p = pos_map[name]
        print(
            f"  {name:<16} X={p[0]*1000:+.1f}  Y={p[1]*1000:+.1f}  Z={p[2]*1000:+.1f} mm  "
            f"Ori=({p[3]:+.2f},{p[4]:+.2f},{p[5]:+.2f})"
        )


def cmd_save_position(robot: SandRobot, cfg: dict, parts: List[str]) -> None:
    if len(parts) < 2:
        print("Usage: save-pos <name> [jog|free|here]")
        return
    name = _sanitize_pos_name(parts[1])
    if not name:
        print("Invalid position name.")
        return
    mode = parts[2].lower() if len(parts) >= 3 else ""
    positions = cfg.setdefault("positions", {})
    existing = positions.get(name)

    pose: Optional[List[float]] = None
    if mode == "here":
        with robot.lock:
            pose = [float(x) for x in robot.tcp_actual]
    elif mode == "jog":
        res = run_terminal_jog(robot, f"Jog to waypoint '{name}' (Enter=save)")
        if res is not None:
            pose = [float(x) for x in res]
    elif mode in ("f", "free", "freedrive"):
        res = run_freedrive_capture(robot, f"Move arm by hand to waypoint '{name}'")
        if res is not None:
            pose = [float(x) for x in res]
    elif not mode:
        pose = capture_pose_prompt(robot, f"Waypoint '{name}'", existing)
    else:
        print("Usage: save-pos <name> [jog|free|here]")
        return

    if pose is None:
        print("Cancelled.")
        return
    positions[name] = pose
    save_config(cfg)
    print(f"Saved waypoint '{name}': ({pose[0]*1000:+.1f}, {pose[1]*1000:+.1f}, {pose[2]*1000:+.1f} mm). Move there with: move {name}")


def cmd_move_position(robot: SandRobot, cfg: dict, raw_name: str, speed_mm_s: Optional[float] = None) -> bool:
    name = _sanitize_pos_name(raw_name)
    if name == "home":
        return cmd_home(robot, cfg)
    positions = cfg.get("positions") or {}
    if name not in positions:
        print(f"[!] Waypoint '{raw_name}' not found. Run 'positions' to list saved waypoints.")
        return False
    if not ensure_bridge_ready(robot):
        return False

    p = positions[name]
    target_xyz = (float(p[0]), float(p[1]), float(p[2]))
    rx, ry, rz = float(p[3]), float(p[4]), float(p[5])
    tv = max(0.005, min(0.22, speed_mm_s / 1000.0)) if speed_mm_s is not None else float(cfg["travel_speed_mps"])
    acc = max(0.15, float(cfg["accel_mps2"]))

    wps = [[target_xyz[0], target_xyz[1], target_xyz[2], rx, ry, rz, tv, acc, 0.0]]

    print(f"Moving to '{name}' ({target_xyz[0]*1000:+.1f}, {target_xyz[1]*1000:+.1f}, {target_xyz[2]*1000:+.1f} mm)...")
    if robot.dry_run:
        print(f"[OK] Arrived at '{name}' (dry run).")
        return True
    try:
        robot.enqueue_waypoints(wps)
        robot.queue_done_ev.wait(timeout=30.0)
        still_since: Optional[float] = None
        deadline = time.time() + 10.0
        while time.time() < deadline:
            with robot.lock:
                spd = math.sqrt(sum(v * v for v in robot.tcp_speed[:3]))
            if spd < 0.002:
                if still_since is None:
                    still_since = time.time()
                elif time.time() - still_since >= 0.35:
                    break
            else:
                still_since = None
            time.sleep(0.05)
        print(f"[OK] Arrived at '{name}'!")
        return True
    except KeyboardInterrupt:
        robot.send_stop()
        print("\n[!] Move aborted — sent stopl(1.5).")
        return False


# ---------------------------------------------------------------------------
# Digital I/O (Standard DO/DI 0-7, Configurable CO/CI 0-7, Tool TO/TI 0-1)
# ---------------------------------------------------------------------------

def parse_out_pin(raw: str) -> Optional[Tuple[int, str]]:
    s = raw.strip().lower()
    if s.isdigit():
        n = int(s)
        if 0 <= n <= 7:
            return (n, f"DO{n}")
        return None
    if s.startswith("do") and s[2:].isdigit():
        n = int(s[2:])
        if 0 <= n <= 7:
            return (n, f"DO{n}")
    if s.startswith("co") and s[2:].isdigit():
        n = int(s[2:])
        if 0 <= n <= 7:
            return (10 + n, f"CO{n}")
    if s.startswith("to") and s[2:].isdigit():
        n = int(s[2:])
        if 0 <= n <= 1:
            return (20 + n, f"TO{n}")
    return None


def parse_in_pin(raw: str) -> Optional[Tuple[int, str]]:
    s = raw.strip().lower()
    if s.isdigit():
        n = int(s)
        if 0 <= n <= 7:
            return (n, f"DI{n}")
        return None
    if s.startswith("di") and s[2:].isdigit():
        n = int(s[2:])
        if 0 <= n <= 7:
            return (n, f"DI{n}")
    if s.startswith("ci") and s[2:].isdigit():
        n = int(s[2:])
        if 0 <= n <= 7:
            return (8 + n, f"CI{n}")
    if s.startswith("ti") and s[2:].isdigit():
        n = int(s[2:])
        if 0 <= n <= 1:
            return (16 + n, f"TI{n}")
    return None


def cmd_io(robot: SandRobot) -> None:
    di_s = " ".join(f"{i}:{int(robot.get_digital_in(i))}" for i in range(8))
    do_s = " ".join(f"{i}:{int(robot.get_digital_out(i))}" for i in range(8))
    ci_s = " ".join(f"{i}:{int(robot.get_digital_in(8+i))}" for i in range(8))
    co_s = " ".join(f"{i}:{int(robot.get_digital_out(8+i))}" for i in range(8))
    print(f"Standard DI : {di_s}")
    print(f"Standard DO : {do_s}")
    print(f"Config   CI : {ci_s}")
    print(f"Config   CO : {co_s}")


def cmd_send_signal(robot: SandRobot, parts: List[str]) -> bool:
    if len(parts) < 2:
        print("Usage: send-signal <pin 0-7|do0|co0|to0> [pulse|high|low] [ms]")
        return False
    parsed = parse_out_pin(parts[1])
    if parsed is None:
        print(f"Invalid output pin '{parts[1]}'. Use 0-7 (or do0-7, co0-7, to0-1).")
        return False
    pin_code, label = parsed
    mode = parts[2].lower() if len(parts) >= 3 else "pulse"
    pulse_ms = int(float(parts[3])) if len(parts) >= 4 else 500

    if not ensure_bridge_ready(robot):
        return False
    if mode in ("high", "1", "on", "true"):
        robot.set_digital_out(pin_code, True)
        print(f"[I/O] Sent HIGH -> {label}")
        if not robot.dry_run:
            time.sleep(0.08)
        return True
    if mode in ("low", "0", "off", "false"):
        robot.set_digital_out(pin_code, False)
        print(f"[I/O] Sent LOW  -> {label}")
        if not robot.dry_run:
            time.sleep(0.08)
        return True
    if mode == "pulse":
        print(f"[I/O] Pulsing {label} HIGH for {pulse_ms} ms...")
        robot.set_digital_out(pin_code, True)
        try:
            time.sleep(max(0.05, pulse_ms / 1000.0) if not robot.dry_run else min(0.2, pulse_ms / 1000.0))
        finally:
            robot.set_digital_out(pin_code, False)
        if not robot.dry_run:
            time.sleep(0.08)
        print(f"[I/O] Pulse {label} complete.")
        return True
    print(f"Unknown signal mode '{mode}'. Use pulse, high, or low.")
    return False


def cmd_wait_signal(robot: SandRobot, parts: List[str]) -> bool:
    if len(parts) < 2:
        print("Usage: wait-signal <pin 0-7|di0|ci0|ti0> [high|low|rising|falling] [timeout_s]")
        return False
    parsed = parse_in_pin(parts[1])
    if parsed is None:
        print(f"Invalid input pin '{parts[1]}'. Use 0-7 (or di0-7, ci0-7, ti0-1).")
        return False
    bit_idx, label = parsed
    mode = parts[2].lower() if len(parts) >= 3 else "high"
    if mode not in ("high", "low", "rising", "falling", "1", "0"):
        print(f"Unknown wait mode '{mode}'. Use high, low, rising, or falling.")
        return False
    timeout_s: Optional[float] = float(parts[3]) if len(parts) >= 4 else None

    if robot.dry_run:
        if sys.stdin.isatty():
            input(f"[DRY RUN] Waiting for {label} ({mode}). Press Enter to simulate signal received (Ctrl+C to abort): ")
        else:
            print(f"[DRY RUN] Simulated {label} ({mode}) received.")
        return True

    print(f"[I/O] Waiting for {label} = {mode.upper()}... (Ctrl+C to cancel)")
    t0 = time.time()
    prev = robot.get_digital_in(bit_idx)
    try:
        while True:
            cur = robot.get_digital_in(bit_idx)
            if mode in ("high", "1") and cur:
                print(f"[I/O] Received {label} = HIGH!")
                return True
            if mode in ("low", "0") and not cur:
                print(f"[I/O] Received {label} = LOW!")
                return True
            if mode == "rising" and (not prev) and cur:
                print(f"[I/O] Received {label} rising edge!")
                return True
            if mode == "falling" and prev and (not cur):
                print(f"[I/O] Received {label} falling edge!")
                return True
            prev = cur
            if timeout_s is not None and (time.time() - t0) >= timeout_s:
                print(f"[!] Timeout after {timeout_s:.1f}s waiting for {label}.")
                return False
            time.sleep(0.02)
    except KeyboardInterrupt:
        print(f"\n[!] Cancelled wait on {label}.")
        return False


# ---------------------------------------------------------------------------
# Saved Command Routines (draw multiple drawings + I/O handshakes)
# ---------------------------------------------------------------------------

def _sanitize_routine_name(raw: str) -> str:
    clean = "".join(ch for ch in raw.strip() if ch.isalnum() or ch in ("-", "_"))
    return clean


def routine_path(name: str) -> str:
    clean = _sanitize_routine_name(name)
    if not clean:
        raise ValueError("Routine name must contain letters, numbers, '-' or '_'.")
    os.makedirs(ROUTINES_DIR, exist_ok=True)
    return os.path.join(ROUTINES_DIR, f"{clean}.json")


def load_routine(name: str) -> List[str]:
    path = routine_path(name)
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    return [str(s) for s in data.get("steps", [])]


def save_routine(name: str, steps: List[str]) -> str:
    path = routine_path(name)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"name": _sanitize_routine_name(name), "steps": steps}, f, indent=2)
    return path


def list_routines() -> List[Tuple[str, int]]:
    if not os.path.isdir(ROUTINES_DIR):
        return []
    out: List[Tuple[str, int]] = []
    for fn in sorted(os.listdir(ROUTINES_DIR)):
        if fn.endswith(".json"):
            name = fn[:-5]
            try:
                out.append((name, len(load_routine(name))))
            except Exception:
                pass
    return out


def _parse_loop_header(raw: str) -> Optional[Tuple[str, Optional[int], Optional[str]]]:
    """
    Parse loop/repeat syntax:
      - 'loop' / 'while true' / 'repeat inf|forever|loop' -> ('block', None, None)
      - 'repeat 3' / 'repeat 3x' / 'for 3'              -> ('block', 3, None)
      - 'loop <cmd>'                                     -> ('inline', None, '<cmd>')
      - 'repeat 3 <cmd>'                                 -> ('inline', 3, '<cmd>')
      - 'end' / 'endloop' / 'endrepeat'                  -> ('end', None, None)
    Returns None for normal steps.
    """
    s = raw.strip()
    if not s or s.startswith("#"):
        return None
    parts = s.split()
    op = parts[0].lower().rstrip(":")

    if op in ("end", "endloop", "endrepeat"):
        return ("end", None, None)
    if op == "while" and len(parts) == 2 and parts[1].lower().rstrip(":") in ("true", "1"):
        return ("block", None, None)
    if op == "loop":
        if len(parts) == 1:
            return ("block", None, None)
        return ("inline", None, s.split(None, 1)[1])
    if op in ("repeat", "for"):
        if len(parts) < 2:
            raise ValueError(f"Missing count in '{s}' (e.g. 'repeat 3' or 'repeat inf')")
        tok = parts[1].lower().rstrip(":")
        if tok in ("inf", "forever", "loop", "infinite"):
            cnt: Optional[int] = None
        else:
            num_s = tok[:-1] if tok.endswith("x") else tok
            try:
                cnt = int(num_s)
            except ValueError as exc:
                raise ValueError(f"Invalid repeat count '{parts[1]}' in '{s}'") from exc
            if cnt < 1:
                raise ValueError(f"Repeat count must be >= 1 in '{s}'")
        if len(parts) == 2:
            return ("block", cnt, None)
        return ("inline", cnt, s.split(None, 2)[2])
    return None


def compile_routine_tree(steps: List[str]) -> List[tuple]:
    """Compile flat step strings (with nested loop/repeat..end) into an execution tree."""
    root: List[tuple] = []
    stack: List[Tuple[Optional[int], List[tuple], int]] = []  # (count, body, start_line)

    for idx, raw in enumerate(steps, 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parsed = _parse_loop_header(s)
        cur_list = stack[-1][1] if stack else root
        if parsed is None:
            cur_list.append(("step", s))
            continue
        kind, cnt, inline_cmd = parsed
        if kind == "block":
            stack.append((cnt, [], idx))
        elif kind == "inline":
            assert inline_cmd is not None
            cur_list.append(("loop", cnt, [("step", inline_cmd)]))
        elif kind == "end":
            if not stack:
                raise ValueError(f"Unexpected 'end' at step #{idx} with no open loop/repeat.")
            done_cnt, body, _start_ln = stack.pop()
            parent = stack[-1][1] if stack else root
            parent.append(("loop", done_cnt, body))

    if stack:
        cnt, _body, start_ln = stack[-1]
        lbl = "loop" if cnt is None else f"repeat {cnt}"
        raise ValueError(f"Unclosed '{lbl}' starting at step #{start_ln} — add 'end'.")
    return root


def print_routine_steps(name: str, steps: List[str]) -> None:
    print(f"\nRoutine '{name}' ({len(steps)} step(s)):")
    if not steps:
        print("  (empty)")
        return
    indent = 0
    for idx, st in enumerate(steps, 1):
        try:
            parsed = _parse_loop_header(st)
        except ValueError:
            parsed = None
        if parsed and parsed[0] == "end":
            indent = max(0, indent - 1)
        pad = "  " * indent
        print(f"  {idx:2d}. {pad}{st}")
        if parsed and parsed[0] == "block":
            indent += 1
    try:
        compile_routine_tree(steps)
    except ValueError as exc:
        print(f"  [!] Syntax note: {exc}")


def execute_routine_nodes(
    robot: SandRobot,
    cfg: dict,
    nodes: List[tuple],
    tag: str,
    auto_confirm: bool = True,
) -> bool:
    for node in nodes:
        ntype = node[0]
        if ntype == "step":
            raw_cmd = node[1]
            print(f"\n[{tag}] {raw_cmd}")
            if not execute_step(robot, cfg, raw_cmd, auto_confirm=auto_confirm):
                return False
        elif ntype == "loop":
            cnt, body = node[1], node[2]
            if not body:
                print("[!] Empty loop block skipped.")
                continue
            it = 0
            try:
                while cnt is None or it < cnt:
                    it += 1
                    loop_lbl = f"∞ #{it}" if cnt is None else f"{it}/{cnt}"
                    sub_tag = f"{tag} | Loop {loop_lbl}"
                    if not execute_routine_nodes(robot, cfg, body, sub_tag, auto_confirm=auto_confirm):
                        return False
            except KeyboardInterrupt:
                robot.send_stop()
                print("\n[!] Loop stopped by user.")
                return False
    return True


def cmd_handshake(robot: SandRobot) -> bool:
    """Hardcoded single command: send done pulse to DO3, then wait for DI3 HIGH."""
    if not cmd_send_signal(robot, ["send-signal", "3", "pulse", "500"]):
        return False
    return cmd_wait_signal(robot, ["wait-signal", "3", "high"])


SMOOTH_PRESETS = {
    "soft": {"accel_mps2": 0.30, "blend_m": 0.006, "curve_step_m": 0.009},
    "smooth": {"accel_mps2": 0.30, "blend_m": 0.006, "curve_step_m": 0.009},
    "balanced": {"accel_mps2": 0.45, "blend_m": 0.005, "curve_step_m": 0.008},
    "crisp": {"accel_mps2": 0.80, "blend_m": 0.003, "curve_step_m": 0.006},
}


def apply_smooth_setting(cfg: dict, mode: str) -> bool:
    key = mode.strip().lower()
    preset = SMOOTH_PRESETS.get(key)
    if preset is None:
        print("Usage: set-smooth <soft|balanced|crisp>")
        return False
    cfg.update(preset)
    save_config(cfg)
    print(
        f"Smoothness '{key}': acc={cfg['accel_mps2']:.2f} m/s², "
        f"blend={cfg['blend_m']*1000:.1f} mm, curve_step={cfg['curve_step_m']*1000:.1f} mm"
    )
    return True


def apply_blend_mm(cfg: dict, raw_val: str) -> bool:
    blend_mm = max(0.0, min(15.0, float(raw_val)))
    cfg["blend_m"] = blend_mm / 1000.0
    save_config(cfg)
    print(f"Blend radius = {cfg['blend_m']*1000:.1f} mm")
    return True


def apply_accel_val(cfg: dict, raw_val: str) -> bool:
    v = float(raw_val)
    # Accept either m/s^2 (e.g. 0.4) or mm/s^2 (e.g. 400)
    if v > 10.0:
        v /= 1000.0
    cfg["accel_mps2"] = max(0.15, min(1.50, v))
    save_config(cfg)
    print(f"Acceleration = {cfg['accel_mps2']:.2f} m/s² ({cfg['accel_mps2']*1000:.0f} mm/s²)")
    return True


def execute_step(robot: SandRobot, cfg: dict, raw_step: str, auto_confirm: bool = False) -> bool:
    """Execute one drawing/IO/motion command. Returns True if succeeded, False on abort/error."""
    raw = raw_step.strip()
    if not raw or raw.startswith("#"):
        return True
    try:
        parts = shlex.split(raw)
    except ValueError as exc:
        print(f"Parse error in '{raw}': {exc}")
        return False
    op = parts[0].lower()

    if op == "draw" and len(parts) >= 2:
        return cmd_draw(robot, cfg, raw.split(None, 1)[1], auto_confirm=auto_confirm)
    if op in ("write", "calligraphy"):
        txt = raw.split(None, 1)[1] if len(parts) >= 2 else ""
        return cmd_write(robot, cfg, txt, preview_only=False, auto_confirm=auto_confirm)
    if op in ("handshake", "sync", "signal", "next"):
        return cmd_handshake(robot)
    if op in ("send-signal", "send", "set-do", "do"):
        return cmd_send_signal(robot, parts)
    if op in ("wait-signal", "wait-in", "wait-di", "recv", "receive-signal"):
        return cmd_wait_signal(robot, parts)
    if op in ("wait", "sleep") and len(parts) == 2:
        secs = max(0.0, float(parts[1]))
        print(f"[WAIT] Sleeping {secs:.1f}s... (Ctrl+C to abort)")
        try:
            time.sleep(secs if not robot.dry_run else min(0.3, secs))
            return True
        except KeyboardInterrupt:
            print("\n[!] Wait aborted.")
            return False
    if op == "home":
        return cmd_home(robot, cfg)
    if op in ("move", "moveto", "wp") and len(parts) >= 2:
        spd_arg = float(parts[2]) if len(parts) >= 3 else None
        return cmd_move_position(robot, cfg, parts[1], speed_mm_s=spd_arg)
    if op == "goto" and len(parts) == 2:
        cmd_goto(robot, cfg, parts[1].lower())
        return True
    if op == "auto-home" and len(parts) == 2:
        val = parts[1].lower()
        if val in ("on", "true", "1", "yes"):
            cfg["auto_home"] = True
        elif val in ("off", "false", "0", "no"):
            cfg["auto_home"] = False
        else:
            print(f"Invalid auto-home value: {parts[1]}")
            return False
        save_config(cfg)
        print(f"Auto-home: {'ON' if cfg['auto_home'] else 'OFF'}")
        return True
    if op == "set-speed" and len(parts) >= 2:
        cfg["draw_speed_mps"] = max(0.005, min(0.22, float(parts[1]) / 1000.0))
        if len(parts) >= 3:
            cfg["travel_speed_mps"] = max(0.010, min(0.22, float(parts[2]) / 1000.0))
        save_config(cfg)
        print(f"Speed: draw={cfg['draw_speed_mps']*1000:.0f} mm/s, travel={cfg['travel_speed_mps']*1000:.0f} mm/s")
        return True
    if op == "set-smooth" and len(parts) == 2:
        return apply_smooth_setting(cfg, parts[1])
    if op == "set-blend" and len(parts) == 2:
        return apply_blend_mm(cfg, parts[1])
    if op == "set-accel" and len(parts) == 2:
        return apply_accel_val(cfg, parts[1])
    if op == "set-z-offset" and len(parts) == 2:
        cfg["z_offset_m"] = float(parts[1]) / 1000.0
        save_config(cfg)
        print(f"Z offset = {cfg['z_offset_m']*1000:+.2f} mm")
        return True
    if op == "rotate" and len(parts) == 2:
        deg = int(parts[1]) % 360
        if deg in (0, 90, 180, 270):
            cfg["rotate_deg"] = deg
            save_config(cfg)
            print(f"Rotation = {deg}°")
            return True
    if op == "mirror" and len(parts) == 2:
        cfg["mirror"] = parts[1].lower() in ("on", "true", "1", "yes")
        save_config(cfg)
        print(f"Mirror = {'ON' if cfg['mirror'] else 'OFF'}")
        return True

    print(f"[!] Unsupported routine step: '{raw}'")
    return False


def cmd_routine_edit(name: str) -> None:
    clean = _sanitize_routine_name(name)
    if not clean:
        print("Invalid routine name.")
        return
    try:
        steps = load_routine(clean) if os.path.exists(routine_path(clean)) else []
    except Exception:
        steps = []

    print(f"\n=== Routine Builder: '{clean}' ===")
    print("Type commands: 'draw zen', 'handshake' (DO3->DI3), 'write Hi', 'home'")
    print("Loops: 'loop' ... 'end' (infinite) | 'repeat 3' ... 'end' | or one-liner 'loop draw zen'")
    print("Builder commands: show | del <#> | move <from> <to> | clear | save | cancel")
    print_routine_steps(clean, steps)

    while True:
        try:
            line = input(f"add[{clean}]> ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nCancelled.")
            return
        if not line:
            continue
        low = line.lower()
        parts = low.split()
        if low in ("help", "?"):
            print("Builder commands: show | del <#> | move <from> <to> | clear | save | cancel | help")
            print(
                "Valid step commands:\n"
                "  draw <pattern|text:...|file:...>   write <text> (or calligraphy)\n"
                "  move <waypoint> [speed_mm_s]       home | goto <bl|br|tr|tl|center>\n"
                "  handshake (DO3->DI3)               wait <seconds>\n"
                "  send-signal <pin> [pulse|high|low] [ms]\n"
                "  wait-signal <pin> [high|low|rising|falling] [timeout_s]\n"
                "  set-speed <draw> [travel]          set-z-offset <mm>\n"
                "  rotate <0|90|180|270>              mirror <on|off> | auto-home <on|off>\n"
                "  loop ... end                       repeat <N> ... end\n"
                "  loop <single_cmd>                  repeat <N> <single_cmd>"
            )
            continue
        if low in ("save", "done"):
            try:
                compile_routine_tree(steps)
            except ValueError as exc:
                print(f"[!] {exc} (fix or add 'end' before saving)")
                continue
            path = save_routine(clean, steps)
            print(f"Saved {len(steps)} step(s) to {path}")
            print(f"Run it with: run {clean}   (or: draw {clean})")
            return
        if low == "cancel":
            print("Cancelled without saving.")
            return
        if low == "show":
            print_routine_steps(clean, steps)
        elif low == "clear":
            steps.clear()
            print("Cleared.")
        elif parts[0] == "del" and len(parts) == 2 and parts[1].isdigit():
            idx = int(parts[1]) - 1
            if 0 <= idx < len(steps):
                removed = steps.pop(idx)
                print(f"Removed #{idx+1}: {removed}")
            else:
                print("Index out of range.")
        elif parts[0] == "move" and len(parts) == 3 and parts[1].isdigit() and parts[2].isdigit():
            i_from, i_to = int(parts[1]) - 1, int(parts[2]) - 1
            if 0 <= i_from < len(steps) and 0 <= i_to < len(steps):
                item = steps.pop(i_from)
                steps.insert(i_to, item)
                print_routine_steps(clean, steps)
            else:
                print("Index out of range.")
        else:
            steps.append(line)
            print(f"  + {len(steps):2d}. {line}")


def cmd_routine_run(robot: SandRobot, cfg: dict, name: str, loops_arg: str = "1", skip_confirm: bool = False) -> None:
    try:
        steps = load_routine(name)
    except FileNotFoundError:
        print(f"[!] Routine '{name}' not found. Run 'routine list' to see saved routines.")
        return
    if not steps:
        print(f"[!] Routine '{name}' is empty.")
        return

    try:
        nodes = compile_routine_tree(steps)
    except ValueError as exc:
        print(f"[!] Routine syntax error: {exc}")
        return

    infinite = loops_arg.lower() in ("loop", "inf", "forever")
    loops = 1 if infinite else max(1, int(loops_arg))
    print_routine_steps(name, steps)
    if not infinite and loops > 1:
        print(f"Outer repeat: {loops}x")
    elif infinite:
        print("Outer repeat: FOREVER (Ctrl+C to stop)")

    if not skip_confirm:
        ans = input("Press Enter to RUN routine (anything else cancels): ").strip().lower()
        if ans not in ("", "y", "yes", "run"):
            print("Cancelled.")
            return

    run_idx = 0
    while infinite or run_idx < loops:
        run_idx += 1
        tag = f"Pass {run_idx}" if infinite else (f"Pass {run_idx}/{loops}" if loops > 1 else name)
        print(f"\n=== Running '{name}' ({tag}) ===")
        if not execute_routine_nodes(robot, cfg, nodes, tag, auto_confirm=True):
            print(f"[!] Routine '{name}' stopped.")
            return
    print(f"\n[OK] Routine '{name}' finished!")


COMMAND_SECTIONS = [
    (
        "Robot & Positioning",
        [
            ("status", "", "Show live robot state, TCP pose, and bridge status"),
            ("jog", "", "Terminal WASD/QE jogger (Enter captures pose)"),
            ("free", "aliases: freedrive", "Freely move the robot arm by hand (Enter locks arm)"),
            ("home", "", "Move safely to the saved home position"),
            ("goto <bl|br|tr|tl|center>", "", "Move safely above a board corner or center at lift height"),
            ("stop", "", "Immediately send stopl(1.5) & clear motion queue"),
            ("reconnect", "", "Re-bind ports 50002/50003 if another script held them"),
        ],
    ),
    (
        "Waypoints (Custom Positions)",
        [
            ("save-pos <name> [jog|free|here]", "aliases: set-pos, save-waypoint, wp-save", "Save a named TCP waypoint"),
            ("move <name> [speed_mm_s]", "aliases: moveto, wp", "Move straight to a saved waypoint (or 'home'; works in routines)"),
            ("positions", "aliases: waypoints, pos-list", "List all saved waypoints with coordinates"),
            ("del-pos <name>", "aliases: rm-pos", "Delete a saved waypoint"),
        ],
    ),
    (
        "Board Calibration & Settings",
        [
            ("calibrate", "", "Interactive 2-corner rectangle calibration (Corner 1 BL, Corner 2 TR, Z)"),
            ("set-corner <1|2|bl|tr>", "aliases: edit-corner", "Edit/re-capture Corner 1 (BL) or Corner 2 (TR)"),
            ("set-z [jog|free|here|auto|mm]", "", "Set sand draw Z height (interactive menu if no arg)"),
            ("set-z-offset <mm>", "", "Fine Z depth tweak in mm (e.g. -2 to dig deeper)"),
            ("set-lift <jog|free|mm>", "", "Set safe travel clearance above sand in mm"),
            ("set-margin <mm>", "", "Safety margin inside tray edges in mm (default 15)"),
            ("set-speed <draw> [travel]", "", "Set draw & travel speeds in mm/s (default 50, 90)"),
            ("set-smooth <soft|balanced|crisp>", "", "Apply smoothness preset (soft=gentlest curves & accel)"),
            ("set-blend <mm>", "", "Set curve blend radius in mm (0..15, default 5)"),
            ("set-accel <m_s2>", "", "Set acceleration in m/s² (0.15..1.5, default 0.45) or mm/s²"),
            ("set-home [jog|free|here|clear]", "", "Set or clear the saved home pose"),
            ("auto-home <on|off>", "", "Toggle automatic return to home after finishing a drawing"),
            ("rotate <0|90|180|270>", "", "Rotate drawing orientation on the tray"),
            ("mirror <on|off>", "", "Flip drawing horizontally if mirrored"),
            ("board", "", "Show calibrated tray corners, settings, and waypoints"),
        ],
    ),
    (
        "Drawing & Preview",
        [
            ("list", "", "List all built-in patterns, saved routines, and waypoints"),
            ("preview <pattern|text:...|file:...>", "", "Render ASCII preview & path stats without moving robot (or 'preview write <text>')"),
            ("draw <pattern|routine>", "", "Draw a pattern, 'text:<msg>', 'file:<path>', OR run a saved routine"),
            ("write [text]", "aliases: calligraphy", "Write custom text in cursive calligraphy"),
        ],
    ),
    (
        "Digital I/O & Delays",
        [
            ("io", "", "Show live Digital Input (DI0-7) & Digital Output (DO0-7) pin states"),
            ("handshake", "aliases: sync, signal, next", "Send done pulse on DO3, then wait for DI3 HIGH"),
            ("send-signal <pin> [mode] [ms]", "aliases: send, set-do, do", "Set DO pin: pulse (default 500ms), high, or low"),
            ("wait-signal <pin> [mode] [s]", "aliases: wait-in, wait-di, recv, receive-signal", "Wait for DI pin: high (default), low, rising, or falling"),
            ("wait <seconds>", "aliases: sleep", "Pause execution for <seconds> (Ctrl+C aborts)"),
        ],
    ),
    (
        "Routines & Loops",
        [
            ("routine new <name>", "aliases: routine edit, routine create, seq", "Open interactive builder to create or edit a saved command list"),
            ("routine add <name> <cmd>", "", "Append one command step to a saved routine"),
            ("routine show <name>", "", "Print all numbered steps in a saved routine"),
            ("routine list", "aliases: routines, routine ls", "List all saved routines"),
            ("routine delete <name>", "aliases: routine del, routine rm", "Delete a saved routine"),
            ("routine run <name> [N|loop]", "aliases: run <name>", "Run a saved routine N times or 'loop' forever"),
            ("loop <cmd> / repeat <N> <cmd>", "aliases: for", "Repeat one command infinitely or N times (use 'loop'..'end' inside routines)"),
        ],
    ),
    (
        "Help & Session",
        [
            ("help [filter]", "aliases: ?, commands, cmds", "Show all commands, or filter by keyword (e.g. 'help move')"),
            ("quit", "aliases: exit, q", "Exit the CLI cleanly"),
        ],
    ),
]


def print_help(topic: str | None = None) -> None:
    needle = (topic or "").strip().lower()
    if not needle:
        print("\n=== UR5e Sand Art CLI — All Possible Commands ===")
        for section, rows in COMMAND_SECTIONS:
            print(f"\n[{section}]")
            for sig, extra, desc in rows:
                alias_note = f"  [{extra}]" if extra else ""
                print(f"  {sig:<34} {desc}{alias_note}")
        print("\nTips: Type 'list' for patterns/routines/waypoints, 'help <word>' to filter, or 'routine new <name>' -> 'help' inside the builder.")
        return

    matches = []
    for section, rows in COMMAND_SECTIONS:
        for sig, extra, desc in rows:
            haystack = f"{section} {sig} {extra} {desc}".lower()
            if needle in haystack:
                matches.append((section, sig, extra, desc))
    if not matches:
        print(f"No commands matched '{topic}'. Type 'help' to see every command.")
        return
    print(f"\n=== Help matching '{topic}' ===")
    for section, sig, extra, desc in matches:
        alias_note = f"  [{extra}]" if extra else ""
        print(f"  ({section}) {sig:<30} {desc}{alias_note}")


def main() -> int:
    parser = argparse.ArgumentParser(description="UR5e Japanese Sand Art Terminal CLI")
    parser.add_argument("--ip", default=DEFAULT_IP, help=f"UR5e IPv4 address (default: {DEFAULT_IP})")
    parser.add_argument("--dry-run", action="store_true", help="Run without connecting to a real robot")
    parser.add_argument("--cmd", help="Run a single command non-interactively (e.g. 'preview zen')")
    parser.add_argument("--run", help="Run a saved routine directly by name")
    args = parser.parse_args()

    cfg = load_config()
    robot = SandRobot(args.ip, dry_run=args.dry_run)
    robot.start()
    deadline = time.time() + 1.0
    while time.time() < deadline:
        with robot.lock:
            if robot.robot_mode != -1:
                break
        time.sleep(0.05)

    try:
        if args.cmd:
            parts = shlex.split(args.cmd)
            if parts and parts[0] == "preview" and len(parts) > 1:
                if parts[1] == "write" and len(parts) > 2:
                    cmd_write(robot, cfg, " ".join(parts[2:]), preview_only=True)
                else:
                    cmd_preview(cfg, " ".join(parts[1:]))
            elif parts and parts[0] in ("write", "calligraphy") and len(parts) > 1:
                cmd_write(robot, cfg, " ".join(parts[1:]), preview_only=True)
            elif parts and parts[0] == "list":
                print("\nAvailable patterns:")
                for k, (desc, _) in sp.PATTERNS.items():
                    print(f"  {k:<12} {desc}")
                items = list_routines()
                if items:
                    print("\nSaved routines (run with 'run <name>' or 'draw <name>'):")
                    for rname, cnt in items:
                        print(f"  {rname:<12} ({cnt} step(s))")
            elif parts and parts[0].lower() in ("help", "?", "commands", "cmds"):
                print_help(parts[1] if len(parts) >= 2 else None)
            elif parts and parts[0] == "status":
                print_status(robot, cfg)
            elif parts and parts[0] == "board":
                print_board(cfg)
            else:
                print(f"Unsupported --cmd: {args.cmd}")
            return 0
        if args.run:
            cmd_routine_run(robot, cfg, args.run, loops_arg="1", skip_confirm=False)
            return 0

        print("UR5e Japanese Sand Art CLI (type 'help' for commands)")
        print_status(robot, cfg)

        while True:
            try:
                raw = input("\nsand> ").strip()
            except EOFError:
                break
            except KeyboardInterrupt:
                print()
                continue
            if not raw:
                continue
            try:
                parts = shlex.split(raw)
            except ValueError as exc:
                print(f"Parse error: {exc}")
                continue
            op = parts[0].lower()

            if op in ("quit", "exit", "q"):
                break
            if op in ("help", "?", "commands", "cmds"):
                print_help(" ".join(parts[1:]) if len(parts) >= 2 else None)
            elif op == "status":
                print_status(robot, cfg)
            elif op == "board":
                print_board(cfg)
            elif op == "jog":
                run_terminal_jog(robot, "Manual WASD/QE Jog")
            elif op in ("free", "freedrive"):
                run_freedrive_capture(robot, "Free movement (hand-guiding)")
            elif op == "calibrate":
                cmd_calibrate(robot, cfg)
            elif op in ("set-corner", "edit-corner") and len(parts) == 2:
                key = normalize_corner_key(parts[1])
                if key is None:
                    print("Usage: set-corner <1|2|bl|tr>")
                    continue
                label = "Corner 1 (BL)" if key == "bl" else "Corner 2 (TR)"
                pose = capture_pose_prompt(robot, label, cfg["corners"][key])
                if pose is not None:
                    cfg["corners"][key] = pose
                    if key == "bl" or cfg.get("orientation") is None:
                        cfg["orientation"] = pose[3:6]
                    cfg["calibrated"] = True
                    save_config(cfg)
                    print(f"Updated {label}: ({pose[0]*1000:+.1f}, {pose[1]*1000:+.1f}, {pose[2]*1000:+.1f} mm)")
            elif op == "set-z":
                if len(parts) == 1:
                    _edit_z_settings(robot, cfg)
                    save_config(cfg)
                    continue
                val = parts[1].lower()
                if val == "jog":
                    res = run_terminal_jog(robot, "Jog Z to sand surface (Q/E up/down, Enter=set draw Z)")
                    if res is None:
                        continue
                    cfg["z_fixed"] = float(res[2])
                    print(f"Draw Z locked to jogged TCP Z = {cfg['z_fixed']*1000:.2f} mm")
                elif val in ("f", "free", "freedrive"):
                    res = run_freedrive_capture(robot, "Move stylus to sand surface")
                    if res is None:
                        continue
                    cfg["z_fixed"] = float(res[2])
                    print(f"Draw Z locked to TCP Z = {cfg['z_fixed']*1000:.2f} mm")
                elif val == "here":
                    with robot.lock:
                        cfg["z_fixed"] = float(robot.tcp_actual[2])
                    print(f"Draw Z locked to current TCP Z = {cfg['z_fixed']*1000:.2f} mm")
                elif val == "auto":
                    cfg["z_fixed"] = None
                    print("Draw Z set to corner plane.")
                else:
                    cfg["z_fixed"] = float(val) / 1000.0
                    print(f"Draw Z set to {cfg['z_fixed']*1000:.2f} mm")
                if len(parts) >= 3:
                    cfg["z_lift_m"] = max(0.003, float(parts[2]) / 1000.0)
                save_config(cfg)
            elif op == "set-z-offset" and len(parts) == 2:
                cfg["z_offset_m"] = float(parts[1]) / 1000.0
                save_config(cfg)
                print(f"Z offset = {cfg['z_offset_m']*1000:+.2f} mm")
            elif op == "set-lift" and len(parts) == 2:
                if parts[1].lower() == "jog":
                    ref_z = _reference_draw_z(cfg)
                    res = run_terminal_jog(robot, f"Jog Z above draw height ({ref_z*1000:.1f} mm), Enter=set lift")
                    if res is not None:
                        lift_m = float(res[2]) - ref_z
                        if lift_m < 0.002:
                            print(f"Jogged Z ({res[2]*1000:.1f} mm) is not above draw Z ({ref_z*1000:.1f} mm).")
                        else:
                            cfg["z_lift_m"] = lift_m
                            save_config(cfg)
                            print(f"Lift clearance = +{cfg['z_lift_m']*1000:.1f} mm")
                elif parts[1].lower() in ("f", "free", "freedrive"):
                    ref_z = _reference_draw_z(cfg)
                    res = run_freedrive_capture(robot, f"Move arm above draw height ({ref_z*1000:.1f} mm)")
                    if res is not None:
                        lift_m = float(res[2]) - ref_z
                        if lift_m < 0.002:
                            print(f"Pose Z ({res[2]*1000:.1f} mm) is not above draw Z ({ref_z*1000:.1f} mm).")
                        else:
                            cfg["z_lift_m"] = lift_m
                            save_config(cfg)
                            print(f"Lift clearance = +{cfg['z_lift_m']*1000:.1f} mm")
                else:
                    cfg["z_lift_m"] = max(0.003, float(parts[1]) / 1000.0)
                    save_config(cfg)
                    print(f"Lift clearance = +{cfg['z_lift_m']*1000:.1f} mm")
            elif op == "set-margin" and len(parts) == 2:
                cfg["margin_m"] = max(0.0, float(parts[1]) / 1000.0)
                save_config(cfg)
                print(f"Margin = {cfg['margin_m']*1000:.1f} mm")
            elif op == "set-speed" and len(parts) >= 2:
                cfg["draw_speed_mps"] = max(0.005, min(0.22, float(parts[1]) / 1000.0))
                if len(parts) >= 3:
                    cfg["travel_speed_mps"] = max(0.010, min(0.22, float(parts[2]) / 1000.0))
                save_config(cfg)
                print(f"Speed: draw={cfg['draw_speed_mps']*1000:.0f} mm/s, travel={cfg['travel_speed_mps']*1000:.0f} mm/s")
            elif op == "set-smooth":
                if len(parts) == 2:
                    apply_smooth_setting(cfg, parts[1])
                else:
                    print("Usage: set-smooth <soft|balanced|crisp>")
            elif op == "set-blend" and len(parts) == 2:
                apply_blend_mm(cfg, parts[1])
            elif op == "set-accel" and len(parts) == 2:
                apply_accel_val(cfg, parts[1])
            elif op == "set-home":
                arg = parts[1].lower() if len(parts) >= 2 else ""
                if arg == "clear":
                    cfg["home_pose"] = None
                    save_config(cfg)
                    print("Home position cleared.")
                elif arg == "here":
                    with robot.lock:
                        cfg["home_pose"] = [float(x) for x in robot.tcp_actual]
                    save_config(cfg)
                    hp = cfg["home_pose"]
                    print(f"Home saved: ({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm)")
                elif arg == "jog":
                    res = run_terminal_jog(robot, "Jog to HOME position (Enter=save)")
                    if res is not None:
                        cfg["home_pose"] = [float(x) for x in res]
                        save_config(cfg)
                        hp = cfg["home_pose"]
                        print(f"Home saved: ({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm)")
                elif arg in ("f", "free", "freedrive"):
                    res = run_freedrive_capture(robot, "Move arm by hand to HOME position")
                    if res is not None:
                        cfg["home_pose"] = [float(x) for x in res]
                        save_config(cfg)
                        hp = cfg["home_pose"]
                        print(f"Home saved: ({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm)")
                elif not arg:
                    ans = input("Set HOME — [Enter]=live TCP, 'j'=jog, 'f'=freedrive, 'clear'=disable, 'c'=cancel: ").strip().lower()
                    if ans == "c":
                        continue
                    if ans == "clear":
                        cfg["home_pose"] = None
                        save_config(cfg)
                        print("Home position cleared.")
                    elif ans == "j":
                        res = run_terminal_jog(robot, "Jog to HOME position (Enter=save)")
                        if res is not None:
                            cfg["home_pose"] = [float(x) for x in res]
                            save_config(cfg)
                            hp = cfg["home_pose"]
                            print(f"Home saved: ({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm)")
                    elif ans in ("f", "free", "freedrive"):
                        res = run_freedrive_capture(robot, "Move arm by hand to HOME position")
                        if res is not None:
                            cfg["home_pose"] = [float(x) for x in res]
                            save_config(cfg)
                            hp = cfg["home_pose"]
                            print(f"Home saved: ({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm)")
                    else:
                        with robot.lock:
                            cfg["home_pose"] = [float(x) for x in robot.tcp_actual]
                        save_config(cfg)
                        hp = cfg["home_pose"]
                        print(f"Home saved: ({hp[0]*1000:+.1f}, {hp[1]*1000:+.1f}, {hp[2]*1000:+.1f} mm)")
                else:
                    print("Usage: set-home [jog|free|here|clear]")
            elif op == "auto-home" and len(parts) == 2:
                val = parts[1].lower()
                if val in ("on", "true", "1", "yes"):
                    cfg["auto_home"] = True
                elif val in ("off", "false", "0", "no"):
                    cfg["auto_home"] = False
                else:
                    print("Usage: auto-home <on|off>")
                    continue
                save_config(cfg)
                print(f"Auto-home after drawing: {'ON' if cfg['auto_home'] else 'OFF'}")
            elif op == "home":
                cmd_home(robot, cfg)
            elif op in ("save-pos", "set-pos", "save-waypoint", "wp-save"):
                cmd_save_position(robot, cfg, parts)
            elif op in ("move", "moveto", "wp") and len(parts) >= 2:
                spd_arg = float(parts[2]) if len(parts) >= 3 else None
                cmd_move_position(robot, cfg, parts[1], speed_mm_s=spd_arg)
            elif op in ("positions", "waypoints", "pos-list"):
                cmd_list_positions(cfg)
            elif op in ("del-pos", "rm-pos") and len(parts) == 2:
                pname = _sanitize_pos_name(parts[1])
                if pname in (cfg.get("positions") or {}):
                    del cfg["positions"][pname]
                    save_config(cfg)
                    print(f"Deleted waypoint '{pname}'.")
                else:
                    print(f"Waypoint '{parts[1]}' not found.")
            elif op == "rotate" and len(parts) == 2:
                try:
                    deg = int(parts[1]) % 360
                    if deg not in (0, 90, 180, 270):
                        raise ValueError
                    cfg["rotate_deg"] = deg
                    save_config(cfg)
                    print(f"Board rotation set to {deg}°.")
                except ValueError:
                    print("Usage: rotate <0|90|180|270>")
            elif op == "mirror" and len(parts) == 2:
                val = parts[1].lower()
                if val in ("on", "true", "1", "yes"):
                    cfg["mirror"] = True
                elif val in ("off", "false", "0", "no"):
                    cfg["mirror"] = False
                else:
                    print("Usage: mirror <on|off>")
                    continue
                save_config(cfg)
                print(f"Board mirror: {'ON' if cfg['mirror'] else 'OFF'}")
            elif op == "list":
                print("\nAvailable patterns:")
                for k, (desc, _) in sp.PATTERNS.items():
                    print(f"  {k:<12} {desc}")
                print("  text:<msg>   Cursive calligraphy text")
                print("  file:<path>  Custom normalized [0..1] strokes JSON")
                items = list_routines()
                print("\nSaved routines (run with 'run <name>' or 'draw <name>'):")
                if not items:
                    print("  (none yet — create one with 'routine new <name>')")
                else:
                    for rname, cnt in items:
                        print(f"  {rname:<12} ({cnt} step(s))")
                cmd_list_positions(cfg)
            elif op == "preview" and len(parts) >= 2:
                if parts[1].lower() in ("write", "calligraphy") and len(parts) >= 3:
                    cmd_write(robot, cfg, raw.split(None, 2)[2], preview_only=True)
                else:
                    cmd_preview(cfg, raw.split(None, 1)[1])
            elif op == "draw" and len(parts) >= 2:
                target = raw.split(None, 1)[1].strip()
                if (
                    target not in sp.PATTERNS
                    and not target.startswith(("text:", "file:"))
                    and _sanitize_routine_name(target) == target
                    and os.path.exists(routine_path(target))
                ):
                    cmd_routine_run(robot, cfg, target)
                else:
                    cmd_draw(robot, cfg, target)
            elif op in ("write", "calligraphy"):
                inline_txt = raw.split(None, 1)[1] if len(parts) >= 2 else ""
                cmd_write(robot, cfg, inline_txt, preview_only=False)
            elif op == "goto" and len(parts) == 2:
                cmd_goto(robot, cfg, parts[1].lower())
            elif op == "io":
                cmd_io(robot)
            elif op in ("handshake", "sync", "signal", "next"):
                cmd_handshake(robot)
            elif op in ("send-signal", "send", "set-do", "do"):
                cmd_send_signal(robot, parts)
            elif op in ("wait-signal", "wait-in", "wait-di", "recv", "receive-signal"):
                cmd_wait_signal(robot, parts)
            elif op in ("wait", "sleep") and len(parts) == 2:
                execute_step(robot, cfg, raw, auto_confirm=True)
            elif op in ("routine", "seq"):
                sub = parts[1].lower() if len(parts) >= 2 else "list"
                if sub in ("list", "ls"):
                    items = list_routines()
                    if not items:
                        print("No saved routines yet. Run 'routine new <name>' to create one.")
                    else:
                        print("\nSaved routines:")
                        for rname, cnt in items:
                            print(f"  {rname:<20} ({cnt} steps)")
                elif sub in ("new", "edit", "create") and len(parts) >= 3:
                    cmd_routine_edit(parts[2])
                elif sub == "add" and len(parts) >= 4:
                    rname = _sanitize_routine_name(parts[2])
                    step_txt = raw.split(None, 3)[3]
                    existing = load_routine(rname) if os.path.exists(routine_path(rname)) else []
                    existing.append(step_txt)
                    save_routine(rname, existing)
                    print(f"Added to '{rname}' (#{len(existing)}): {step_txt}")
                elif sub == "show" and len(parts) >= 3:
                    try:
                        print_routine_steps(parts[2], load_routine(parts[2]))
                    except FileNotFoundError:
                        print(f"Routine '{parts[2]}' not found.")
                elif sub in ("delete", "del", "rm") and len(parts) >= 3:
                    try:
                        p = routine_path(parts[2])
                        os.remove(p)
                        print(f"Deleted routine '{parts[2]}'.")
                    except FileNotFoundError:
                        print(f"Routine '{parts[2]}' not found.")
                elif sub == "run" and len(parts) >= 3:
                    loops_arg = parts[3] if len(parts) >= 4 else "1"
                    cmd_routine_run(robot, cfg, parts[2], loops_arg=loops_arg)
                else:
                    print("Usage: routine <new|edit|add|show|list|delete|run> <name> ...")
            elif op == "routines":
                items = list_routines()
                if not items:
                    print("No saved routines yet. Run 'routine new <name>' to create one.")
                else:
                    for rname, cnt in items:
                        print(f"  {rname:<20} ({cnt} steps)")
            elif op == "run" and len(parts) >= 2:
                loops_arg = parts[2] if len(parts) >= 3 else "1"
                cmd_routine_run(robot, cfg, parts[1], loops_arg=loops_arg)
            elif op in ("loop", "repeat", "for"):
                try:
                    parsed = _parse_loop_header(raw)
                except ValueError as exc:
                    print(f"Error: {exc}")
                    continue
                if parsed and parsed[0] == "inline" and parsed[2]:
                    cnt, sub_cmd = parsed[1], parsed[2]
                    nodes = [("loop", cnt, [("step", sub_cmd)])]
                    execute_routine_nodes(robot, cfg, nodes, "CLI", auto_confirm=True)
                else:
                    print("Usage: loop <cmd>  or  repeat <N> <cmd>  (use multi-line 'loop'..'end' inside 'routine new <name>')")
            elif op == "reconnect":
                ok = robot.start_bridge()
                print("Bridge listening on 50002/50003!" if ok else f"Still failed: {robot.bridge_error}")
            elif op == "stop":
                robot.send_stop()
                print("Sent stopl(1.5).")
            else:
                print("Unknown command or missing argument. Type 'help'.")
    finally:
        robot.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())

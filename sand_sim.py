"""Simulator backend for the UR5e zen sand-art robot.

SimRobot mirrors the public interface of sand_art.SandRobot (same attributes
and methods the command layer uses) so every command - draw, write, goto,
home, move, routines, IO - runs unchanged against the virtual arm. It executes
waypoint queues and speed jogs on a background thread with real timing, so the
GUI shows exactly what the real robot would be doing.

Motion model: each queued waypoint is a movel to a TCP pose
[x, y, z, rx, ry, rz, speed, accel, blend]. Joints are solved once per
waypoint (numeric IK seeded from the current configuration) and interpolated
over the segment duration; TCP state comes back out through forward
kinematics, same as reading the real controller.
"""

import math
import threading
import time
from typing import List, Optional, Sequence, Tuple

import ur5e_kinematics as kin

DEFAULT_TCP: Tuple[float, ...] = (0.5, -0.2, 0.25, 0.0, math.pi, 0.0)
# Seed near the classic UR "elbow up" ready pose so IK lands on a natural branch
_Q_SEED = (0.0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0)
_TICK = 1.0 / 30.0


class SimRobot:
    """Drop-in simulated replacement for sand_art.SandRobot."""

    def __init__(self, ip: str = "sim", dry_run: bool = False) -> None:
        self.ip = ip
        # Commands check robot.dry_run to take shortcut paths; the sim runs the
        # real code paths so behavior mirrors the physical robot.
        self.dry_run = False
        self.host_ip = "127.0.0.1"
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()

        self.rt_connected = True
        init_target = kin.pose_to_mat(DEFAULT_TCP)
        self.q_actual: Tuple[float, ...] = tuple(kin.ik(init_target, _Q_SEED))
        self.tcp_actual: Tuple[float, ...] = kin.mat_to_pose(kin.fk(self.q_actual))
        self.tcp_speed: Tuple[float, ...] = (0.0,) * 6
        self.robot_mode = 7          # RUNNING
        self.safety_mode = 1         # NORMAL
        self.program_state = "PLAYING (SIM)"
        self.di_bits = 0
        self.do_bits = 0

        self.bridge_listening = False
        self.bridge_error = ""
        self.extctrl_sent = False
        self.motion_connected = False
        self.remaining_wps = 0
        self.queue_done_ev = threading.Event()
        self.queue_done_ev.set()

        self._queue: List[List[float]] = []
        self._speedl: Tuple[float, ...] = (0.0,) * 6
        self._freedrive = False
        self._worker: Optional[threading.Thread] = None

    # -- lifecycle ---------------------------------------------------------

    def start(self) -> None:
        self.stop_ev.clear()
        self.start_bridge()
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()

    def stop(self) -> None:
        self.send_stop()
        self.stop_ev.set()
        self.motion_connected = False
        self.bridge_listening = False

    def start_bridge(self) -> bool:
        self.bridge_listening = True
        self.bridge_error = ""
        self.motion_connected = True
        return True

    # -- motion interface --------------------------------------------------

    def enqueue_waypoints(self, wps: List[List[float]]) -> None:
        self.queue_done_ev.clear()
        with self.lock:
            self._queue.extend([list(wp) for wp in wps])
            self.remaining_wps = len(self._queue)

    def send_speedl(self, vel: Tuple[float, float, float, float, float, float]) -> None:
        with self.lock:
            self._speedl = tuple(float(v) for v in vel)

    def send_idle(self) -> None:
        self.send_speedl((0.0,) * 6)

    def send_stop(self) -> None:
        with self.lock:
            self._speedl = (0.0,) * 6
            self._queue.clear()
            self.remaining_wps = 0
            self.tcp_speed = (0.0,) * 6
        self.queue_done_ev.set()

    def start_freedrive(self) -> None:
        self._freedrive = True

    def end_freedrive(self) -> None:
        self._freedrive = False

    # -- IO interface --------------------------------------------------------

    def set_digital_out(self, pin_code: int, state: bool) -> None:
        bit = pin_code if pin_code < 10 else (pin_code - 2 if pin_code < 20 else pin_code - 4)
        with self.lock:
            if state:
                self.do_bits |= (1 << bit)
            else:
                self.do_bits &= ~(1 << bit)

    def get_digital_in(self, bit_idx: int) -> bool:
        with self.lock:
            return bool((self.di_bits >> bit_idx) & 1)

    def get_digital_out(self, bit_idx: int) -> bool:
        with self.lock:
            return bool((self.do_bits >> bit_idx) & 1)

    def set_digital_in(self, bit_idx: int, state: bool) -> None:
        """Sim-only: lets the GUI drive DI pins for handshake/wait-signal tests."""
        with self.lock:
            if state:
                self.di_bits |= (1 << bit_idx)
            else:
                self.di_bits &= ~(1 << bit_idx)

    # -- background motion loop ---------------------------------------------

    def _loop(self) -> None:
        while not self.stop_ev.is_set():
            t0 = time.time()
            with self.lock:
                q = list(self.q_actual)
                next_wp = self._queue[0] if self._queue else None
                speedl = self._speedl

            if next_wp is not None:
                self._run_segment(q, next_wp)
            elif any(abs(v) > 1e-9 for v in speedl[:3]):
                self._jog_tick(q, speedl, _TICK)
            else:
                with self.lock:
                    self.tcp_speed = (0.0,) * 6
                time.sleep(_TICK)
            _ = t0

    def _run_segment(self, q: List[float], wp: List[float]) -> None:
        """Interpolate one movel segment in joint space over its duration."""
        target = wp[:6]
        speed = float(wp[6]) if len(wp) > 6 and wp[6] else 0.05
        with self.lock:
            cur = self.tcp_actual
        dist = math.dist(cur[:3], target[:3])
        duration = max(0.1, dist / max(0.005, speed))

        q_goal = kin.ik(kin.pose_to_mat(target), q)
        # shortest angular distance per joint
        dq = [(g - s + math.pi) % (2 * math.pi) - math.pi for s, g in zip(q, q_goal)]

        steps = max(1, int(duration / _TICK))
        prev_tcp = cur
        for i in range(1, steps + 1):
            if self.stop_ev.is_set():
                return
            with self.lock:
                if not self._queue or self._queue[0] is not wp:
                    return  # stopped/cleared mid-segment
            f = i / steps
            # smoothstep profile so starts/stops look like the real accel ramps
            s = f * f * (3.0 - 2.0 * f)
            q_now = [q[j] + dq[j] * s for j in range(6)]
            tcp_now = kin.mat_to_pose(kin.fk(q_now))
            with self.lock:
                self.q_actual = tuple(q_now)
                self.tcp_actual = tcp_now
                self.tcp_speed = tuple(
                    (tcp_now[k] - prev_tcp[k]) / _TICK for k in range(6)
                )
            prev_tcp = tcp_now
            time.sleep(_TICK)

        with self.lock:
            if self._queue and self._queue[0] is wp:
                self._queue.pop(0)
                self.remaining_wps = len(self._queue)
                if not self._queue:
                    self.queue_done_ev.set()
            self.tcp_speed = (0.0,) * 6

    def _jog_tick(self, q: List[float], vel: Sequence[float], dt: float) -> None:
        with self.lock:
            cur = self.tcp_actual
        target = list(cur)
        for k in range(3):
            target[k] += vel[k] * dt
        q_new = kin.ik(kin.pose_to_mat(target), q, max_iter=8)
        tcp_now = kin.mat_to_pose(kin.fk(q_new))
        with self.lock:
            self.q_actual = tuple(q_new)
            self.tcp_actual = tcp_now
            self.tcp_speed = tuple(vel)
        time.sleep(_TICK)

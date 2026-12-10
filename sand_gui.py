"""Tkinter GUI for the UR5e zen sand-art robot.

Three panes:
  - Arm view: live 3D wireframe of the arm (forward kinematics on the reported
    joints), the sand board from the saved calibration, and the TCP trail left
    while the pen is down. Driven by the simulator backend by default, or by
    the real robot with --ip (the view then mirrors the physical arm, since it
    renders the joints the controller reports).
  - Commands: a button for every command in sand_art.COMMAND_SECTIONS, a
    pattern picker for preview/draw, a jog pad, and DI toggles (sim only).
  - Blocks: a routine editor where each row is one routine step (draw, write,
    move, IO, loops) - the block-coding path on top of the existing routine
    JSON files.

Everything runs through the same command layer as the CLI
(sand_art.dispatch_command / sand_art.execute_step), so behavior matches the
terminal one for one.

Usage:
    python3 sand_gui.py              # simulator backend (no robot needed)
    python3 sand_gui.py --ip 192.168.1.103   # connect to the real UR5e
"""

import argparse
import math
import queue
import shlex
import sys
import threading
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

import sand_art
import sand_patterns as sp
import ur5e_kinematics as kin
from sand_sim import SimRobot

# Ops that need an interactive terminal (curses or multi-prompt flows). The GUI
# offers its own jog pad instead; everything else runs as typed.
TERMINAL_ONLY_OPS = {"jog", "free", "freedrive", "calibrate", "set-corner", "edit-corner"}

# Ops whose CLI path may prompt for confirmation; in the GUI they run through
# execute_step / cmd_routine_run with the confirm skipped (the click IS the
# confirmation).
STEP_OPS = {
    "draw", "write", "calligraphy", "handshake", "sync", "signal", "next",
    "send-signal", "send", "set-do", "do", "wait-signal", "wait-in", "wait-di",
    "recv", "receive-signal", "wait", "sleep", "home", "move", "moveto", "wp",
    "goto", "auto-home", "set-speed", "set-smooth", "set-blend", "set-accel",
    "set-z-offset", "rotate", "mirror",
}

# Commands a button click runs immediately (no arguments needed).
RUN_NOW_OPS = {"status", "board", "list", "positions", "waypoints", "pos-list",
               "routines", "io", "help", "home", "handshake", "reconnect"}

PEN_DOWN_TOL_M = 0.003
MAX_TRAIL_POINTS = 30000


# ---------------------------------------------------------------------------
# Console plumbing
# ---------------------------------------------------------------------------

class QueueWriter:
    """File-like object that forwards writes into a queue for the console widget."""

    def __init__(self, q: "queue.Queue[str]") -> None:
        self.q = q

    def write(self, s: str) -> int:
        if s:
            self.q.put(s)
        return len(s)

    def flush(self) -> None:
        pass


# ---------------------------------------------------------------------------
# Arm view
# ---------------------------------------------------------------------------

class ArmView:
    """Canvas rendering the arm, board and TCP trail with a simple 3D projection."""

    def __init__(self, parent: tk.Widget, app: "SandGui") -> None:
        self.app = app
        self.canvas = tk.Canvas(parent, bg="#1c262b", highlightthickness=0, width=640, height=560)
        self.az = math.radians(-60.0)
        self.el = math.radians(28.0)
        self.scale = 620.0   # pixels per meter, adjusted on resize
        self.canvas.bind("<Configure>", lambda _e: self.draw())

    def project(self, p):
        x, y, z = p
        ca, sa = math.cos(self.az), math.sin(self.az)
        ce, se = math.cos(self.el), math.sin(self.el)
        xr = x * ca - y * sa
        yr = x * sa + y * ca
        ze = yr * se + z * ce
        w = self.canvas.winfo_width() or 640
        h = self.canvas.winfo_height() or 560
        cx, cy = w / 2, h * 0.62
        s = min(w, h) / 1.15
        return (cx + xr * s, cy - ze * s)

    def draw(self) -> None:
        c = self.canvas
        c.delete("all")
        app = self.app
        cfg = app.cfg
        robot = app.robot

        # Board rectangle from calibrated corners (BL/TR, z from corner plane)
        bl = cfg["corners"]["bl"]
        tr = cfg["corners"]["tr"]
        z_board = (bl[2] + tr[2]) / 2.0
        rect = [
            (bl[0], bl[1], z_board),
            (tr[0], bl[1], z_board),
            (tr[0], tr[1], z_board),
            (bl[0], tr[1], z_board),
        ]
        pts = [self.project(p) for p in rect]
        c.create_polygon(*[v for p in pts for v in p], outline="#8f6b3d", fill="#c8a165", width=2)
        mg = cfg.get("margin_m", 0.0)
        if mg > 0:
            mrect = [
                (bl[0] + mg, bl[1] + mg, z_board),
                (tr[0] - mg, bl[1] + mg, z_board),
                (tr[0] - mg, tr[1] - mg, z_board),
                (bl[0] + mg, tr[1] - mg, z_board),
            ]
            mpts = [self.project(p) for p in mrect]
            c.create_polygon(*[v for p in mpts for v in p], outline="#a98a5f", width=1, dash=(3, 3))

        # Pattern preview overlay (pen-down polylines, dashed blue)
        for path in getattr(app, "preview_paths", []):
            flat = []
            for p in path:
                flat.extend(self.project((p[0], p[1], p[2])))
            if len(flat) >= 4:
                c.create_line(*flat, fill="#4da3ff", width=2, dash=(5, 3))

        # TCP trail (pen down)
        # TCP trail (pen down), strokes split at None markers
        trail = app.trail
        seg: list = []
        for p in list(trail) + [None]:
            if p is None:
                if len(seg) >= 2:
                    flat = []
                    for sp in seg:
                        flat.extend(self.project((sp[0], sp[1], sp[2])))
                    c.create_line(*flat, fill="#2e4a34", width=3)
                seg = []
            else:
                seg.append(p)

        # Saved waypoints
        for name, pose in (cfg.get("positions") or {}).items():
            x, y = self.project((pose[0], pose[1], pose[2]))
            c.create_oval(x - 3, y - 3, x + 3, y + 3, fill="#4da3ff", outline="")
            c.create_text(x + 6, y - 6, text=name, fill="#9ec9f0", anchor="w", font=("TkDefaultFont", 8))

        # Home marker
        hp = cfg.get("home_pose")
        if hp:
            x, y = self.project((hp[0], hp[1], hp[2]))
            c.create_text(x, y, text="H", fill="#ffd166", font=("TkDefaultFont", 11, "bold"))

        # Arm links from forward kinematics on the reported joints
        with robot.lock:
            q = list(robot.q_actual)
            tcp = list(robot.tcp_actual)
        if len(q) == 6:
            joints = kin.fk_all(q)
            jpts = [(t[0][3], t[1][3], t[2][3]) for t in joints]
            scr = [self.project(p) for p in jpts]
            for i in range(len(scr) - 1):
                c.create_line(*scr[i], *scr[i + 1], fill="#e0e6ea", width=4)
            for i, (x, y) in enumerate(scr):
                r = 7 if i == 0 else 5
                c.create_oval(x - r, y - r, x + r, y + r, fill="#7fb3d5", outline="#28373f", width=2)

        # TCP marker + drop line to the board plane
        tx, ty = self.project((tcp[0], tcp[1], tcp[2]))
        bx, by = self.project((tcp[0], tcp[1], z_board))
        c.create_line(tx, ty, bx, by, fill="#ef8354", dash=(2, 3))
        pen_down = tcp[2] <= (app.draw_z() + PEN_DOWN_TOL_M)
        col = "#ef8354" if pen_down else "#f6bd60"
        c.create_line(tx - 6, ty, tx + 6, ty, fill=col, width=3)
        c.create_line(tx, ty - 6, tx, ty + 6, fill=col, width=3)
        c.create_text(tx + 10, ty + 10, text="TCP", fill=col, anchor="w", font=("TkDefaultFont", 8))

        c.create_text(10, 8, anchor="nw", fill="#93a7b0", font=("TkDefaultFont", 9),
                      text="UR5e live view (az drag: <, >)")


# ---------------------------------------------------------------------------
# Main application
# ---------------------------------------------------------------------------

class SandGui:
    def __init__(self, root: tk.Tk, robot, cfg: dict, sim_mode: bool) -> None:
        self.root = root
        self.robot = robot
        self.cfg = cfg
        self.sim_mode = sim_mode
        self.trail: list = []
        self.preview_paths: list = []  # pen-down polylines for the pattern preview overlay
        self._pen_was_down = False
        self.cmd_queue: "queue.Queue[str]" = queue.Queue()
        self.out_queue: "queue.Queue[str]" = queue.Queue()
        self.history: list = []
        self.hist_idx = 0
        self.busy = threading.Event()
        self.stop_flag = threading.Event()
        self._running_routine = None  # name of the routine currently running

        root.title("Zen Bot - UR5e Sand Art" + (" (SIM)" if sim_mode else ""))
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        main = ttk.Panedwindow(root, orient=tk.HORIZONTAL)
        main.pack(fill=tk.BOTH, expand=True)

        left = ttk.Frame(main)
        right = ttk.Frame(main, width=420)
        main.add(left, weight=3)
        main.add(right, weight=2)

        # Prefer the solid 3D sim view (pybullet + official UR5e meshes);
        # fall back to the built-in wireframe if pybullet/assets are missing.
        self.view3d_active = False
        self.view = None
        if sim_mode:
            try:
                from sand_view3d import SimView3D
                self.view = SimView3D(self)
                self.view3d_active = True
            except Exception as exc:
                print(f"3D sim view unavailable ({exc}); using built-in wireframe view")
        if self.view is None:
            self.view = ArmView(left, self)
            self.view.canvas.pack(fill=tk.BOTH, expand=True)
        view_bar = ttk.Frame(left)
        view_bar.pack(fill=tk.X)
        if self.view3d_active:
            ttk.Label(view_bar, text="3D view: separate window (drag = orbit, wheel = zoom)",
                      foreground="#666666").pack(side=tk.LEFT)
        else:
            ttk.Button(view_bar, text="<", width=3, command=lambda: self.rotate_view(-8)).pack(side=tk.LEFT)
            ttk.Button(view_bar, text=">", width=3, command=lambda: self.rotate_view(8)).pack(side=tk.LEFT)
        ttk.Button(view_bar, text="Clear trail", command=self.clear_trail).pack(side=tk.LEFT, padx=6)
        ttk.Button(view_bar, text="STOP", command=self.emergency_stop).pack(side=tk.RIGHT)

        self.nb = ttk.Notebook(right)
        self.nb.pack(fill=tk.BOTH, expand=True)
        self._build_commands_tab()
        self._build_blocks_tab()
        self._build_jog_tab()

        # keyboard jogging: arrows = X/Y, PgUp/PgDn = Z (ignored while typing)
        self._jog_keys = {"Left": (0, -1), "Right": (0, 1), "Up": (1, 1), "Down": (1, -1),
                          "Prior": (2, 1), "Next": (2, -1)}
        self._jog_stop_after = None
        root.bind("<KeyPress>", self._key_jog_press)
        root.bind("<KeyRelease>", self._key_jog_release)

        bottom = ttk.Frame(root)
        bottom.pack(fill=tk.BOTH, expand=False)
        self.status_var = tk.StringVar(value="starting...")
        ttk.Label(bottom, textvariable=self.status_var, anchor="w",
                  font=("TkFixedFont", 9)).pack(fill=tk.X, padx=4)
        self.console = tk.Text(bottom, height=11, bg="#10181c", fg="#cfe3ec",
                               insertbackground="#cfe3ec", font=("TkFixedFont", 9),
                               state=tk.DISABLED, wrap=tk.WORD)
        self.console.pack(fill=tk.BOTH, expand=True, padx=4, pady=(2, 0))
        entry_bar = ttk.Frame(bottom)
        entry_bar.pack(fill=tk.X, padx=4, pady=4)
        ttk.Label(entry_bar, text="sand>").pack(side=tk.LEFT)
        self.entry = ttk.Entry(entry_bar)
        self.entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=4)
        self.entry.bind("<Return>", lambda _e: self.submit_entry())
        self.entry.bind("<Up>", lambda _e: self.hist_move(-1))
        self.entry.bind("<Down>", lambda _e: self.hist_move(1))
        ttk.Button(entry_bar, text="Run", command=self.submit_entry).pack(side=tk.LEFT)

        sys.stdout = QueueWriter(self.out_queue)
        sys.stderr = QueueWriter(self.out_queue)

        self.worker = threading.Thread(target=self._worker_loop, daemon=True)
        self.worker.start()
        print("Zen Bot GUI ready. Type commands below or click buttons; 'help' lists everything.")
        if sim_mode:
            print("Backend: SIMULATOR (no robot needed). DI toggles are in the Jog & IO tab.")
        else:
            print(f"Backend: REAL robot at {robot.ip} - the arm view mirrors its live joints.")

        sand_art.ROUTINE_STEP_CB = self._routine_step_cb
        self.root.after(40, self._ui_tick)

    # -- pattern preview overlay -------------------------------------------

    def preview_pattern(self) -> None:
        """Console preview plus a path overlay of the pattern on the board view."""
        pat = self.pattern_var.get().strip()
        if not pat:
            return
        res = sand_art.cmd_preview(self.cfg, pat)
        if res:
            self.set_preview(res[2])

    def draw_pattern(self) -> None:
        self.preview_paths = []
        self.enqueue_command(f"draw {self.pattern_var.get()}")

    def set_preview(self, wps) -> None:
        """Split waypoints into pen-down polylines for the view overlay."""
        paths = []
        cur: list = []
        z_thresh = self.draw_z() + PEN_DOWN_TOL_M
        for wp in wps or []:
            if wp[2] <= z_thresh:
                cur.append((wp[0], wp[1], wp[2]))
            else:
                if len(cur) >= 2:
                    paths.append(cur)
                cur = []
        if len(cur) >= 2:
            paths.append(cur)
        self.preview_paths = paths
        if isinstance(self.view, ArmView):
            self.view.draw()

    def rotate_view(self, deg: float) -> None:
        if isinstance(self.view, ArmView):
            self.view.az += math.radians(deg)
            self.view.draw()

    def clear_trail(self) -> None:
        self.trail.clear()
        self.preview_paths = []
        if isinstance(self.view, ArmView):
            self.view.draw()

    def draw_z(self) -> float:
        cfg = self.cfg
        if cfg.get("z_fixed") is not None:
            return float(cfg["z_fixed"]) + float(cfg.get("z_offset_m", 0.0))
        bl = cfg["corners"]["bl"]
        tr = cfg["corners"]["tr"]
        return (bl[2] + tr[2]) / 2.0 + float(cfg.get("z_offset_m", 0.0))

    # -- command execution ----------------------------------------------------

    def submit_entry(self) -> None:
        raw = self.entry.get().strip()
        if not raw:
            return
        self.entry.delete(0, tk.END)
        self.history.append(raw)
        self.hist_idx = len(self.history)
        self.enqueue_command(raw)

    def hist_move(self, d: int) -> None:
        if not self.history:
            return
        self.hist_idx = max(0, min(len(self.history), self.hist_idx + d))
        self.entry.delete(0, tk.END)
        if self.hist_idx < len(self.history):
            self.entry.insert(0, self.history[self.hist_idx])

    def enqueue_command(self, raw: str) -> None:
        print(f"\nsand> {raw}")
        self.cmd_queue.put(raw)

    def emergency_stop(self) -> None:
        while not self.cmd_queue.empty():
            try:
                self.cmd_queue.get_nowait()
            except queue.Empty:
                break
        self.robot.send_stop()
        print("[!] STOP sent - motion queue cleared.")

    def _worker_loop(self) -> None:
        while True:
            raw = self.cmd_queue.get()
            if raw is None:
                return
            self.busy.set()
            try:
                self._route_command(raw)
            except Exception as exc:  # keep the worker alive on command errors
                print(f"[!] Error running '{raw}': {exc}")
            finally:
                self.busy.clear()
                self.root.after(0, self._clear_run_highlight)

    def _route_command(self, raw: str) -> None:
        try:
            parts = shlex.split(raw)
        except ValueError as exc:
            print(f"Parse error: {exc}")
            return
        if not parts:
            return
        op = parts[0].lower()
        if op in ("quit", "exit", "q"):
            self.root.after(0, self.on_close)
            return
        if op in TERMINAL_ONLY_OPS:
            print(f"'{op}' is terminal-only (it uses curses/stdin). Use the Jog & IO tab here,")
            print("or run sand_art.py in a terminal for the interactive version.")
            return
        if op == "routine" and len(parts) >= 2 and parts[1].lower() in ("new", "edit", "create"):
            print("'routine new/edit' is the terminal builder. Use the Blocks tab here instead.")
            return
        if op == "run" or (op == "routine" and len(parts) >= 2 and parts[1].lower() == "run"):
            name = parts[1] if op == "run" else (parts[2] if len(parts) >= 3 else "")
            loops = parts[2] if op == "run" and len(parts) >= 3 else (parts[3] if op == "routine" and len(parts) >= 4 else "1")
            if not name:
                print("Usage: run <name> [N|loop]")
                return
            self._running_routine = name
            sand_art.cmd_routine_run(self.robot, self.cfg, name, loops_arg=loops, skip_confirm=True)
            return
        if op in STEP_OPS:
            sand_art.execute_step(self.robot, self.cfg, raw, auto_confirm=True)
            return
        sand_art.dispatch_command(self.robot, self.cfg, raw, auto_confirm=True)

    # -- block-run highlighting --------------------------------------------

    def _routine_step_cb(self, line_idx) -> None:
        # called from the worker thread; marshal to the UI thread
        self.root.after(0, lambda: self._highlight_step(line_idx))

    def _highlight_step(self, line_idx) -> None:
        if not self._running_routine or self._running_routine != self.block_routine_name.get():
            return
        self._reset_step_highlight()
        if isinstance(line_idx, int) and 1 <= line_idx <= self.steps_list.size():
            self.steps_list.itemconfigure(line_idx - 1, background="#4a5d23", foreground="#ffffff")
            self.steps_list.see(line_idx - 1)

    def _reset_step_highlight(self) -> None:
        for i in range(self.steps_list.size()):
            self.steps_list.itemconfigure(i, background="#14202a", foreground="#d8ecf5")

    def _clear_run_highlight(self) -> None:
        self._running_routine = None
        self._reset_step_highlight()

    # -- UI tick --------------------------------------------------------------

    def _ui_tick(self) -> None:
        # flush console output (handling \r so progress bars rewrite one line)
        chunks = []
        while True:
            try:
                chunks.append(self.out_queue.get_nowait())
            except queue.Empty:
                break
        if chunks:
            self.console.configure(state=tk.NORMAL)
            text = "".join(chunks)
            pieces = text.split("\r")
            for n, piece in enumerate(pieces):
                if n > 0:
                    # carriage return: erase back to the start of the current line
                    line_start = self.console.index("end-1c linestart")
                    self.console.delete(line_start, "end-1c")
                self.console.insert(tk.END, piece)
            self.console.see(tk.END)
            # keep the console bounded
            if int(self.console.index("end-1c").split(".")[0]) > 2000:
                self.console.delete("1.0", "500.0")
            self.console.configure(state=tk.DISABLED)

        # trail sampling (None markers separate strokes across pen lifts)
        with self.robot.lock:
            tcp = list(self.robot.tcp_actual)
        pen_down = tcp[2] <= self.draw_z() + PEN_DOWN_TOL_M and self.busy.is_set()
        if pen_down:
            if self.trail and not self._pen_was_down and self.trail[-1] is not None:
                self.trail.append(None)  # pen lifted since the last point: new stroke
            if self.trail and self.trail[-1] is None:
                self.trail.append(tuple(tcp[:3]))
            elif not self.trail or math.dist(self.trail[-1][:2], tcp[:2]) > 0.0004:
                self.trail.append(tuple(tcp[:3]))
            if len(self.trail) > MAX_TRAIL_POINTS:
                self.trail = self.trail[-MAX_TRAIL_POINTS // 2:]
        self._pen_was_down = pen_down

        self._update_status(tcp)
        if self.view is not None:
            try:
                self.view.draw()
            except Exception as exc:
                print(f"3D view stopped ({exc}); the control panel keeps working")
                self.view = None
        self._update_do_lights()
        self.root.after(66, self._ui_tick)

    def _update_status(self, tcp) -> None:
        with self.robot.lock:
            rem = self.robot.remaining_wps
            di = self.robot.di_bits
            do = self.robot.do_bits
            mot = self.robot.motion_connected
        di_s = "".join(str((di >> i) & 1) for i in range(8))
        do_s = "".join(str((do >> i) & 1) for i in range(8))
        run = "RUN" if self.busy.is_set() else "idle"
        backend = "SIM" if self.sim_mode else self.robot.ip
        self.status_var.set(
            f"{backend} | TCP X{tcp[0]*1000:+.0f} Y{tcp[1]*1000:+.0f} Z{tcp[2]*1000:+.0f} mm | "
            f"queue {rem} | {run} | DI {di_s} DO {do_s} | motion {'OK' if mot else 'NO'}"
        )

    # -- Commands tab ----------------------------------------------------------

    def _build_commands_tab(self) -> None:
        tab = ttk.Frame(self.nb)
        self.nb.add(tab, text="Commands")
        canvas = tk.Canvas(tab, highlightthickness=0)
        vsb = ttk.Scrollbar(tab, orient=tk.VERTICAL, command=canvas.yview)
        inner = ttk.Frame(canvas)
        inner.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=inner, anchor="nw")
        canvas.configure(yscrollcommand=vsb.set)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        vsb.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.bind_all("<MouseWheel>", lambda e: canvas.yview_scroll(int(-e.delta / 120), "units"))

        # Pattern quick-pick
        pf = ttk.LabelFrame(inner, text="Patterns")
        pf.pack(fill=tk.X, padx=4, pady=4)
        self.pattern_var = tk.StringVar()
        names = sorted(sp.PATTERNS.keys())
        self.pattern_var.set(names[0] if names else "")
        ttk.Combobox(pf, textvariable=self.pattern_var, values=names + ["text:<msg>"],
                     state="normal", width=24).pack(side=tk.LEFT, padx=4, pady=4)
        ttk.Button(pf, text="Preview", command=self.preview_pattern).pack(side=tk.LEFT, padx=2)
        ttk.Button(pf, text="Draw", command=self.draw_pattern).pack(side=tk.LEFT, padx=2)

        for section, rows in sand_art.COMMAND_SECTIONS:
            sf = ttk.LabelFrame(inner, text=section)
            sf.pack(fill=tk.X, padx=4, pady=3)
            for sig, extra, desc in rows:
                cmd_name = sig.split()[0]
                if cmd_name in ("quit",):
                    continue
                b = ttk.Button(sf, text=sig, width=30,
                               command=lambda s=sig, d=desc: self.command_button(s, d))
                b.pack(anchor="w", padx=4, pady=1)

    def command_button(self, sig: str, desc: str) -> None:
        op = sig.split()[0]
        if op in ("stop",):
            self.emergency_stop()
            return
        if op in TERMINAL_ONLY_OPS or sig.startswith("routine new") or sig.startswith("routine edit"):
            print(f"'{sig}' is terminal-only in the CLI. Here: jog pad is in Jog & IO,")
            print("routines are built in the Blocks tab, calibration via 'set-z <mm>' / config file.")
            return
        if "<" in sig or sig.endswith(" [text]"):
            # needs arguments: put the template in the entry for completion
            template = sig.split(" [")[0].split(" <")[0] + " "
            self.entry.delete(0, tk.END)
            self.entry.insert(0, template)
            self.entry.focus_set()
            self.entry.icursor(tk.END)
            print(f"# {desc}  (complete the command and press Enter)")
            return
        if op in RUN_NOW_OPS or sig in ("help [filter]",):
            if sig == "help [filter]":
                self.enqueue_command("help")
            else:
                self.enqueue_command(sig.split(" [")[0])
            return
        # default: template into entry
        self.entry.delete(0, tk.END)
        self.entry.insert(0, sig + " ")
        self.entry.focus_set()
        self.entry.icursor(tk.END)

    # -- Jog & IO tab -----------------------------------------------------------

    def _build_jog_tab(self) -> None:
        tab = ttk.Frame(self.nb)
        self.nb.add(tab, text="Jog & IO")

        jf = ttk.LabelFrame(tab, text="Jog (hold to move)")
        jf.pack(fill=tk.X, padx=6, pady=6)
        ttk.Label(jf, text="speed mm/s:").grid(row=0, column=0, padx=4, pady=4)
        self.jog_speed = tk.StringVar(value="15")
        ttk.Spinbox(jf, from_=2, to=100, textvariable=self.jog_speed, width=5).grid(row=0, column=1, pady=4)
        pad = [("X+", 0, 1, 0), ("X-", 0, -1, 0), ("Y+", 1, 1, 0), ("Y-", 1, -1, 0),
               ("Z+", 2, 1, 0), ("Z-", 2, -1, 0)]
        positions = {"X+": (1, 2), "X-": (1, 0), "Y+": (1, 1), "Y-": (2, 1),
                     "Z+": (2, 2), "Z-": (2, 0)}
        for label, axis, sign, _ in pad:
            r, cidx = positions[label]
            b = ttk.Button(jf, text=label, width=5)
            b.grid(row=r, column=cidx, padx=3, pady=3)
            b.bind("<ButtonPress>", lambda _e, a=axis, s=sign: self.jog_start(a, s))
            b.bind("<ButtonRelease>", lambda _e: self.jog_stop())
        ttk.Label(jf, text="or arrow keys (X/Y) and PgUp/PgDn (Z) while not typing",
                  foreground="#666666").grid(row=3, column=0, columnspan=3, pady=(2, 4))

        io_f = ttk.LabelFrame(tab, text="Digital inputs (sim only) - drive wait-signal / handshake")
        io_f.pack(fill=tk.X, padx=6, pady=6)
        self.di_vars = []
        for i in range(8):
            v = tk.IntVar(value=0)
            cb = ttk.Checkbutton(io_f, text=f"DI{i}", variable=v,
                                 command=lambda idx=i, var=v: self.set_di(idx, var.get()))
            cb.grid(row=i // 4, column=i % 4, padx=4, pady=2, sticky="w")
            self.di_vars.append(v)
        if not self.sim_mode:
            for child in io_f.winfo_children():
                child.configure(state=tk.DISABLED)

        do_f = ttk.LabelFrame(tab, text="Digital outputs (live)")
        do_f.pack(fill=tk.X, padx=6, pady=6)
        self.do_labels = []
        for i in range(8):
            lbl = tk.Label(do_f, text=f"DO{i}", width=5, relief=tk.SUNKEN, bg="#3a3a3a", fg="#dddddd")
            lbl.grid(row=i // 4, column=i % 4, padx=4, pady=2)
            self.do_labels.append(lbl)

    def jog_start(self, axis: int, sign: int) -> None:
        try:
            v = max(2.0, float(self.jog_speed.get())) / 1000.0
        except ValueError:
            v = 0.015
        vel = [0.0] * 6
        vel[axis] = sign * v
        self.robot.send_speedl(tuple(vel))

    def jog_stop(self) -> None:
        self.robot.send_idle()

    _TEXT_WIDGETS = (tk.Entry, tk.Text, tk.Listbox, ttk.Entry, ttk.Spinbox, ttk.Combobox)

    def _key_jog_press(self, event) -> None:
        if event.keysym not in self._jog_keys or isinstance(event.widget, self._TEXT_WIDGETS):
            return
        if self._jog_stop_after is not None:
            # key auto-repeat while already jogging: cancel the pending stop
            self.root.after_cancel(self._jog_stop_after)
            self._jog_stop_after = None
            return
        axis, sign = self._jog_keys[event.keysym]
        self.jog_start(axis, sign)

    def _key_jog_release(self, event) -> None:
        if event.keysym not in self._jog_keys:
            return
        # debounce: X11 sends release+press pairs on auto-repeat, so stop
        # only if no matching press arrives shortly
        if self._jog_stop_after is not None:
            self.root.after_cancel(self._jog_stop_after)
        self._jog_stop_after = self.root.after(120, self._jog_release_done)

    def _jog_release_done(self) -> None:
        self._jog_stop_after = None
        self.jog_stop()

    def set_di(self, idx: int, val: int) -> None:
        if hasattr(self.robot, "set_digital_in"):
            self.robot.set_digital_in(idx, bool(val))

    def _update_do_lights(self) -> None:
        if not hasattr(self, "do_labels"):
            return
        with self.robot.lock:
            do = self.robot.do_bits
        for i, lbl in enumerate(self.do_labels):
            on = (do >> i) & 1
            lbl.configure(bg="#2e8b57" if on else "#3a3a3a")

    # -- Blocks tab -------------------------------------------------------------

    def _build_blocks_tab(self) -> None:
        tab = ttk.Frame(self.nb)
        self.nb.add(tab, text="Blocks")
        self.block_steps: list = []
        self.block_routine_name = tk.StringVar(value="")
        self.block_dirty = False

        top = ttk.Frame(tab)
        top.pack(fill=tk.X, padx=4, pady=4)
        ttk.Label(top, text="Routine:").pack(side=tk.LEFT)
        self.routine_pick = ttk.Combobox(top, textvariable=self.block_routine_name,
                                         values=[n for n, _ in sand_art.list_routines()], width=18)
        self.routine_pick.pack(side=tk.LEFT, padx=4)
        ttk.Button(top, text="Open", command=self.blocks_open).pack(side=tk.LEFT)
        ttk.Button(top, text="New", command=self.blocks_new).pack(side=tk.LEFT, padx=(2, 8))
        ttk.Button(top, text="Save", command=self.blocks_save).pack(side=tk.LEFT)
        ttk.Button(top, text="Delete", command=self.blocks_delete).pack(side=tk.LEFT, padx=2)
        ttk.Button(top, text="Run", command=self.blocks_run).pack(side=tk.RIGHT)
        ttk.Button(top, text="Run x3", command=lambda: self.blocks_run(loops="3")).pack(side=tk.RIGHT, padx=2)

        mid = ttk.Panedwindow(tab, orient=tk.HORIZONTAL)
        mid.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        steps_frame = ttk.Frame(mid)
        palette_frame = ttk.Frame(mid)
        mid.add(steps_frame, weight=3)
        mid.add(palette_frame, weight=2)

        self.steps_list = tk.Listbox(steps_frame, font=("TkFixedFont", 9), activestyle="dotbox",
                                     bg="#14202a", fg="#d8ecf5", selectbackground="#2d4a5f")
        self.steps_list.pack(fill=tk.BOTH, expand=True)
        self.steps_list.bind("<Double-Button-1>", lambda _e: self.blocks_edit_step())

        sbtn = ttk.Frame(steps_frame)
        sbtn.pack(fill=tk.X)
        for text, cmd in [("Up", lambda: self.blocks_move_step(-1)),
                          ("Down", lambda: self.blocks_move_step(1)),
                          ("Edit", self.blocks_edit_step),
                          ("Del", self.blocks_delete_step)]:
            ttk.Button(sbtn, text=text, width=6, command=cmd).pack(side=tk.LEFT, padx=1, pady=2)

        palette = [
            ("Draw", [
                ("Draw pattern", self.pb_draw),
                ("Write text", self.pb_write),
                ("Preview pattern", self.pb_preview),
            ]),
            ("Motion", [
                ("Home", lambda: self.pb_add("home")),
                ("Goto corner/center", self.pb_goto),
                ("Move to waypoint", self.pb_move),
            ]),
            ("IO & timing", [
                ("Send signal", self.pb_send),
                ("Wait signal", self.pb_wait_signal),
                ("Handshake", lambda: self.pb_add("handshake")),
                ("Wait seconds", self.pb_wait),
            ]),
            ("Control", [
                ("Repeat N ...", self.pb_repeat),
                ("Loop forever ...", lambda: self.pb_add("loop")),
                ("End block", lambda: self.pb_add("end")),
                ("Comment", self.pb_comment),
            ]),
        ]
        for section, items in palette:
            sf = ttk.LabelFrame(palette_frame, text=section)
            sf.pack(fill=tk.X, pady=2)
            for label, fn in items:
                ttk.Button(sf, text=label, width=18, command=fn).pack(anchor="w", padx=2, pady=1)

    # block palette actions
    def pb_add(self, step: str) -> None:
        self.block_steps.append(step)
        self.block_dirty = True
        self.refresh_steps()

    def pb_draw(self) -> None:
        names = sorted(sp.PATTERNS.keys())
        pat = simpledialog.askstring("Draw pattern", f"Pattern name {names}, 'text:<msg>', or a saved routine:",
                                     parent=self.root)
        if pat:
            self.pb_add(f"draw {pat.strip()}")

    def pb_preview(self) -> None:
        pat = simpledialog.askstring("Preview pattern", "Pattern to preview:", parent=self.root)
        if pat:
            self.pb_add(f"preview {pat.strip()}")

    def pb_write(self) -> None:
        txt = simpledialog.askstring("Write text", "Cursive text (use \\n for a new line):", parent=self.root)
        if txt:
            self.pb_add(f"write {txt}")

    def pb_goto(self) -> None:
        t = simpledialog.askstring("Goto", "Target: bl | br | tr | tl | center", parent=self.root, initialvalue="center")
        if t and t.strip().lower() in ("bl", "br", "tr", "tl", "center"):
            self.pb_add(f"goto {t.strip().lower()}")
        elif t:
            messagebox.showerror("Goto", "Target must be bl, br, tr, tl or center.", parent=self.root)

    def pb_move(self) -> None:
        names = list((self.cfg.get("positions") or {}).keys())
        t = simpledialog.askstring("Move to waypoint", f"Waypoint name {names or '(none saved yet)'}:",
                                   parent=self.root)
        if t and t.strip():
            self.pb_add(f"move {t.strip()}")

    def pb_send(self) -> None:
        t = simpledialog.askstring("Send signal", "pin [pulse ms|high|low]  (e.g. '3 pulse 500'):",
                                   parent=self.root, initialvalue="3 pulse 500")
        if t and t.strip():
            self.pb_add(f"send-signal {t.strip()}")

    def pb_wait_signal(self) -> None:
        t = simpledialog.askstring("Wait signal", "pin [high|low|rising|falling] [timeout s]:",
                                   parent=self.root, initialvalue="3 high")
        if t and t.strip():
            self.pb_add(f"wait-signal {t.strip()}")

    def pb_wait(self) -> None:
        t = simpledialog.askstring("Wait", "Seconds:", parent=self.root, initialvalue="2")
        if t:
            try:
                float(t)
                self.pb_add(f"wait {t.strip()}")
            except ValueError:
                messagebox.showerror("Wait", "Seconds must be a number.", parent=self.root)

    def pb_repeat(self) -> None:
        t = simpledialog.askstring("Repeat", "How many times? (add steps, then 'End block')",
                                   parent=self.root, initialvalue="3")
        if t:
            try:
                n = int(t)
                if n < 1:
                    raise ValueError
                self.pb_add(f"repeat {n}")
            except ValueError:
                messagebox.showerror("Repeat", "Count must be a positive whole number.", parent=self.root)

    def pb_comment(self) -> None:
        t = simpledialog.askstring("Comment", "Note to keep in the routine:", parent=self.root)
        if t:
            self.pb_add(f"# {t.strip()}")

    # steps list management
    def refresh_steps(self) -> None:
        self.steps_list.delete(0, tk.END)
        indent = 0
        for idx, st in enumerate(self.block_steps, 1):
            s = st.strip()
            low = s.lower()
            tokens = low.split()
            first = tokens[0] if tokens else ""
            if first in ("end", "endloop", "endrepeat"):
                indent = max(0, indent - 1)
            self.steps_list.insert(tk.END, f"{idx:2d}. {'  ' * indent}{st}")
            if first in ("loop", "repeat", "for", "while") and len(tokens) <= 2:
                indent += 1
        title = self.block_routine_name.get() or "(unsaved)"
        if self.block_dirty:
            title += " *"
        self.nb.tab(1, text=f"Blocks - {title}")

    def selected_step_idx(self):
        sel = self.steps_list.curselection()
        return sel[0] if sel else None

    def blocks_move_step(self, d: int) -> None:
        i = self.selected_step_idx()
        if i is None:
            return
        j = i + d
        if 0 <= j < len(self.block_steps):
            self.block_steps[i], self.block_steps[j] = self.block_steps[j], self.block_steps[i]
            self.block_dirty = True
            self.refresh_steps()
            self.steps_list.selection_set(j)

    def blocks_edit_step(self) -> None:
        i = self.selected_step_idx()
        if i is None:
            return
        cur = self.block_steps[i]
        new = simpledialog.askstring("Edit step", "Step text:", parent=self.root, initialvalue=cur)
        if new and new.strip():
            self.block_steps[i] = new.strip()
            self.block_dirty = True
            self.refresh_steps()

    def blocks_delete_step(self) -> None:
        i = self.selected_step_idx()
        if i is not None:
            del self.block_steps[i]
            self.block_dirty = True
            self.refresh_steps()

    def blocks_new(self) -> None:
        name = simpledialog.askstring("New routine", "Routine name (letters, digits, - _):", parent=self.root)
        if not name:
            return
        clean = sand_art._sanitize_routine_name(name)
        if not clean:
            messagebox.showerror("New routine", "Invalid name.", parent=self.root)
            return
        self.block_routine_name.set(clean)
        self.block_steps = []
        self.block_dirty = False
        self.refresh_steps()

    def blocks_open(self) -> None:
        name = self.block_routine_name.get()
        if not name:
            return
        try:
            self.block_steps = sand_art.load_routine(name)
        except FileNotFoundError:
            messagebox.showerror("Open routine", f"Routine '{name}' not found.", parent=self.root)
            return
        self.block_dirty = False
        self.refresh_steps()

    def blocks_delete(self) -> None:
        name = self.block_routine_name.get()
        if name and messagebox.askyesno("Delete routine", f"Delete routine '{name}'?", parent=self.root):
            try:
                import os
                os.remove(sand_art.routine_path(name))
            except FileNotFoundError:
                pass
            self.block_steps = []
            self.block_dirty = False
            self.refresh_routine_list()
            self.refresh_steps()

    def blocks_save(self) -> bool:
        name = self.block_routine_name.get()
        if not name:
            self.blocks_new()
            name = self.block_routine_name.get()
            if not name:
                return False
        try:
            sand_art.compile_routine_tree(self.block_steps)
        except ValueError as exc:
            messagebox.showerror("Save routine", f"Loop syntax problem:\n{exc}", parent=self.root)
            return False
        sand_art.save_routine(name, self.block_steps)
        self.block_dirty = False
        self.refresh_routine_list()
        self.refresh_steps()
        print(f"Routine '{name}' saved ({len(self.block_steps)} steps).")
        return True

    def refresh_routine_list(self) -> None:
        self.routine_pick.configure(values=[n for n, _ in sand_art.list_routines()])

    def blocks_run(self, loops: str = "1") -> None:
        if self.block_dirty:
            if not self.blocks_save():
                return
        name = self.block_routine_name.get()
        if not name:
            messagebox.showinfo("Run routine", "Save the routine first.", parent=self.root)
            return
        self.enqueue_command(f"run {name} {loops}")

    # -- shutdown -----------------------------------------------------------------

    def on_close(self) -> None:
        try:
            self.robot.stop()
        except Exception:
            pass
        try:
            if self.view is not None and hasattr(self.view, "close"):
                self.view.close()
        except Exception:
            pass
        self.root.destroy()


def main() -> int:
    parser = argparse.ArgumentParser(description="Zen Bot GUI - UR5e sand art simulator and controller")
    parser.add_argument("--ip", default=None, help="UR5e IPv4 address; omit to run on the simulator")
    args = parser.parse_args()

    cfg = sand_art.load_config()
    if args.ip:
        robot = sand_art.SandRobot(args.ip, dry_run=False)
        robot.start()
        sim_mode = False
    else:
        robot = SimRobot()
        robot.start()
        sim_mode = True

    root = tk.Tk()
    root.geometry("1180x760")
    SandGui(root, robot, cfg, sim_mode)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())

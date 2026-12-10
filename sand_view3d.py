"""3D simulation view of the UR5e: solid official Universal Robots meshes in
an interactive window (trimesh + pyglet), mirroring whatever the simulated
robot is doing.

Joint states come from the same SimRobot that executes the command queue, so
the solid model tracks every move, draw, jog and IO step exactly like the
real arm would. The window supports free orbiting (left-drag), zooming
(wheel) and panning (right-drag or arrow keys).

Runtime deps (all pure-python / wheel installs, no compiler needed):
    pip install trimesh "pyglet<2" numpy

The URDF and meshes live in assets/ur5e (see assets/ur5e/README.md for
provenance and license). Link poses are computed straight from the URDF
joint chain with the controller-frame correction verified against the DH
kinematics in ur5e_kinematics.py - no ROS or physics engine involved.

Set ZENBOT_VIEW_HEADLESS=1 to hide the window (used by the smoke tests,
which render frames offscreen and save them as images).
"""

import math
import os
import time
import xml.etree.ElementTree as ET

try:
    import numpy as np
    import pyglet
    import trimesh
    from trimesh.viewer.windowed import SceneViewer
except ImportError as exc:  # pragma: no cover - exercised only when dep missing
    raise RuntimeError(
        "3D view needs: pip install trimesh \"pyglet<2\" numpy"
    ) from exc

_ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "ur5e")
_URDF = os.path.join(_ASSETS, "ur5e.urdf")
_TCP_LINK = "tool0"

_LINK_COLOR = [0.42, 0.43, 0.46, 1.0]
_BOARD_COLOR = [0.78, 0.63, 0.40, 1.0]
_TCP_COLOR = [0.94, 0.51, 0.33, 1.0]
_WP_COLOR = [0.30, 0.64, 1.00, 1.0]
_HOME_COLOR = [1.00, 0.82, 0.40, 1.0]
_TRAIL_COLOR = [0.18, 0.29, 0.20, 1.0]
_PREVIEW_COLOR = [0.30, 0.64, 1.00, 1.0]
_TRAIL_BATCH_S = 0.4
_TRAIL_WIDTH_M = 0.0025


def _trail_ribbon(points, width: float = _TRAIL_WIDTH_M, color=None):
    """Turn a polyline into a flat ribbon mesh (sand grooves read as solid strokes)."""
    pts = np.asarray(points, dtype=float)
    if len(pts) < 2:
        return None
    p1, p2 = pts[:-1], pts[1:]
    d = p2 - p1
    length = np.hypot(d[:, 0], d[:, 1])
    keep = length > 1e-6
    p1, p2, d = p1[keep], p2[keep], d[keep]
    length = length[keep]
    if len(p1) == 0:
        return None
    perp = np.zeros_like(d)
    perp[:, 0] = -d[:, 1] / length
    perp[:, 1] = d[:, 0] / length
    perp *= width / 2.0
    z = 0.0012  # lift just above the sand surface to avoid z-fighting
    v = np.empty((len(p1), 4, 3))
    v[:, 0] = p1 + perp
    v[:, 1] = p1 - perp
    v[:, 2] = p2 + perp
    v[:, 3] = p2 - perp
    v[:, :, 2] += z
    verts = v.reshape(-1, 3)
    idx = np.arange(len(p1)) * 4
    faces = np.stack([np.column_stack([idx, idx + 1, idx + 2]),
                      np.column_stack([idx + 1, idx + 3, idx + 2])], axis=1).reshape(-1, 3)
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    mesh.visual.face_colors = (np.array(color if color is not None else _TRAIL_COLOR) * 255).astype(np.uint8)
    return mesh


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF rpy -> rotation matrix (fixed-axis X-Y-Z, i.e. Rz(y) @ Ry(p) @ Rx(r))."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _axis_rotation(axis, angle: float) -> np.ndarray:
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array([
        [x * x * C + c, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, y * y * C + c, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, z * z * C + c],
    ])


def _transform(rot: np.ndarray, xyz=(0.0, 0.0, 0.0)) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = rot
    m[:3, 3] = xyz
    return m


class _UrdfModel:
    """Minimal URDF parse: joint chain + visual meshes for one arm."""

    def __init__(self, path: str) -> None:
        root = ET.parse(path).getroot()
        # joints: child_link -> (parent_link, origin matrix, axis or None)
        self.joints = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz") or "0 0 0").split()] if o is not None else [0.0] * 3
            rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()] if o is not None else [0.0] * 3
            ax = j.find("axis")
            axis = [float(v) for v in ax.get("xyz").split()] if ax is not None else None
            self.joints[j.find("child").get("link")] = (
                j.find("parent").get("link"), _transform(_rpy_matrix(*rpy), xyz), axis)
        # visuals: link -> (mesh path, visual-origin matrix)
        self.visuals = {}
        for link in root.findall("link"):
            v = link.find("visual")
            mesh = v.find("geometry/mesh") if v is not None else None
            if mesh is None:
                continue
            o = v.find("origin")
            xyz = [float(x) for x in (o.get("xyz") or "0 0 0").split()] if o is not None else [0.0] * 3
            rpy = [float(x) for x in (o.get("rpy") or "0 0 0").split()] if o is not None else [0.0] * 3
            self.visuals[link.get("name")] = (
                os.path.join(_ASSETS, mesh.get("filename")), _transform(_rpy_matrix(*rpy), xyz))

    def link_transforms(self, q) -> dict:
        """World transform of every link for joint angles q (6 revolute joints)."""
        world = {}
        # The URDF base frame is rotated 180 deg about Z relative to the robot
        # controller's base frame (verified numerically against the DH forward
        # kinematics in ur5e_kinematics.py); undo that so the view lives in
        # controller coordinates like everything else.
        world["world"] = _transform(_rpy_matrix(0.0, 0.0, math.pi))
        qi = 0
        changed = True
        while changed:
            changed = False
            for child, (parent, origin, axis) in self.joints.items():
                if child in world or parent not in world:
                    continue
                rot = _axis_rotation(axis, q[qi]) if axis is not None else np.eye(3)
                if axis is not None:
                    qi += 1
                world[child] = world[parent] @ origin @ _transform(rot)
                changed = True
        return world


class SimView3D:
    """Drop-in replacement for the wireframe ArmView, drawing solid meshes."""

    def __init__(self, app) -> None:
        if not os.path.isfile(_URDF):
            raise RuntimeError(f"UR5e model not found at {_URDF}")
        self.app = app
        self.headless = os.environ.get("ZENBOT_VIEW_HEADLESS") == "1"
        self.model = _UrdfModel(_URDF)

        self.scene = trimesh.Scene()
        for link, (mesh_path, vis_origin) in self.model.visuals.items():
            mesh = trimesh.load(mesh_path, force="mesh", process=False)
            mesh.visual.face_colors = (np.array(_LINK_COLOR) * 255).astype(np.uint8)
            self.scene.add_geometry(mesh, node_name=link, geom_name=os.path.basename(mesh_path))
        self._vis_origin = {k: v[1] for k, v in self.model.visuals.items()}

        cfg = app.cfg
        bl, tr = cfg["corners"]["bl"], cfg["corners"]["tr"]
        z_board = (bl[2] + tr[2]) / 2.0
        cx, cy = (bl[0] + tr[0]) / 2.0, (bl[1] + tr[1]) / 2.0
        board = trimesh.creation.box(extents=[abs(tr[0] - bl[0]), abs(tr[1] - bl[1]), 0.01])
        board.apply_translation([cx, cy, z_board - 0.005])
        board.visual.face_colors = (np.array(_BOARD_COLOR) * 255).astype(np.uint8)
        self.scene.add_geometry(board, node_name="board", geom_name="board")

        tcp_marker = trimesh.creation.icosphere(subdivisions=2, radius=0.008)
        tcp_marker.visual.face_colors = (np.array(_TCP_COLOR) * 255).astype(np.uint8)
        self.scene.add_geometry(tcp_marker, node_name="tcp_marker", geom_name="tcp_marker")

        # deterministic default view: in front of the board, looking back at the arm
        self._set_camera(eye=[0.62, -0.85, 0.62], center=[0.15, -0.05, 0.12])
        self.viewer = SceneViewer(self.scene, start_loop=False, visible=not self.headless,
                                  window_size=(1024, 768), caption="zen-bot 3D sim (UR5e)")

        self._trail_pts: list = []
        self._trail_last_build = 0.0
        self._wp_sig = None
        self._preview_sig = None

    def _set_camera(self, eye, center) -> None:
        """Place the camera at eye looking at center, Z-up (OpenGL convention)."""
        f = np.asarray(center, dtype=float) - np.asarray(eye, dtype=float)
        f /= np.linalg.norm(f)
        up = np.array([0.0, 0.0, 1.0])
        if abs(float(np.dot(f, up))) > 0.999:  # straight up/down: pick another up vector
            up = np.array([0.0, -1.0, 0.0])
        s = np.cross(f, up)
        s /= np.linalg.norm(s)
        u = np.cross(s, f)
        m = np.eye(4)
        m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = s, u, -f, eye
        self.scene.camera_transform = m

    # -- main update (called from the GUI tick) ------------------------------

    def draw(self) -> None:
        if self.viewer.has_exit:
            raise RuntimeError("3D window was closed")
        app = self.app
        with app.robot.lock:
            q = list(app.robot.q_actual)
        if len(q) == 6:
            world = self.model.link_transforms(q)
            for link, T in world.items():
                if link in self._vis_origin:
                    self.scene.graph.update(frame_to=link, matrix=T @ self._vis_origin[link])
            if _TCP_LINK in world:
                self.scene.graph.update(frame_to="tcp_marker", matrix=world[_TCP_LINK])

        # Pattern preview overlay, rebuilt when the GUI sets a new path list
        paths = getattr(app, "preview_paths", [])
        sig = id(paths)
        if sig != self._preview_sig:
            self._preview_sig = sig
            try:
                self.scene.delete_geometry("preview")
            except (KeyError, ValueError):
                pass
            ribbons = [r for r in (_trail_ribbon(p, width=0.002, color=_PREVIEW_COLOR) for p in paths) if r is not None]
            if ribbons:
                mesh = ribbons[0] if len(ribbons) == 1 else trimesh.util.concatenate(ribbons)
                self.scene.add_geometry(mesh, node_name="preview_node", geom_name="preview")

        # TCP trail (pen down), rebuilt in batches as it grows
        trail = app.trail
        if len(trail) < len(self._trail_pts):
            self._trail_pts = []
            self._rebuild_trail()
        elif len(trail) > len(self._trail_pts):
            self._trail_pts = list(trail)
            now = time.monotonic()
            if now - self._trail_last_build > _TRAIL_BATCH_S:
                self._rebuild_trail()

        # Saved waypoints + home marker, rebuilt only when they change
        positions = app.cfg.get("positions") or {}
        home = app.cfg.get("home_pose")
        sig = (
            tuple(sorted((k, tuple(round(c, 4) for c in v[:3])) for k, v in positions.items())),
            tuple(round(c, 4) for c in home[:3]) if home else None,
        )
        if sig != self._wp_sig:
            self._rebuild_markers(positions, home)
            self._wp_sig = sig

        # geometry added/removed since the last frame must be pushed to the
        # viewer's GL batch; the event loop that normally does this is not
        # running (we pump the window manually from the GUI tick)
        self.viewer._update_vertex_list()
        self.viewer.dispatch_events()
        self.viewer.on_draw()
        self.viewer.flip()

    def _rebuild_trail(self) -> None:
        try:
            self.scene.delete_geometry("trail")
        except (KeyError, ValueError):
            pass
        if len(self._trail_pts) >= 2:
            # split at None markers (pen lifts) so strokes stay separate
            strokes: list = []
            cur: list = []
            for p in self._trail_pts:
                if p is None:
                    if len(cur) >= 2:
                        strokes.append(cur)
                    cur = []
                else:
                    cur.append(p)
            if len(cur) >= 2:
                strokes.append(cur)
            ribbons = [r for r in (_trail_ribbon(s) for s in strokes) if r is not None]
            if ribbons:
                mesh = ribbons[0] if len(ribbons) == 1 else trimesh.util.concatenate(ribbons)
                self.scene.add_geometry(mesh, node_name="trail_node", geom_name="trail")
        self._trail_last_build = time.monotonic()

    def _rebuild_markers(self, positions, home) -> None:
        for name in ("wp_markers", "home_marker"):
            try:
                self.scene.delete_geometry(name)
            except (KeyError, ValueError):
                pass
        for pose in positions.values():
            s = trimesh.creation.icosphere(subdivisions=1, radius=0.006)
            s.apply_translation(pose[:3])
            s.visual.face_colors = (np.array(_WP_COLOR) * 255).astype(np.uint8)
            self.scene.add_geometry(s, geom_name="wp_markers")
        if home:
            s = trimesh.creation.icosphere(subdivisions=1, radius=0.01)
            s.apply_translation(home[:3])
            s.visual.face_colors = (np.array(_HOME_COLOR) * 255).astype(np.uint8)
            self.scene.add_geometry(s, geom_name="home_marker")

    # -- housekeeping ---------------------------------------------------------

    def close(self) -> None:
        try:
            if not self.viewer.has_exit:
                self.viewer.close()
        except Exception:
            pass

    def snapshot(self, path: str, width: int = 1024, height: int = 768) -> None:
        """Render one frame to an image file (used by the headless smoke test)."""
        self.viewer._update_vertex_list()
        self.viewer.dispatch_events()
        self.viewer.on_draw()
        self.viewer.flip()
        pyglet.image.get_buffer_manager().get_color_buffer().save(path)

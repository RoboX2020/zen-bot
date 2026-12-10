#!/usr/bin/env python3
"""
Japanese Zen Sand Art (Karesansui) pattern generators, bilinear tray mapping,
and Unicode Braille terminal preview.
"""

import json
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

Point2D = Tuple[float, float]
Stroke2D = List[Point2D]
Point3D = Tuple[float, float, float]

# Hardcoded smooth UR5e motion profile (tested for gentle, stutter-free sand art)
GOOD_DRAW_SPEED_MPS = 0.045    # 45 mm/s smooth sand drawing speed
GOOD_TRAVEL_SPEED_MPS = 0.085  # 85 mm/s smooth lift/transit speed
GOOD_ACCEL_MPS2 = 0.30         # 300 mm/s^2 soft ramp (no mechanical kick)
GOOD_BLEND_M = 0.006           # 6.0 mm circular blend radius along curves
GOOD_CURVE_STEP_M = 0.009      # 9.0 mm uniform curve spacing


def dist2d(a: Point2D, b: Point2D) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def dist3d(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def _aspect_scale(width_mm: float, height_mm: float) -> Tuple[float, float]:
    """Return (sx, sy) in normalized [0,1] units so a circle in [-1,1] stays round."""
    m = min(width_mm, height_mm)
    if width_mm <= 0 or height_mm <= 0:
        return (0.5, 0.5)
    return (0.48 * m / width_mm, 0.48 * m / height_mm)


def gen_spiral(width_mm: float, height_mm: float, turns: float = 9.0) -> List[Stroke2D]:
    """Single unbroken Archimedean Zen spiral from outside in."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    steps = int(turns * 72)
    pts: Stroke2D = []
    for i in range(steps + 1):
        t = i / steps
        ang = t * turns * 2.0 * math.pi
        r = 1.0 - 0.94 * t
        pts.append((0.5 + sx * r * math.cos(ang), 0.5 + sy * r * math.sin(ang)))
    return [pts]


def gen_waves(width_mm: float, height_mm: float, lines: int = 15, amp: float = 0.035, cycles: float = 3.0) -> List[Stroke2D]:
    """Parallel flowing sinusoidal Zen raking lines across the full tray."""
    strokes: List[Stroke2D] = []
    n_pts = 90
    for row in range(lines):
        v0 = row / max(1, lines - 1)
        pts: Stroke2D = []
        xs = range(n_pts + 1) if row % 2 == 0 else range(n_pts, -1, -1)
        for i in xs:
            u = i / n_pts
            v = v0 + amp * math.sin(2.0 * math.pi * cycles * u + 0.35 * row)
            v = max(0.0, min(1.0, v))
            pts.append((u, v))
        strokes.append(pts)
    return strokes


def gen_rake(width_mm: float, height_mm: float, spacing_mm: float = 12.0) -> List[Stroke2D]:
    """Continuous serpentine raking pass to smooth and reset the sand tray."""
    lines = max(5, int(round(height_mm / max(4.0, spacing_mm))) + 1)
    pts: Stroke2D = []
    for row in range(lines):
        v = row / max(1, lines - 1)
        if row % 2 == 0:
            pts.append((0.0, v))
            pts.append((1.0, v))
        else:
            pts.append((1.0, v))
            pts.append((0.0, v))
    return [pts]


def gen_zen_garden(width_mm: float, height_mm: float, lines: int = 16) -> List[Stroke2D]:
    """
    Classic Japanese Karesansui garden:
      - Horizontal raked sand lines deflecting smoothly around two stone islands
      - Concentric ripple rings around each island
    """
    sx, sy = _aspect_scale(width_mm, height_mm)
    # Islands in normalized [0,1] coords with physical radii
    islands = [
        (0.34, 0.56, 0.14),
        (0.70, 0.40, 0.11),
    ]
    strokes: List[Stroke2D] = []
    n_pts = 110

    for row in range(lines):
        v_base = row / max(1, lines - 1)
        pts: Stroke2D = []
        xs = range(n_pts + 1) if row % 2 == 0 else range(n_pts, -1, -1)
        for i in xs:
            u = i / n_pts
            v = v_base + 0.012 * math.sin(2.0 * math.pi * 2.5 * u)
            for cx, cy, rad in islands:
                dx = (u - cx) / max(sx * 2.0, 1e-6)
                dy = (v - cy) / max(sy * 2.0, 1e-6)
                d = math.hypot(dx, dy)
                ring_r = rad * 1.45
                if d < ring_r:
                    push = (ring_r - d) * (sy * 2.0) * 0.85
                    v += push if dy >= 0 else -push
            v = max(0.0, min(1.0, v))
            pts.append((u, v))
        strokes.append(pts)

    # Concentric ripple rings around each stone island
    for cx, cy, rad in islands:
        for k in (0.65, 1.0, 1.35):
            r = rad * k
            ring: Stroke2D = []
            for j in range(65):
                ang = 2.0 * math.pi * j / 64
                u = cx + (sx * 2.0) * r * math.cos(ang)
                v = cy + (sy * 2.0) * r * math.sin(ang)
                if 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0:
                    ring.append((u, v))
            if len(ring) > 8:
                strokes.append(ring)
    return strokes


def gen_lotus(width_mm: float, height_mm: float, petals: int = 8) -> List[Stroke2D]:
    """Zen mandala: concentric circles + continuous rose petal weave."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []

    # Outer & inner guide rings
    for r in (0.96, 0.62, 0.25):
        ring: Stroke2D = []
        for i in range(97):
            ang = 2.0 * math.pi * i / 96
            ring.append((0.5 + sx * r * math.cos(ang), 0.5 + sy * r * math.sin(ang)))
        strokes.append(ring)

    # Petal rose curve
    n_pts = 360
    rose: Stroke2D = []
    for i in range(n_pts + 1):
        ang = 2.0 * math.pi * i / n_pts
        r = 0.28 + 0.66 * abs(math.cos((petals / 2.0) * ang))
        rose.append((0.5 + sx * r * math.cos(ang), 0.5 + sy * r * math.sin(ang)))
    strokes.append(rose)
    return strokes


def gen_ripples(width_mm: float, height_mm: float) -> List[Stroke2D]:
    """Three harmonic water-drop ripple centers."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    centers = [(0.32, 0.45, 5), (0.68, 0.60, 4), (0.55, 0.28, 3)]
    strokes: List[Stroke2D] = []
    for cx, cy, count in centers:
        for k in range(1, count + 1):
            r = 0.14 * k
            ring: Stroke2D = []
            for i in range(65):
                ang = 2.0 * math.pi * i / 64
                u = cx + sx * r * math.cos(ang)
                v = cy + sy * r * math.sin(ang)
                if 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0:
                    ring.append((u, v))
            if len(ring) > 10:
                strokes.append(ring)
    return strokes


def gen_spirograph(width_mm: float, height_mm: float, R: int = 7, r: int = 3, d_ratio: float = 0.78) -> List[Stroke2D]:
    """Continuous hypotrochoid weave pattern."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    g = math.gcd(R, r)
    max_t = 2.0 * math.pi * (r // g)
    steps = 480
    norm = (R - r) + d_ratio * r
    pts: Stroke2D = []
    for i in range(steps + 1):
        t = max_t * i / steps
        x = ((R - r) * math.cos(t) + d_ratio * r * math.cos(((R - r) / r) * t)) / norm
        y = ((R - r) * math.sin(t) - d_ratio * r * math.sin(((R - r) / r) * t)) / norm
        pts.append((0.5 + sx * x, 0.5 + sy * y))
    return [pts]


def gen_heart(width_mm: float, height_mm: float, rings: int = 3) -> List[Stroke2D]:
    """Nested parametric hearts in true 1:1 aspect ratio."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []
    # Parametric heart spans x in [-16, 16], y in [-17, 13] -> normalize by 17
    for scale in [1.0 - 0.28 * k for k in range(rings)]:
        pts: Stroke2D = []
        steps = 120
        for i in range(steps + 1):
            t = 2.0 * math.pi * i / steps
            x = (16.0 * (math.sin(t) ** 3)) / 17.0
            y = (13.0 * math.cos(t) - 5.0 * math.cos(2.0 * t) - 2.0 * math.cos(3.0 * t) - math.cos(4.0 * t)) / 17.0 + 0.12
            pts.append((0.5 + sx * scale * x, 0.5 + sy * scale * y))
        strokes.append(pts)
    return strokes


def gen_circles(width_mm: float, height_mm: float, count: int = 6) -> List[Stroke2D]:
    """Concentric Zen circles (bullseye)."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []
    for k in range(count, 0, -1):
        r = 0.96 * (k / count)
        ring: Stroke2D = []
        steps = max(48, int(40 + 50 * r))
        for i in range(steps + 1):
            ang = 2.0 * math.pi * i / steps
            ring.append((0.5 + sx * r * math.cos(ang), 0.5 + sy * r * math.sin(ang)))
        strokes.append(ring)
    return strokes


def gen_star(width_mm: float, height_mm: float, points: int = 5) -> List[Stroke2D]:
    """Outer Zen ring + 5-pointed star outline + inner star."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []
    ring: Stroke2D = []
    for i in range(85):
        ang = 2.0 * math.pi * i / 84
        ring.append((0.5 + sx * 0.96 * math.cos(ang), 0.5 + sy * 0.96 * math.sin(ang)))
    strokes.append(ring)

    for scale, r_in in ((0.92, 0.38), (0.50, 0.21)):
        star: Stroke2D = []
        verts = points * 2
        for i in range(verts + 1):
            ang = math.pi / 2.0 + 2.0 * math.pi * i / verts
            rad = scale if (i % 2 == 0) else r_in
            star.append((0.5 + sx * rad * math.cos(ang), 0.5 + sy * rad * math.sin(ang)))
        strokes.append(star)
    return strokes


def gen_infinity(width_mm: float, height_mm: float) -> List[Stroke2D]:
    """Flowing nested infinity (lemniscate of Bernoulli) loops."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []
    for scale in (0.96, 0.62):
        pts: Stroke2D = []
        steps = 140
        for i in range(steps + 1):
            t = 2.0 * math.pi * i / steps
            denom = 1.0 + math.sin(t) ** 2
            x = math.cos(t) / denom
            y = math.sin(t) * math.cos(t) / denom * 1.45
            u = max(0.0, min(1.0, 0.5 + sx * scale * x))
            v = max(0.0, min(1.0, 0.5 + sy * scale * y))
            pts.append((u, v))
        strokes.append(pts)
    return strokes


def gen_flower(width_mm: float, height_mm: float, petals: int = 6) -> List[Stroke2D]:
    """Cherry-blossom (Sakura) petal curve + center stamen circle."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []
    # Center ring
    center: Stroke2D = []
    for i in range(49):
        ang = 2.0 * math.pi * i / 48
        center.append((0.5 + sx * 0.20 * math.cos(ang), 0.5 + sy * 0.20 * math.sin(ang)))
    strokes.append(center)

    # Smooth rounded petals
    petal_curve: Stroke2D = []
    steps = 240
    for i in range(steps + 1):
        t = 2.0 * math.pi * i / steps
        r = 0.22 + 0.72 * (0.5 + 0.5 * math.cos(petals * t)) ** 0.75
        petal_curve.append((0.5 + sx * r * math.cos(t), 0.5 + sy * r * math.sin(t)))
    strokes.append(petal_curve)
    return strokes


def gen_sun(width_mm: float, height_mm: float, rays: int = 12) -> List[Stroke2D]:
    """Radiant sun with concentric core and sunbeams."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []
    for r in (0.44, 0.24):
        ring: Stroke2D = []
        for i in range(65):
            ang = 2.0 * math.pi * i / 64
            ring.append((0.5 + sx * r * math.cos(ang), 0.5 + sy * r * math.sin(ang)))
        strokes.append(ring)
    for k in range(rays):
        ang = 2.0 * math.pi * k / rays
        r0 = 0.52
        r1 = 0.96 if (k % 2 == 0) else 0.78
        strokes.append([
            (0.5 + sx * r0 * math.cos(ang), 0.5 + sy * r0 * math.sin(ang)),
            (0.5 + sx * r1 * math.cos(ang), 0.5 + sy * r1 * math.sin(ang)),
        ])
    return strokes


def gen_butterfly(width_mm: float, height_mm: float) -> List[Stroke2D]:
    """Continuous-stroke parametric butterfly curve."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    pts: Stroke2D = []
    steps = 320
    for i in range(steps + 1):
        t = 2.0 * math.pi * i / steps
        r = (math.exp(math.cos(t)) - 2.0 * math.cos(4.0 * t) - (math.sin(t / 12.0) ** 5)) / 4.2
        # Rotate 90 deg so wings open horizontally
        x = r * math.sin(t)
        y = r * math.cos(t)
        pts.append((0.5 + sx * x, 0.5 + sy * y))
    return [pts]


def gen_hilbert(width_mm: float, height_mm: float, order: int = 3) -> List[Stroke2D]:
    """Unbroken Hilbert space-filling labyrinth curve."""
    def _hilbert_pts(n: int) -> List[Tuple[int, int]]:
        pts_int: List[Tuple[int, int]] = []
        for d in range(n * n):
            x = y = 0
            t = d
            s = 1
            while s < n:
                rx = 1 & (t // 2)
                ry = 1 & (t ^ rx)
                if ry == 0:
                    if rx == 1:
                        x = s - 1 - x
                        y = s - 1 - y
                    x, y = y, x
                x += s * rx
                y += s * ry
                t //= 4
                s *= 2
            pts_int.append((x, y))
        return pts_int

    n = 1 << order
    raw = _hilbert_pts(n)
    sx, sy = _aspect_scale(width_mm, height_mm)
    pts = [
        (0.5 + sx * (2.0 * px / (n - 1) - 1.0), 0.5 + sy * (2.0 * py / (n - 1) - 1.0))
        for px, py in raw
    ]
    return [pts]


def _pitchfork_strokes(sx: float, sy: float, cx: float = 0.5, cy: float = 0.5, scale: float = 1.0) -> List[Stroke2D]:
    """Build iconic ASU-style 3-prong Pitchfork trident strokes centered at (cx, cy)."""
    def pt(x: float, y: float) -> Point2D:
        return (
            max(0.0, min(1.0, cx + sx * scale * x)),
            max(0.0, min(1.0, cy + sy * scale * y)),
        )

    # 1. Center shaft + sharp spearhead tip
    shaft = [
        pt(0.0, -0.94),
        pt(0.0, 0.94),
    ]
    center_tip = [
        pt(-0.08, 0.72),
        pt(0.0, 0.96),
        pt(0.08, 0.72),
    ]
    # 2. Crossbar + left & right curved trident prongs + tapered tips
    trident = [
        pt(-0.34, 0.64),
        pt(-0.42, 0.86),
        pt(-0.46, 0.52),
        pt(-0.42, 0.14),
        pt(-0.22, 0.06),
        pt(0.22, 0.06),
        pt(0.42, 0.14),
        pt(0.46, 0.52),
        pt(0.42, 0.86),
        pt(0.34, 0.64),
    ]
    # 3. Collar accent below crossbar
    collar = [
        pt(-0.12, -0.04),
        pt(0.12, -0.04),
    ]
    return [shaft, center_tip, trident, collar]


def gen_pitchfork(width_mm: float, height_mm: float) -> List[Stroke2D]:
    """ASU Sun Devil Pitchfork trident."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    return _pitchfork_strokes(sx, sy, cx=0.5, cy=0.5, scale=0.96)


def gen_asu(width_mm: float, height_mm: float) -> List[Stroke2D]:
    """Bold geometric 'ASU' monogram with pitchfork accent underline."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    # Use full width nicely while keeping letters well-proportioned
    lx = min(0.44, max(sx * 0.95, 0.36))
    ly = min(0.40, sy * 0.85)

    def pt(x: float, y: float) -> Point2D:
        return (
            max(0.0, min(1.0, 0.5 + lx * x)),
            max(0.0, min(1.0, 0.54 + ly * y)),
        )

    # Bold block 'A' (x in [-0.95, -0.38])
    letter_a = [
        pt(-0.92, -0.45),
        pt(-0.65, 0.55),
        pt(-0.38, -0.45),
    ]
    a_bar = [
        pt(-0.82, -0.05),
        pt(-0.48, -0.05),
    ]

    # Flowing bold 'S' (x in [-0.24, +0.26])
    letter_s: Stroke2D = []
    s_ctrl = [
        (0.22, 0.42), (0.04, 0.56), (-0.18, 0.44), (-0.18, 0.14),
        (0.02, 0.04), (0.22, -0.08), (0.22, -0.36), (0.00, -0.48), (-0.22, -0.34),
    ]
    for x, y in s_ctrl:
        letter_s.append(pt(x, y))

    # Bold 'U' (x in [+0.40, +0.92])
    letter_u = [
        pt(0.42, 0.55),
        pt(0.42, -0.22),
        pt(0.52, -0.42),
        pt(0.67, -0.48),
        pt(0.82, -0.42),
        pt(0.92, -0.22),
        pt(0.92, 0.55),
    ]

    # Horizontal spear/pitchfork underline below ASU
    underline = [
        pt(-0.95, -0.76),
        pt(0.95, -0.76),
    ]
    fork_tip = [
        pt(0.76, -0.66),
        pt(0.96, -0.76),
        pt(0.76, -0.86),
    ]
    prong_top = [
        pt(0.64, -0.64),
        pt(0.84, -0.64),
    ]
    prong_bot = [
        pt(0.64, -0.88),
        pt(0.84, -0.88),
    ]

    return [letter_a, a_bar, letter_s, letter_u, underline, fork_tip, prong_top, prong_bot]


def gen_sundevil(width_mm: float, height_mm: float) -> List[Stroke2D]:
    """ASU Desert Crest: rising Arizona sun arcs + centered Pitchfork + desert horizon."""
    sx, sy = _aspect_scale(width_mm, height_mm)
    strokes: List[Stroke2D] = []

    # Rising sun arcs behind pitchfork
    for rad in (0.92, 0.70):
        arc: Stroke2D = []
        for i in range(41):
            ang = math.pi * i / 40.0
            u = 0.5 + sx * rad * math.cos(ang)
            v = 0.24 + sy * rad * 0.90 * math.sin(ang)
            if 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0:
                arc.append((u, v))
        if len(arc) >= 2:
            strokes.append(arc)

    # Desert horizon ripple lines at bottom
    for y_off in (-0.64, -0.78):
        strokes.append([
            (max(0.0, 0.5 - sx * 0.94), max(0.0, 0.5 + sy * y_off)),
            (min(1.0, 0.5 + sx * 0.94), max(0.0, 0.5 + sy * y_off)),
        ])

    # Centered pitchfork rising out of the sun
    strokes.extend(_pitchfork_strokes(sx, sy, cx=0.5, cy=0.52, scale=0.72))
    return strokes


PATTERNS: Dict[str, Tuple[str, Callable[[float, float], List[Stroke2D]]]] = {
    "zen": ("Japanese Karesansui garden (waves around stone islands)", gen_zen_garden),
    "spiral": ("Unbroken Archimedean Zen spiral", gen_spiral),
    "lotus": ("Zen lotus mandala (rings + 8-petal curve)", gen_lotus),
    "ripples": ("Overlapping water-drop concentric ripples", gen_ripples),
    "waves": ("Parallel sinusoidal raking waves", gen_waves),
    "spirograph": ("Continuous geometric hypotrochoid weave", gen_spirograph),
    "heart": ("Nested cursive hearts", gen_heart),
    "circles": ("Concentric Zen bullseye circles", gen_circles),
    "star": ("Ringed 5-pointed geometric star", gen_star),
    "infinity": ("Flowing nested infinity loops", gen_infinity),
    "flower": ("6-petal sakura blossom + center ring", gen_flower),
    "sun": ("Radiant sun with alternating beams", gen_sun),
    "butterfly": ("Continuous parametric butterfly", gen_butterfly),
    "hilbert": ("Unbroken Hilbert space-filling labyrinth", gen_hilbert),
    "pitchfork": ("ASU Sun Devil Pitchfork trident", gen_pitchfork),
    "asu": ("Bold ASU monogram + pitchfork underline", gen_asu),
    "sundevil": ("ASU rising desert sun crest + pitchfork", gen_sundevil),
    "rake": ("Full-tray serpentine combing pass (reset sand)", gen_rake),
}


def load_json_strokes(path: str) -> List[Stroke2D]:
    """Load strokes from JSON: [[[u, v], ...], ...] in [0,1]x[0,1]."""
    with open(path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    strokes: List[Stroke2D] = []
    for s in raw:
        pts = [(max(0.0, min(1.0, float(p[0]))), max(0.0, min(1.0, float(p[1])))) for p in s]
        if len(pts) >= 2:
            strokes.append(pts)
    return strokes


# ---------------------------------------------------------------------------
# Bilinear board mapping & trajectory builder
# ---------------------------------------------------------------------------

def expand_corners(
    corners: Dict[str, List[float]],
    rotate_deg: int = 0,
    mirror: bool = False,
) -> Dict[str, List[float]]:
    """
    Expand 2 opposite rectangle corners (bl, tr) into a right-handed 4-corner
    basis (det > 0 when viewed from +Z above, so text/art is never mirrored),
    then apply optional 90-degree rotation or mirror.
    """
    if "br" in corners and "tl" in corners:
        c = dict(corners)
    else:
        bl = corners["bl"]
        tr = corners["tr"]
        z_mid = 0.5 * (bl[2] + tr[2])
        ori = bl[3:6]
        dx = tr[0] - bl[0]
        dy = tr[1] - bl[1]
        if dx * dy >= 0.0:
            br = [tr[0], bl[1], z_mid, *ori]
            tl = [bl[0], tr[1], z_mid, *ori]
        else:
            br = [bl[0], tr[1], z_mid, *ori]
            tl = [tr[0], bl[1], z_mid, *ori]
        c = {"bl": bl, "br": br, "tr": tr, "tl": tl}

    steps = (int(rotate_deg) // 90) % 4
    for _ in range(steps):
        c = {"bl": c["br"], "br": c["tr"], "tr": c["tl"], "tl": c["bl"]}
    if mirror:
        c = {"bl": c["br"], "br": c["bl"], "tr": c["tl"], "tl": c["tr"]}
    return c


def board_dimensions(
    corners: Dict[str, List[float]],
    rotate_deg: int = 0,
    mirror: bool = False,
) -> Tuple[float, float]:
    """Return physical (width_m, height_m) of the calibrated tray."""
    c = expand_corners(corners, rotate_deg=rotate_deg, mirror=mirror)
    bl, br, tr, tl = c["bl"], c["br"], c["tr"], c["tl"]
    w = 0.5 * (dist3d(bl, br) + dist3d(tl, tr))
    h = 0.5 * (dist3d(bl, tl) + dist3d(br, tr))
    return w, h


def map_uv_to_xyz(
    u: float,
    v: float,
    corners: Dict[str, List[float]],
    margin_m: float,
    z_fixed: Optional[float],
    z_offset_m: float,
    rotate_deg: int = 0,
    mirror: bool = False,
) -> Point3D:
    c = expand_corners(corners, rotate_deg=rotate_deg, mirror=mirror)
    bl, br, tr, tl = c["bl"], c["br"], c["tr"], c["tl"]
    w, h = board_dimensions(corners, rotate_deg=rotate_deg, mirror=mirror)
    um = min(0.25, max(0.0, margin_m / max(w, 1e-6)))
    vm = min(0.25, max(0.0, margin_m / max(h, 1e-6)))
    uu = um + max(0.0, min(1.0, u)) * (1.0 - 2.0 * um)
    vv = vm + max(0.0, min(1.0, v)) * (1.0 - 2.0 * vm)

    w00 = (1.0 - uu) * (1.0 - vv)
    w10 = uu * (1.0 - vv)
    w11 = uu * vv
    w01 = (1.0 - uu) * vv

    x = w00 * bl[0] + w10 * br[0] + w11 * tr[0] + w01 * tl[0]
    y = w00 * bl[1] + w10 * br[1] + w11 * tr[1] + w01 * tl[1]
    if z_fixed is not None:
        z = z_fixed + z_offset_m
    else:
        z = (w00 * bl[2] + w10 * br[2] + w11 * tr[2] + w01 * tl[2]) + z_offset_m
    return (x, y, z)


def _subdivide_3d(a: Point3D, b: Point3D, max_seg_m: float = 0.020) -> List[Point3D]:
    d = dist3d(a, b)
    if d <= max_seg_m:
        return [b]
    n = int(math.ceil(d / max_seg_m))
    return [
        (
            a[0] + (b[0] - a[0]) * (i / n),
            a[1] + (b[1] - a[1]) * (i / n),
            a[2] + (b[2] - a[2]) * (i / n),
        )
        for i in range(1, n + 1)
    ]


def _point_to_seg_dist3d(p: Point3D, a: Point3D, b: Point3D) -> float:
    ab = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    ap = (p[0] - a[0], p[1] - a[1], p[2] - a[2])
    ab2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2]
    if ab2 <= 1e-12:
        return dist3d(p, a)
    t = max(0.0, min(1.0, (ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / ab2))
    proj = (a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2])
    return dist3d(p, proj)


def _simplify_3d(pts: List[Point3D], tol_m: float = 0.00025) -> List[Point3D]:
    """Simplify near-collinear runs so straight moves become single smooth movel() calls."""
    if len(pts) <= 2:
        return pts
    keep = [False] * len(pts)
    keep[0] = True
    keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        i0, i1 = stack.pop()
        if i1 - i0 <= 1:
            continue
        a, b = pts[i0], pts[i1]
        best_idx = -1
        best_d = tol_m
        for k in range(i0 + 1, i1):
            d = _point_to_seg_dist3d(pts[k], a, b)
            if d > best_d:
                best_d = d
                best_idx = k
        if best_idx != -1:
            keep[best_idx] = True
            stack.append((i0, best_idx))
            stack.append((best_idx, i1))
    return [pt for pt, flag in zip(pts, keep) if flag]


def _resample_stroke(pts: List[Point3D], min_step_m: float = 0.008) -> List[Point3D]:
    """Simplify collinear straight lines, then thin dense curves for smooth constant blending."""
    pts = _simplify_3d(pts, tol_m=0.00025)
    if len(pts) <= 2:
        return pts
    out: List[Point3D] = [pts[0]]
    tight_step_m = max(0.0035, min_step_m * 0.55)
    for i in range(1, len(pts) - 1):
        p_prev = out[-1]
        p_cur = pts[i]
        p_next = pts[i + 1]
        d1 = dist3d(p_prev, p_cur)
        d2 = dist3d(p_cur, p_next)
        is_corner = False
        if d1 > 0.001 and d2 > 0.001:
            v1 = (p_cur[0] - p_prev[0], p_cur[1] - p_prev[1], p_cur[2] - p_prev[2])
            v2 = (p_next[0] - p_cur[0], p_next[1] - p_cur[1], p_next[2] - p_cur[2])
            dot = (v1[0]*v2[0] + v1[1]*v2[1] + v1[2]*v2[2]) / (d1 * d2)
            if dot < 0.90:
                is_corner = True
        if d1 >= min_step_m or (is_corner and d1 >= tight_step_m):
            out.append(p_cur)
    if dist3d(out[-1], pts[-1]) < 0.001 and len(out) > 1:
        out[-1] = pts[-1]
    else:
        out.append(pts[-1])
    return out


def build_ur_waypoints(
    strokes_uv: List[Stroke2D],
    config: Dict[str, object],
    current_tcp: Optional[Sequence[float]] = None,
) -> Tuple[List[List[float]], Dict[str, float]]:
    """
    Convert 2D [0,1] strokes into UR5e waypoints [x, y, z, rx, ry, rz, v, a, r].
    Simplifies collinear straight lines and applies non-overlapping UR5e blend radii
    for smooth, stutter-free curves without C204A6 errors.
    """
    corners = config["corners"]  # type: ignore[assignment]
    margin_m = float(config.get("margin_m", 0.015))
    z_fixed = config.get("z_fixed")
    z_fixed_f = float(z_fixed) if z_fixed is not None else None
    z_offset_m = float(config.get("z_offset_m", 0.0))
    z_lift_m = float(config.get("z_lift_m", 0.025))
    draw_v = float(config.get("draw_speed_mps", GOOD_DRAW_SPEED_MPS))
    travel_v = float(config.get("travel_speed_mps", GOOD_TRAVEL_SPEED_MPS))
    acc = max(0.15, float(config.get("accel_mps2", GOOD_ACCEL_MPS2)))
    blend_m = max(0.0, float(config.get("blend_m", GOOD_BLEND_M)))
    curve_step_m = max(0.003, float(config.get("curve_step_m", GOOD_CURVE_STEP_M)))
    orient = config.get("orientation") or corners["bl"][3:6]  # type: ignore[index]
    rx, ry, rz = float(orient[0]), float(orient[1]), float(orient[2])
    rot_deg = int(config.get("rotate_deg", 0))
    mirror = bool(config.get("mirror", False))

    raw_wps: List[Tuple[Point3D, float, float, bool]] = []  # (xyz, v, desired_r, can_blend)
    prev_xyz: Optional[Point3D] = (
        (float(current_tcp[0]), float(current_tcp[1]), float(current_tcp[2]))
        if current_tcp is not None
        else None
    )

    def add_move(target: Point3D, v: float, r: float, blend: bool) -> None:
        nonlocal prev_xyz
        if prev_xyz is not None and dist3d(prev_xyz, target) < 0.0004:
            return
        raw_wps.append((target, v, r if blend else 0.0, blend))
        prev_xyz = target

    # First safety lift straight up from current TCP if lower than z_lift above start
    if strokes_uv and prev_xyz is not None:
        start_surf = map_uv_to_xyz(strokes_uv[0][0][0], strokes_uv[0][0][1], corners, margin_m, z_fixed_f, z_offset_m, rot_deg, mirror)
        safe_z = max(prev_xyz[2], start_surf[2] + z_lift_m)
        if safe_z > prev_xyz[2] + 0.001:
            add_move((prev_xyz[0], prev_xyz[1], safe_z), travel_v, 0.0, False)

    draw_dist = 0.0
    travel_dist = 0.0

    for stroke in strokes_uv:
        if len(stroke) < 2:
            continue
        pts3d_raw = [
            map_uv_to_xyz(u, v, corners, margin_m, z_fixed_f, z_offset_m, rot_deg, mirror)
            for (u, v) in stroke
        ]
        pts3d = _resample_stroke(pts3d_raw, min_step_m=curve_step_m)
        if len(pts3d) < 2:
            continue
        p0 = pts3d[0]
        p0_up = (p0[0], p0[1], p0[2] + z_lift_m)

        # Travel above start (blend gently above plunge if clear), plunge into sand
        if prev_xyz is not None:
            travel_dist += dist3d(prev_xyz, p0_up)
        add_move(p0_up, travel_v, 0.0, False)
        travel_dist += z_lift_m
        add_move(p0, draw_v, 0.0, False)

        # Draw stroke with smooth interior blends across curves & gentle corners
        for idx in range(1, len(pts3d)):
            draw_dist += dist3d(pts3d[idx - 1], pts3d[idx])
            is_end = idx == len(pts3d) - 1
            add_move(pts3d[idx], draw_v, 0.0 if is_end else blend_m, not is_end)

        # Lift out of sand at stroke end
        pend = pts3d[-1]
        pend_up = (pend[0], pend[1], pend[2] + z_lift_m)
        travel_dist += z_lift_m
        add_move(pend_up, travel_v, 0.0, False)

    # Compute per-vertex blend radii (crisp on sharp >70° corners, smooth across all gentler turns),
    # then run a strict non-overlapping pass so r[i] + r[i+1] <= 0.85 * seg_len on every edge.
    n_wps = len(raw_wps)
    radii = [0.0] * n_wps
    for i, (xyz, _v, des_r, can_blend) in enumerate(raw_wps):
        if not can_blend or i <= 0 or i >= n_wps - 1 or des_r <= 0.0:
            continue
        p_prev = raw_wps[i - 1][0]
        p_next = raw_wps[i + 1][0]
        d_prev = dist3d(p_prev, xyz)
        d_next = dist3d(xyz, p_next)
        if d_prev >= 0.002 and d_next >= 0.002:
            v1 = (xyz[0] - p_prev[0], xyz[1] - p_prev[1], xyz[2] - p_prev[2])
            v2 = (p_next[0] - xyz[0], p_next[1] - xyz[1], p_next[2] - xyz[2])
            dot = (v1[0]*v2[0] + v1[1]*v2[1] + v1[2]*v2[2]) / (d_prev * d_next)
            if dot >= 0.35:
                radii[i] = min(des_r, 0.44 * min(d_prev, d_next))

    for i in range(n_wps - 1):
        d = dist3d(raw_wps[i][0], raw_wps[i + 1][0])
        if d > 0.0 and radii[i] + radii[i + 1] > 0.85 * d:
            scale = (0.85 * d) / (radii[i] + radii[i + 1])
            radii[i] *= scale
            radii[i + 1] *= scale

    final_wps: List[List[float]] = []
    for i, (xyz, v, _des_r, _can_blend) in enumerate(raw_wps):
        r = radii[i] if radii[i] >= 0.0005 else 0.0
        final_wps.append([xyz[0], xyz[1], xyz[2], rx, ry, rz, v, acc, r])

    est_sec = draw_dist / max(draw_v, 1e-4) + travel_dist / max(travel_v, 1e-4)
    stats = {
        "strokes": float(len(strokes_uv)),
        "waypoints": float(len(final_wps)),
        "draw_mm": draw_dist * 1000.0,
        "travel_mm": travel_dist * 1000.0,
        "est_sec": est_sec,
    }
    return final_wps, stats


# ---------------------------------------------------------------------------
# Unicode Braille ASCII Preview
# ---------------------------------------------------------------------------

_BRAILLE_BITS = (
    (0, 0, 0x01),
    (0, 1, 0x02),
    (0, 2, 0x04),
    (1, 0, 0x08),
    (1, 1, 0x10),
    (1, 2, 0x20),
    (0, 3, 0x40),
    (1, 3, 0x80),
)


def render_ascii_preview(
    strokes_uv: List[Stroke2D],
    width_mm: float,
    height_mm: float,
    cols: int = 56,
) -> str:
    aspect = height_mm / max(width_mm, 1.0)
    rows = max(10, min(28, int(round(cols * 0.5 * aspect))))
    px_w = cols * 2
    px_h = rows * 4
    grid = [[0] * cols for _ in range(rows)]

    def plot(px: int, py: int) -> None:
        if 0 <= px < px_w and 0 <= py < px_h:
            cx, sub_x = divmod(px, 2)
            cy, sub_y = divmod(py, 4)
            for bx, by, bit in _BRAILLE_BITS:
                if bx == sub_x and by == sub_y:
                    grid[cy][cx] |= bit
                    break

    for stroke in strokes_uv:
        for i in range(len(stroke) - 1):
            u0, v0 = stroke[i]
            u1, v1 = stroke[i + 1]
            x0 = int(round(u0 * (px_w - 1)))
            y0 = int(round((1.0 - v0) * (px_h - 1)))
            x1 = int(round(u1 * (px_w - 1)))
            y1 = int(round((1.0 - v1) * (px_h - 1)))
            steps = max(1, max(abs(x1 - x0), abs(y1 - y0)))
            for s in range(steps + 1):
                px = int(round(x0 + (x1 - x0) * (s / steps)))
                py = int(round(y0 + (y1 - y0) * (s / steps)))
                plot(px, py)

    top = "+" + "-" * cols + f"+  ({width_mm:.0f} x {height_mm:.0f} mm)"
    lines = [top]
    for r in range(rows):
        row_str = "".join(chr(0x2800 + val) for val in grid[r])
        lines.append("|" + row_str + "|")
    lines.append("+" + "-" * cols + "+")
    return "\n".join(lines)

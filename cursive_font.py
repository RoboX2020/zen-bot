#!/usr/bin/env python3
"""
Continuous-stroke cursive calligraphy glyph definitions and layout engine
for UR5e Japanese/Zen sand art.

Coordinate convention per glyph (before slant & scaling):
  - Baseline:  y = 0.00
  - Connector: y = 0.16 (entry/exit baseline ligature height)
  - x-height:  y = 0.58
  - Ascender:  y = 1.00
  - Descender: y = -0.36
  - Each glyph has:
      advance: horizontal width in normalized x-height units
      main:    list of control points (x, y) drawn as part of the continuous word stroke
               (or None if the glyph starts a fresh stroke, e.g. detached capitals)
      extra:   list of secondary strokes (dots on i/j, crossbars on t/f/x, capitals' bars)
"""

import math
from typing import Dict, List, Optional, Tuple

Point2D = Tuple[float, float]
Stroke2D = List[Point2D]

CONN_Y = 0.16
HIGH_CONN_Y = 0.46


def catmull_rom_chain(pts: List[Point2D], samples_per_seg: int = 8) -> List[Point2D]:
    """Smooth Catmull-Rom spline through control points (centripetal-like clamped)."""
    if len(pts) <= 2:
        return list(pts)
    padded = [pts[0]] + list(pts) + [pts[-1]]
    out: List[Point2D] = [pts[0]]
    for i in range(1, len(padded) - 2):
        p0, p1, p2, p3 = padded[i - 1], padded[i], padded[i + 1], padded[i + 2]
        # Skip duplicate consecutive points cleanly
        if math.hypot(p2[0] - p1[0], p2[1] - p1[1]) < 1e-6:
            continue
        for s in range(1, samples_per_seg + 1):
            t = s / samples_per_seg
            t2 = t * t
            t3 = t2 * t
            x = 0.5 * (
                (2.0 * p1[0])
                + (-p0[0] + p2[0]) * t
                + (2.0 * p0[0] - 5.0 * p1[0] + 4.0 * p2[0] - p3[0]) * t2
                + (-p0[0] + 3.0 * p1[0] - 3.0 * p2[0] + p3[0]) * t3
            )
            y = 0.5 * (
                (2.0 * p1[1])
                + (-p0[1] + p2[1]) * t
                + (2.0 * p0[1] - 5.0 * p1[1] + 4.0 * p2[1] - p3[1]) * t2
                + (-p0[1] + 3.0 * p1[1] - 3.0 * p2[1] + p3[1]) * t3
            )
            out.append((x, y))
    return out


# Glyph dictionary:
#   "adv": width
#   "join_in": bool (can connect smoothly from previous letter)
#   "join_out": bool (can connect smoothly to next letter)
#   "y_out": exit connector y height (CONN_Y or HIGH_CONN_Y)
#   "strokes": list of strokes; if join_in is True, strokes[0] is appended to active word stroke
GLYPHS: Dict[str, dict] = {
    # --- Lowercase a-z (flowing cursive) ---
    "a": {
        "adv": 0.68, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.24, 0.44), (0.46, 0.58), (0.26, 0.56), (0.08, 0.34), (0.12, 0.06), (0.34, 0.02), (0.50, 0.32), (0.54, 0.56), (0.48, 0.12), (0.58, 0.02), (0.68, 0.16)]],
    },
    "b": {
        "adv": 0.62, "join_in": True, "join_out": True, "y_out": HIGH_CONN_Y,
        "strokes": [[(0.00, 0.16), (0.20, 0.52), (0.34, 0.96), (0.22, 1.00), (0.14, 0.66), (0.14, 0.14), (0.28, 0.00), (0.50, 0.12), (0.54, 0.40), (0.40, 0.54), (0.32, 0.44), (0.46, 0.40), (0.62, 0.46)]],
    },
    "c": {
        "adv": 0.56, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.24, 0.42), (0.46, 0.56), (0.30, 0.58), (0.10, 0.36), (0.12, 0.08), (0.34, 0.00), (0.56, 0.16)]],
    },
    "d": {
        "adv": 0.68, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.24, 0.44), (0.44, 0.56), (0.22, 0.54), (0.08, 0.30), (0.14, 0.04), (0.36, 0.04), (0.48, 0.46), (0.54, 1.00), (0.48, 0.48), (0.50, 0.08), (0.60, 0.02), (0.68, 0.16)]],
    },
    "e": {
        "adv": 0.54, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.26, 0.32), (0.42, 0.50), (0.28, 0.58), (0.12, 0.38), (0.16, 0.06), (0.36, 0.02), (0.54, 0.16)]],
    },
    "f": {
        "adv": 0.56, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.00, 0.16), (0.22, 0.56), (0.38, 0.98), (0.24, 1.00), (0.18, 0.56), (0.22, -0.34), (0.34, -0.36), (0.38, -0.06), (0.28, 0.14), (0.56, 0.16)],
            [(0.06, 0.52), (0.42, 0.54)],
        ],
    },
    "g": {
        "adv": 0.66, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.24, 0.44), (0.46, 0.56), (0.24, 0.54), (0.08, 0.32), (0.14, 0.04), (0.36, 0.04), (0.50, 0.52), (0.46, -0.10), (0.34, -0.36), (0.18, -0.32), (0.26, -0.08), (0.66, 0.16)]],
    },
    "h": {
        "adv": 0.66, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.20, 0.54), (0.32, 0.98), (0.18, 1.00), (0.12, 0.54), (0.14, 0.02), (0.26, 0.40), (0.44, 0.58), (0.50, 0.34), (0.52, 0.04), (0.60, 0.04), (0.66, 0.16)]],
    },
    "i": {
        "adv": 0.34, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.00, 0.16), (0.14, 0.38), (0.20, 0.56), (0.16, 0.14), (0.24, 0.02), (0.34, 0.16)],
            [(0.18, 0.78), (0.22, 0.80)],
        ],
    },
    "j": {
        "adv": 0.40, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.00, 0.16), (0.18, 0.40), (0.26, 0.56), (0.24, -0.06), (0.16, -0.36), (0.04, -0.30), (0.12, -0.04), (0.40, 0.16)],
            [(0.24, 0.78), (0.28, 0.80)],
        ],
    },
    "k": {
        "adv": 0.64, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.20, 0.54), (0.32, 0.98), (0.18, 1.00), (0.12, 0.52), (0.14, 0.02), (0.26, 0.36), (0.48, 0.56), (0.46, 0.38), (0.26, 0.30), (0.42, 0.24), (0.52, 0.04), (0.64, 0.16)]],
    },
    "l": {
        "adv": 0.44, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.20, 0.54), (0.34, 0.96), (0.20, 1.00), (0.14, 0.52), (0.18, 0.06), (0.32, 0.02), (0.44, 0.16)]],
    },
    "m": {
        "adv": 0.96, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.10, 0.46), (0.16, 0.56), (0.18, 0.04), (0.28, 0.42), (0.42, 0.58), (0.48, 0.34), (0.50, 0.04), (0.60, 0.42), (0.74, 0.58), (0.80, 0.34), (0.82, 0.04), (0.90, 0.04), (0.96, 0.16)]],
    },
    "n": {
        "adv": 0.68, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.10, 0.46), (0.16, 0.56), (0.18, 0.04), (0.30, 0.42), (0.46, 0.58), (0.52, 0.32), (0.54, 0.04), (0.62, 0.04), (0.68, 0.16)]],
    },
    "o": {
        "adv": 0.60, "join_in": True, "join_out": True, "y_out": HIGH_CONN_Y,
        "strokes": [[(0.00, 0.16), (0.24, 0.46), (0.42, 0.56), (0.20, 0.56), (0.08, 0.30), (0.16, 0.04), (0.38, 0.04), (0.48, 0.30), (0.42, 0.54), (0.34, 0.46), (0.46, 0.42), (0.60, 0.46)]],
    },
    "p": {
        "adv": 0.64, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.16, 0.56), (0.14, -0.34), (0.16, 0.18), (0.30, 0.54), (0.50, 0.54), (0.54, 0.24), (0.38, 0.02), (0.20, 0.08), (0.42, 0.02), (0.64, 0.16)]],
    },
    "q": {
        "adv": 0.66, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.24, 0.44), (0.44, 0.56), (0.22, 0.54), (0.08, 0.32), (0.14, 0.04), (0.36, 0.04), (0.48, 0.52), (0.46, -0.34), (0.58, -0.26), (0.50, 0.02), (0.66, 0.16)]],
    },
    "r": {
        "adv": 0.54, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.14, 0.44), (0.20, 0.58), (0.30, 0.50), (0.42, 0.56), (0.40, 0.16), (0.46, 0.04), (0.54, 0.16)]],
    },
    "s": {
        "adv": 0.54, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.20, 0.40), (0.32, 0.58), (0.44, 0.36), (0.44, 0.10), (0.24, 0.00), (0.14, 0.10), (0.32, 0.04), (0.54, 0.16)]],
    },
    "t": {
        "adv": 0.46, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.00, 0.16), (0.18, 0.54), (0.26, 0.92), (0.22, 0.14), (0.34, 0.02), (0.46, 0.16)],
            [(0.08, 0.66), (0.40, 0.68)],
        ],
    },
    "u": {
        "adv": 0.66, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.12, 0.44), (0.16, 0.58), (0.14, 0.12), (0.28, 0.02), (0.44, 0.22), (0.50, 0.58), (0.48, 0.12), (0.58, 0.02), (0.66, 0.16)]],
    },
    "v": {
        "adv": 0.60, "join_in": True, "join_out": True, "y_out": HIGH_CONN_Y,
        "strokes": [[(0.00, 0.16), (0.10, 0.44), (0.18, 0.56), (0.26, 0.12), (0.36, 0.02), (0.48, 0.34), (0.50, 0.54), (0.46, 0.44), (0.60, 0.46)]],
    },
    "w": {
        "adv": 0.88, "join_in": True, "join_out": True, "y_out": HIGH_CONN_Y,
        "strokes": [[(0.00, 0.16), (0.10, 0.44), (0.16, 0.56), (0.22, 0.06), (0.34, 0.06), (0.44, 0.50), (0.52, 0.06), (0.66, 0.06), (0.76, 0.52), (0.72, 0.44), (0.88, 0.46)]],
    },
    "x": {
        "adv": 0.58, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.00, 0.16), (0.12, 0.50), (0.24, 0.56), (0.36, 0.24), (0.46, 0.02), (0.58, 0.16)],
            [(0.46, 0.56), (0.14, 0.02)],
        ],
    },
    "y": {
        "adv": 0.66, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.12, 0.46), (0.18, 0.56), (0.16, 0.12), (0.30, 0.02), (0.46, 0.32), (0.50, 0.56), (0.44, -0.10), (0.32, -0.36), (0.18, -0.32), (0.26, -0.06), (0.66, 0.16)]],
    },
    "z": {
        "adv": 0.60, "join_in": True, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.00, 0.16), (0.16, 0.50), (0.44, 0.54), (0.22, 0.10), (0.42, -0.02), (0.42, -0.26), (0.28, -0.36), (0.16, -0.24), (0.28, -0.02), (0.60, 0.16)]],
    },

    # --- Uppercase A-Z (calligraphic capitals) ---
    "A": {
        "adv": 0.84, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.06, 0.04), (0.22, 0.46), (0.42, 1.00), (0.56, 0.46), (0.68, 0.04), (0.84, 0.16)],
            [(0.18, 0.38), (0.64, 0.40)],
        ],
    },
    "B": {
        "adv": 0.78, "join_in": False, "join_out": False, "y_out": CONN_Y,
        "strokes": [[(0.14, 0.02), (0.18, 0.98), (0.48, 0.98), (0.62, 0.80), (0.48, 0.56), (0.22, 0.54), (0.54, 0.50), (0.66, 0.24), (0.48, 0.02), (0.14, 0.02)]],
    },
    "C": {
        "adv": 0.76, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.66, 0.84), (0.44, 1.00), (0.14, 0.74), (0.08, 0.30), (0.28, 0.00), (0.56, 0.02), (0.76, 0.16)]],
    },
    "D": {
        "adv": 0.80, "join_in": False, "join_out": False, "y_out": CONN_Y,
        "strokes": [[(0.16, 0.98), (0.16, 0.02), (0.50, 0.04), (0.70, 0.38), (0.64, 0.82), (0.36, 1.00), (0.04, 0.88)]],
    },
    "E": {
        "adv": 0.72, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.62, 0.90), (0.40, 1.00), (0.16, 0.80), (0.22, 0.56), (0.46, 0.54), (0.16, 0.48), (0.10, 0.18), (0.32, 0.00), (0.58, 0.06), (0.72, 0.16)]],
    },
    "F": {
        "adv": 0.70, "join_in": False, "join_out": False, "y_out": CONN_Y,
        "strokes": [
            [(0.06, 0.90), (0.34, 1.00), (0.66, 0.96), (0.30, 0.96), (0.24, 0.48), (0.18, 0.04), (0.06, 0.02)],
            [(0.14, 0.50), (0.52, 0.52)],
        ],
    },
    "G": {
        "adv": 0.78, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.66, 0.86), (0.42, 1.00), (0.12, 0.70), (0.10, 0.24), (0.32, 0.00), (0.58, 0.14), (0.60, 0.44), (0.44, 0.44), (0.58, 0.04), (0.78, 0.16)]],
    },
    "H": {
        "adv": 0.82, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.08, 0.92), (0.20, 0.98), (0.16, 0.02)],
            [(0.64, 0.98), (0.60, 0.10), (0.70, 0.04), (0.82, 0.16)],
            [(0.18, 0.50), (0.62, 0.52)],
        ],
    },
    "I": {
        "adv": 0.52, "join_in": False, "join_out": False, "y_out": CONN_Y,
        "strokes": [[(0.14, 0.86), (0.36, 1.00), (0.30, 0.48), (0.24, 0.04), (0.08, 0.02), (0.42, 0.06)]],
    },
    "J": {
        "adv": 0.58, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.14, 0.92), (0.46, 1.00), (0.40, 0.12), (0.26, -0.32), (0.08, -0.22), (0.20, 0.02), (0.58, 0.16)]],
    },
    "K": {
        "adv": 0.80, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.12, 0.94), (0.20, 0.98), (0.14, 0.02)],
            [(0.64, 0.98), (0.38, 0.66), (0.18, 0.48), (0.44, 0.34), (0.64, 0.04), (0.80, 0.16)],
        ],
    },
    "L": {
        "adv": 0.72, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.42, 0.84), (0.54, 1.00), (0.30, 0.92), (0.22, 0.44), (0.14, 0.06), (0.30, 0.14), (0.46, 0.02), (0.72, 0.16)]],
    },
    "M": {
        "adv": 1.04, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.06, 0.04), (0.18, 0.56), (0.28, 1.00), (0.42, 0.56), (0.52, 0.18), (0.66, 0.62), (0.78, 1.00), (0.86, 0.44), (0.90, 0.04), (1.04, 0.16)]],
    },
    "N": {
        "adv": 0.82, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.06, 0.04), (0.16, 0.54), (0.24, 1.00), (0.46, 0.48), (0.64, 0.04), (0.70, 0.58), (0.74, 1.00)]],
    },
    "O": {
        "adv": 0.80, "join_in": False, "join_out": False, "y_out": HIGH_CONN_Y,
        "strokes": [[(0.48, 0.98), (0.20, 0.94), (0.08, 0.52), (0.16, 0.10), (0.44, 0.00), (0.68, 0.24), (0.70, 0.72), (0.48, 0.98), (0.34, 0.80)]],
    },
    "P": {
        "adv": 0.72, "join_in": False, "join_out": False, "y_out": CONN_Y,
        "strokes": [[(0.14, 0.02), (0.20, 0.98), (0.50, 0.98), (0.66, 0.78), (0.54, 0.52), (0.22, 0.50)]],
    },
    "Q": {
        "adv": 0.82, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [
            [(0.46, 0.98), (0.18, 0.92), (0.08, 0.48), (0.18, 0.06), (0.48, 0.02), (0.70, 0.34), (0.68, 0.82), (0.46, 0.98)],
            [(0.42, 0.22), (0.62, 0.02), (0.82, 0.16)],
        ],
    },
    "R": {
        "adv": 0.78, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.12, 0.02), (0.20, 0.98), (0.50, 0.98), (0.64, 0.78), (0.50, 0.52), (0.22, 0.50), (0.46, 0.38), (0.62, 0.04), (0.78, 0.16)]],
    },
    "S": {
        "adv": 0.72, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.60, 0.88), (0.42, 1.00), (0.18, 0.84), (0.30, 0.56), (0.58, 0.34), (0.54, 0.04), (0.24, 0.00), (0.10, 0.14), (0.34, 0.04), (0.72, 0.16)]],
    },
    "T": {
        "adv": 0.72, "join_in": False, "join_out": False, "y_out": CONN_Y,
        "strokes": [[(0.08, 0.90), (0.38, 1.00), (0.68, 0.96), (0.36, 0.96), (0.30, 0.48), (0.22, 0.04), (0.08, 0.04)]],
    },
    "U": {
        "adv": 0.80, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.08, 0.92), (0.16, 0.98), (0.14, 0.28), (0.28, 0.02), (0.50, 0.10), (0.64, 0.56), (0.68, 0.98), (0.64, 0.14), (0.72, 0.04), (0.80, 0.16)]],
    },
    "V": {
        "adv": 0.78, "join_in": False, "join_out": False, "y_out": HIGH_CONN_Y,
        "strokes": [[(0.08, 0.94), (0.24, 0.48), (0.38, 0.02), (0.54, 0.48), (0.70, 0.98)]],
    },
    "W": {
        "adv": 1.04, "join_in": False, "join_out": False, "y_out": HIGH_CONN_Y,
        "strokes": [[(0.08, 0.96), (0.20, 0.36), (0.28, 0.02), (0.44, 0.50), (0.52, 0.78), (0.62, 0.36), (0.70, 0.02), (0.84, 0.50), (0.96, 0.98)]],
    },
    "X": {
        "adv": 0.76, "join_in": False, "join_out": False, "y_out": CONN_Y,
        "strokes": [
            [(0.12, 0.96), (0.38, 0.48), (0.64, 0.02)],
            [(0.64, 0.96), (0.38, 0.48), (0.12, 0.02)],
        ],
    },
    "Y": {
        "adv": 0.76, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.08, 0.94), (0.20, 0.40), (0.36, 0.36), (0.56, 0.62), (0.62, 0.98), (0.52, -0.06), (0.36, -0.36), (0.20, -0.24), (0.34, -0.02), (0.76, 0.16)]],
    },
    "Z": {
        "adv": 0.74, "join_in": False, "join_out": True, "y_out": CONN_Y,
        "strokes": [[(0.12, 0.92), (0.40, 0.98), (0.64, 0.94), (0.36, 0.48), (0.12, 0.04), (0.42, 0.00), (0.74, 0.16)]],
    },

    # --- Digits 0-9 & Punctuation ---
    "0": {"adv": 0.62, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.34, 0.90), (0.14, 0.66), (0.12, 0.24), (0.30, 0.00), (0.50, 0.24), (0.50, 0.68), (0.34, 0.90)]]},
    "1": {"adv": 0.44, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.12, 0.74), (0.26, 0.90), (0.26, 0.00)]]},
    "2": {"adv": 0.60, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.10, 0.72), (0.28, 0.90), (0.48, 0.76), (0.42, 0.48), (0.12, 0.02), (0.52, 0.02)]]},
    "3": {"adv": 0.58, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.12, 0.78), (0.34, 0.90), (0.48, 0.70), (0.28, 0.50), (0.50, 0.26), (0.34, 0.00), (0.10, 0.12)]]},
    "4": {"adv": 0.60, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.42, 0.00), (0.42, 0.90), (0.10, 0.30), (0.54, 0.30)]]},
    "5": {"adv": 0.58, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.48, 0.88), (0.18, 0.88), (0.14, 0.52), (0.38, 0.52), (0.50, 0.26), (0.32, 0.00), (0.10, 0.10)]]},
    "6": {"adv": 0.58, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.46, 0.84), (0.24, 0.90), (0.10, 0.48), (0.14, 0.10), (0.34, 0.00), (0.50, 0.20), (0.42, 0.46), (0.16, 0.40)]]},
    "7": {"adv": 0.56, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.10, 0.88), (0.50, 0.88), (0.22, 0.00)]]},
    "8": {"adv": 0.58, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.32, 0.48), (0.14, 0.68), (0.30, 0.90), (0.46, 0.68), (0.30, 0.48), (0.12, 0.24), (0.28, 0.00), (0.48, 0.22), (0.32, 0.48)]]},
    "9": {"adv": 0.58, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.46, 0.56), (0.28, 0.46), (0.12, 0.64), (0.26, 0.90), (0.48, 0.74), (0.44, 0.24), (0.26, 0.00), (0.12, 0.06)]]},
    ".": {"adv": 0.26, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.12, 0.02), (0.15, 0.05)]]},
    ",": {"adv": 0.26, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.16, 0.08), (0.10, -0.14)]]},
    "!": {"adv": 0.28, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.16, 0.94), (0.14, 0.26)], [(0.14, 0.02), (0.16, 0.05)]]},
    "?": {"adv": 0.54, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.10, 0.72), (0.28, 0.94), (0.46, 0.78), (0.40, 0.52), (0.26, 0.38), (0.26, 0.24)], [(0.26, 0.02), (0.28, 0.05)]]},
    "-": {"adv": 0.44, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.10, 0.34), (0.36, 0.34)]]},
    "'": {"adv": 0.24, "join_in": False, "join_out": False, "y_out": CONN_Y, "strokes": [[(0.14, 0.92), (0.08, 0.70)]]},
}


def _layout_word(word: str) -> Tuple[List[Stroke2D], float]:
    """Build cursive strokes for a single word in local glyph space (baseline y=0)."""
    word_strokes: List[Stroke2D] = []
    active_stroke: Optional[List[Point2D]] = None
    extras: List[List[Point2D]] = []

    x = 0.0
    prev_join_out = False
    prev_y_out = CONN_Y

    for ch in word:
        g = GLYPHS.get(ch)
        if g is None:
            x += 0.30
            if active_stroke:
                word_strokes.append(active_stroke)
                active_stroke = None
            prev_join_out = False
            continue

        adv = g["adv"]
        raw_main = g["strokes"][0]
        shifted_main = [(x + px, py) for (px, py) in raw_main]

        if g["join_in"] and prev_join_out and active_stroke is not None:
            # Smoothly connect from previous letter's exit height to this letter's entry
            start_pt = shifted_main[0]
            if abs(prev_y_out - start_pt[1]) > 0.02:
                # Bridge smoothly via an intermediate point
                shifted_main[0] = (start_pt[0], prev_y_out)
            active_stroke.extend(shifted_main[1:] if len(shifted_main) > 1 else shifted_main)
        else:
            if active_stroke is not None and len(active_stroke) >= 2:
                word_strokes.append(active_stroke)
            active_stroke = list(shifted_main)

        for ex in g["strokes"][1:]:
            extras.append([(x + px, py) for (px, py) in ex])

        if not g["join_out"] and active_stroke is not None:
            if len(active_stroke) >= 2:
                word_strokes.append(active_stroke)
            active_stroke = None

        prev_join_out = bool(g["join_out"])
        prev_y_out = float(g["y_out"])
        x += adv

    if active_stroke is not None and len(active_stroke) >= 2:
        word_strokes.append(active_stroke)

    # Smooth main cursive strokes & extras with Catmull-Rom
    smoothed: List[Stroke2D] = []
    for s in word_strokes:
        smoothed.append(catmull_rom_chain(s, samples_per_seg=6))
    for ex in extras:
        if len(ex) == 2 and math.hypot(ex[1][0] - ex[0][0], ex[1][1] - ex[0][1]) < 0.08:
            # Dot (i/j/!/?.): small tight dab/line
            smoothed.append(ex)
        else:
            smoothed.append(catmull_rom_chain(ex, samples_per_seg=4))
    return smoothed, x


def _wrap_text(text: str, max_chars_per_line: int = 12) -> List[str]:
    raw_lines = [ln.strip() for ln in text.strip().splitlines() if ln.strip()]
    if not raw_lines:
        return []
    out: List[str] = []
    for ln in raw_lines:
        words = ln.split()
        cur = ""
        for w in words:
            if not cur:
                cur = w
            elif len(cur) + 1 + len(w) <= max_chars_per_line:
                cur += " " + w
            else:
                out.append(cur)
                cur = w
        if cur:
            out.append(cur)
    return out


def generate_cursive_strokes(
    text: str,
    width_mm: float,
    height_mm: float,
    slant: float = 0.24,
    flourish: bool = False,
) -> List[Stroke2D]:
    """
    Generate normalized [0,1]x[0,1] cursive calligraphy strokes for arbitrary text,
    preserving physical 1:1 aspect ratio inside (width_mm, height_mm).
    """
    lines = _wrap_text(text, max_chars_per_line=max(8, int(round(width_mm / max(12.0, height_mm * 0.14)))))
    if not lines:
        return []

    line_layouts: List[Tuple[List[Stroke2D], float]] = []
    for ln in lines:
        words = ln.split(" ")
        all_strokes: List[Stroke2D] = []
        cursor_x = 0.0
        space_w = 0.48
        for idx, w in enumerate(words):
            w_strokes, w_width = _layout_word(w)
            for s in w_strokes:
                all_strokes.append([(cursor_x + px, py) for (px, py) in s])
            cursor_x += w_width
            if idx < len(words) - 1:
                cursor_x += space_w
        line_layouts.append((all_strokes, cursor_x))

    # Stack lines top-to-bottom in raw glyph coordinates
    line_pitch = 1.60
    combined: List[Stroke2D] = []
    n_lines = len(line_layouts)
    for row_idx, (l_strokes, l_w) in enumerate(line_layouts):
        y_off = (n_lines - 1 - row_idx) * line_pitch
        x_off = -0.5 * l_w
        for s in l_strokes:
            slanted = [((px + x_off) + slant * py, py + y_off) for (px, py) in s]
            combined.append(slanted)

    if not combined:
        return []

    # Optional subtle Zen calligraphy underline flourish beneath the last line
    if flourish:
        min_x = min(p[0] for s in combined for p in s)
        max_x = max(p[0] for s in combined for p in s)
        span = max(0.5, max_x - min_x)
        und = [
            (min_x - 0.05 * span, -0.48),
            (min_x + 0.35 * span, -0.44),
            (min_x + 0.72 * span, -0.50),
            (max_x + 0.08 * span, -0.45),
        ]
        combined.append(catmull_rom_chain(und, samples_per_seg=8))

    # Compute bounding box in glyph units and fit cleanly into physical (width_mm, height_mm)
    xs = [p[0] for s in combined for p in s]
    ys = [p[1] for s in combined for p in s]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    gw = max(0.5, max_x - min_x)
    gh = max(0.8, max_y - min_y)
    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)

    # Fit inside 90% of usable tray width & 84% of height with equal mm-per-unit scale
    scale_mm = min((0.90 * width_mm) / gw, (0.84 * height_mm) / gh)
    out: List[Stroke2D] = []
    for s in combined:
        mapped: Stroke2D = []
        for px, py in s:
            u = 0.5 + ((px - cx) * scale_mm) / max(width_mm, 1e-6)
            v = 0.5 + ((py - cy) * scale_mm) / max(height_mm, 1e-6)
            mapped.append((max(0.0, min(1.0, u)), max(0.0, min(1.0, v))))
        out.append(mapped)
    return out

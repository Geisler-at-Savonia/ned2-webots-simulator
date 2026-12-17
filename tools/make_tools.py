"""Draws the tools Niryo publishes no 3D model for: ../protos/meshes/large_*, adaptive_*, cup_*, magnet_*.stl

The sizes are from Niryo's data sheets of the large and the adaptive gripper, the rest is estimated from photos.
Every mesh is a pile of simple convex pieces that may overlap. Places: see controllers/ned2_pyniryo/tool.py. A jaw is
drawn for the side of positive y, with the middle of its tip's inner edge at 0; an arm along z, from 0 to its length.

Run it after changing a number here, then make_proto.py and make_view.py:  python tools/make_tools.py   (needs numpy)
"""
from math import cos, hypot, pi, sin
from pathlib import Path

import numpy as np

MESHES = Path(__file__).resolve().parents[1] / "protos" / "meshes"
MM = 0.001


def prism(outline, low, high, axis="x"):
    """A convex outline (pairs of the other two axes, in mm, counted against the clock) pulled from low to high along an axis."""
    put = {"x": lambda a, b, h: (h, a, b), "y": lambda a, b, h: (b, h, a), "z": lambda a, b, h: (a, b, h)}[axis]
    bottom, top = [put(a, b, low) for a, b in outline], [put(a, b, high) for a, b in outline]
    n, out = len(outline), []
    for k in range(1, n - 1):
        out += [(bottom[0], bottom[k + 1], bottom[k]), (top[0], top[k], top[k + 1])]
    for k in range(n):
        m = (k + 1) % n
        out += [(bottom[k], bottom[m], top[m]), (bottom[k], top[m], top[k])]
    return out


def circle(a, b, r, count=32):
    return [(a + r * cos(2 * pi * k / count), b + r * sin(2 * pi * k / count)) for k in range(count)]


def bar(one, two, r, low, high, count=12):
    """A bar with round ends between two places (y, z), in the plane of the jaws. Its ends can have different radii."""
    r1, r2 = r if isinstance(r, tuple) else (r, r)
    (a1, b1), (a2, b2) = one, two
    way = np.arctan2(b2 - b1, a2 - a1)
    tilt = np.arcsin(max(-1, min(1, (r1 - r2) / max(hypot(a2 - a1, b2 - b1), 1e-9))))
    ends = [(a2 + r2 * cos(way + t), b2 + r2 * sin(way + t)) for t in np.linspace(-pi / 2 + tilt, pi / 2 - tilt, count)]
    ends += [(a1 + r1 * cos(way + t), b1 + r1 * sin(way + t)) for t in np.linspace(pi / 2 - tilt, 3 * pi / 2 + tilt, count)]
    return prism(ends, low, high)


def chain(points, r, low, high):
    return [t for a, b in zip(points, points[1:]) for t in bar(a, b, r, low, high)]


def block(y, z, x, bevel=0.0):
    """A box from-to in each direction, with bevelled corners seen along x."""
    (y0, y1), (z0, z1), b = y, z, bevel
    outline = [(y0 + b, z0), (y1 - b, z0), (y1, z0 + b), (y1, z1 - b), (y1 - b, z1), (y0 + b, z1), (y0, z1 - b), (y0, z0 + b)] if b else \
        [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]
    return prism(outline, *x)


def turned(profile, count=48):
    """A body of revolution about z from pairs (radius, z), from its top on the axis to its bottom on the axis."""
    out = []
    at = lambda r, z, k: (r * cos(2 * pi * k / count), r * sin(2 * pi * k / count), z)
    for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
        for k in range(count):
            a, b, c, d = at(r0, z0, k), at(r0, z0, k + 1), at(r1, z1, k), at(r1, z1, k + 1)
            out += ([(a, b, d)] if r0 > 0 else []) + ([(a, d, c)] if r1 > 0 else [])
    return out


def pin(y, z, r, low, high):
    return prism(circle(y, z, r, 20), low, high)


def behind(points, r):
    """A hose or cable through places (x, z)."""
    return [tuple((y, x, z) for x, y, z in (a, c, b)) for a, b, c in chain(points, r, -r, r)]


def write(name, triangles):
    v = np.array(triangles, float) * MM
    normal = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    size = np.linalg.norm(normal, axis=1)
    v, normal = v[size > 1e-14], normal[size > 1e-14] / size[size > 1e-14, None]
    rows = np.zeros(len(v), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rows["n"], rows["v"] = normal, v
    (MESHES / f"{name}.stl").write_bytes(name.encode().ljust(80, b" ") + np.uint32(len(v)).tobytes() + rows.tobytes())
    print(f"{name}: {len(v)} triangles")


d = 28.5                                                    # the flange
# The body of both large grippers: gear box with two gears, the motor behind it, and the block that carries the inner arms
write("large_base_dark", block((-21, 21), (d + 0.5, d + 31), (-14, -5), 4) + block((-21, 21), (d + 0.5, d + 9), (-5, 8), 4)
      + block((-13, 13), (d + 5, d + 45), (-7.5, 7.5), 3) + block((-12, 12), (d + 6, d + 27), (-34, -14), 2)
      + [t for y in (-11.3, 11.3) for t in pin(y, d + 16, 11, -4, 5)]
      + [t for y in (-11.3, 11.3) for k in range(16) for t in prism([(y + 11.6 * cos(a) + 1.1 * c, d + 16 + 11.6 * sin(a) + 1.1 * s)
         for a in [2 * pi * k / 16] for c, s in ((cos(a), sin(a)), (-sin(a), cos(a)), (-cos(a), -sin(a)), (sin(a), -cos(a)))], -3, 4)])
write("large_base_metal", [t for y in (-7, 7) for t in pin(y, d + 38, 2.6, -8.1, 8.1)]
      + [t for y in (-11.3, 11.3) for a in (0.5, 2.6, 4.7) for t in pin(y + 5.5 * cos(a), d + 16 + 5.5 * sin(a), 1.6, 4, 5.6)])


def jaw(name, inner, outer, corner, tip):
    """A jaw: the triangular frame at its end, and the two joints that carry it. Places (y, z) from its tip's inner edge."""
    frame = [(2.2, -1.8), (tip, -1.8), (corner[0], corner[1]), (2.2, corner[1] + 1.5)]
    dark = chain(frame + frame[:1], 2.0, -8, 8) + bar(inner, (2.6, corner[1] + 1.5), (5.2, 2.6), -8, 8) + bar(outer, corner, (5.2, 3.6), -8, 8)
    dark += bar(inner, outer, 4.4, -8, 8) + bar((inner[0], inner[1] + 4), corner, 3.6, -8, 8)
    dark += block((0, 1.4), (-20, -0.4), (-5, 5))           # the rubber pad
    write(name + "_dark", dark)
    write(name + "_metal", [t for p in (inner, outer) for t in pin(*p, 2.6, -8.6, 8.6)])


jaw("large_jaw", (10.6, -32.4), (21.3, -49.4), (17.5, -24), 7.5)
jaw("adaptive_jaw", (6.6, -33.8), (19.0, -34.8), (17.5, -27), 6.5)


def bowed(length, bow, r, low, high, pieces=6):
    """An arm that is bowed to the outside."""
    return chain([(bow * sin(pi * k / pieces), length * k / pieces) for k in range(pieces + 1)], r, low, high)


write("large_outer_dark", bowed(45.3, 4.0, 5.6, -5.5, 5.5))
write("large_inner_dark", bowed(39.2, -1.0, 4.0, -8, -3.5) + bowed(39.2, -1.0, 4.0, 3.5, 8) + pin(0, 0, 5.4, -8, 8) + pin(0, 39.2, 5.4, -8, 8))
write("adaptive_horn_dark", bar((0, 0), (0, 25.5), (6.5, 5.4), -5.5, 5.5))
write("adaptive_outer_dark", bowed(46, 5.0, 4.2, -5.5, 5.5) + pin(0, 0, 5.4, -7.5, 7.5) + pin(0, 46, 5.4, -7.5, 7.5))
write("adaptive_inner_dark", bowed(42, 2.5, 4.0, -8, -3.5) + bowed(42, 2.5, 4.0, 3.5, 8) + pin(0, 0, 5.4, -8, 8) + pin(0, 42, 5.4, -8, 8))

# The vacuum cup: a holder with the hose, and the bellows
octagon = lambda half, b: [(-half + b, -half), (half - b, -half), (half, -half + b), (half, half - b), (half - b, half), (-half + b, half), (-half, half - b), (-half, -half + b)]
write("cup_dark", prism(octagon(13.5, 3), d + 0.5, d + 21, "z")
      + turned([(0, d + 20), (6, d + 20), (6, d + 27), (10, d + 31), (6.8, d + 34), (6.8, d + 35), (10.5, d + 40), (7.5, d + 42.5), (10, d + 44.8), (8.8, d + 44.8), (5, d + 41), (0, d + 41)]))
write("cup_light", behind([(-13, d + 11), (-21, d + 10.5), (-26, d + 6), (-28, d - 2), (-28, d - 22)], 2.6))

# The electromagnet: a holder, below it the magnet with its bright rim and core
write("magnet_dark", prism(octagon(14, 5), d + 0.5, d + 12, "z") + turned([(0, d + 11), (12.6, d + 11), (12.6, d + 25.6), (0, d + 25.6)])
      + behind([(-13, d + 7), (-20, d + 5), (-23, d - 1), (-23, d - 20)], 1.6))
write("magnet_metal", turned([(0, d + 26), (3.6, d + 26), (3.6, d + 26.6), (0, d + 26.6)])
      + turned([(11.2, d + 25), (12.8, d + 25), (12.8, d + 26.6), (11.2, d + 26.6), (11.2, d + 25)]))

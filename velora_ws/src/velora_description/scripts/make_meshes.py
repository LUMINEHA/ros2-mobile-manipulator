#!/usr/bin/env python3
"""Draw the curved Scarab body and save it as mesh files (.obj), one file per part and colour.

Run it again only after changing a shape:  python3 make_meshes.py
Coordinates: metres, in base_link (x forward, y left, z up, origin at the centre of the axle).
"""
from pathlib import Path

import numpy as np

OUT = Path(__file__).resolve().parents[1] / 'meshes'
AXLE = 0.075                                   # height of base_link above the ground

# Beetle body: a "superellipsoid", |x/A|^N + |y/B|^N + |z/H|^N = 1, above the rim plane
XC, A, B, H, N = -0.125, 0.205, 0.135, 0.135, 2.4
RIM = 0.115 - AXLE                             # widest level of the body
SPLIT = 0.053                                  # the wings start this far above RIM; below is fixed
CUT = 0.045                                    # the wings stop here, the thorax begins
WALL = 0.004


def signed_pow(v, p):
    return np.sign(v) * np.abs(v) ** p


class Mesh:
    """Triangles with one smooth normal per vertex."""

    def __init__(self):
        self.v, self.n, self.f, self.count = [], [], [], 0

    def grid(self, points, normals=None, flip=False):
        """Add a surface given as an (rows, cols, 3) array of points."""
        p = np.asarray(points, float)
        if normals is None:
            normals = np.cross(np.gradient(p, axis=0), np.gradient(p, axis=1))
        n = normals / np.maximum(np.linalg.norm(normals, axis=2, keepdims=True), 1e-12)
        if flip:
            n = -n
        r, c = p.shape[:2]
        i = np.arange(r * c).reshape(r, c)
        a, b, d, e = i[:-1, :-1], i[1:, :-1], i[1:, 1:], i[:-1, 1:]
        tris = np.concatenate([np.stack([a, b, d], -1).reshape(-1, 3),
                               np.stack([a, d, e], -1).reshape(-1, 3)])
        q, m = p.reshape(-1, 3), n.reshape(-1, 3)
        # drop flat triangles, turn the others so that they face their normals
        face = np.cross(q[tris[:, 1]] - q[tris[:, 0]], q[tris[:, 2]] - q[tris[:, 0]])
        keep = np.linalg.norm(face, axis=1) > 1e-12
        tris, face = tris[keep], face[keep]
        wrong = np.einsum('ij,ij->i', face, m[tris].sum(1)) < 0
        tris[wrong] = tris[wrong][:, ::-1]
        self.v.append(q)
        self.n.append(m)
        self.f.append(tris + self.count)
        self.count += len(q)
        return self

    def box(self, centre, size, rotation=np.eye(3)):
        for axis in range(3):
            for side in (-1, 1):
                u, w = [k for k in range(3) if k != axis]
                p = np.zeros((2, 2, 3))
                p[:, :, axis] = side
                p[:, :, u] = [[-1, -1], [1, 1]]
                p[:, :, w] = [[-1, 1], [-1, 1]]
                n = np.zeros((2, 2, 3))
                n[:, :, axis] = side
                self.grid(centre + (p * np.asarray(size) / 2) @ rotation.T, n @ rotation.T)
        return self

    def ellipsoid(self, centre, radii, steps=28):
        t, p = np.meshgrid(np.linspace(0, np.pi, steps), np.linspace(0, 2 * np.pi, 2 * steps),
                           indexing='ij')
        n = np.stack([np.cos(t), np.sin(t) * np.cos(p), np.sin(t) * np.sin(p)], -1)
        return self.grid(centre + n * radii, n / radii)

    def tube(self, path, radius, steps=12):
        path = np.asarray(path, float)
        a = np.linspace(0, 2 * np.pi, steps)
        for p, q in zip(path[:-1], path[1:]):
            d = (q - p) / np.linalg.norm(q - p)
            u = np.cross(d, [0, 0, 1.0])
            u = u / np.linalg.norm(u) if np.linalg.norm(u) > 1e-6 else np.array([1.0, 0, 0])
            ring = np.outer(np.cos(a), u) + np.outer(np.sin(a), np.cross(d, u))
            self.grid(np.stack([p + radius * ring, q + radius * ring]), np.stack([ring, ring]))
            self.ellipsoid(q, [radius] * 3, 8)
        return self

    def solid_of_strips(self, strips):
        """Closed solid: consecutive rings of points, flat-shaded between strips."""
        for a, b in zip(strips[:-1], strips[1:]):
            self.grid(np.stack([a, b]))
        return self

    def save(self, name):
        v, n = np.concatenate(self.v), np.concatenate(self.n)
        f = np.concatenate(self.f) + 1
        lines = [f'# VELORA {name}, made by make_meshes.py']
        lines += ['v %.5f %.5f %.5f' % tuple(p) for p in v]
        lines += ['vn %.4f %.4f %.4f' % tuple(p) for p in n]
        lines += ['f %d//%d %d//%d %d//%d' % (a, a, b, b, c, c) for a, b, c in f]
        OUT.mkdir(exist_ok=True)
        (OUT / f'{name}.obj').write_text('\n'.join(lines) + '\n')


def shell_point(x, angle, side, inset=0.0):
    """Body surface at length x; angle 0 = lower rim, pi/2 = top. Returns points and normals."""
    a, b, h = A - inset, B - inset, H - inset
    rho = np.maximum(1 - np.abs((x - XC) / a) ** N, 0) ** (1 / N)
    y = rho * signed_pow(np.cos(angle), 2 / N)
    z = rho * signed_pow(np.sin(angle), 2 / N)
    p = np.stack([x, side * b * y, RIM + h * z], -1)
    n = np.stack([signed_pow((x - XC) / a, N - 1) / a, side * signed_pow(y, N - 1) / b,
                  signed_pow(z, N - 1) / h], -1)
    return p, n


def patch(m, x_ends, side, low, high, inset, flip):
    """Part of the body surface between two heights above RIM. Returns its points."""
    s = np.linspace(0, 1, 60)
    x = x_ends[0] + (x_ends[1] - x_ends[0]) * (1 - np.cos(s * np.pi / 2))      # dense at the tail
    rho = np.maximum(1 - np.abs((x - XC) / (A - inset)) ** N, 1e-9) ** (1 / N)

    def angle(height):
        return np.arcsin(np.clip(height / ((H - inset) * rho), 0, 1) ** (N / 2))
    t = angle(low)[:, None] + (angle(high) - angle(low))[:, None] * np.linspace(0, 1, 32)
    p, n = shell_point(np.repeat(x[:, None], 32, 1), t, side, inset)
    m.grid(p, n, flip)
    return p


def wing(side):
    """Top of the body, from the split line up to the middle."""
    m, faces = Mesh(), []
    for inset in (0.0, WALL):
        rear = XC - (A - inset) * (1 - (SPLIT / (H - inset)) ** N) ** (1 / N)
        p = patch(m, (rear, CUT), side, SPLIT + 0.001, H, inset, inset > 0)
        p[:, :, 1] = side * np.maximum(side * p[:, :, 1], 0.0008)         # gap between the wings
        faces.append(p)
    for edge in (np.s_[:, 0], np.s_[:, -1], np.s_[-1, :]):                # close the edges
        m.grid(np.stack([faces[0][edge], faces[1][edge]]))
    m.save(f"wing_{'left' if side > 0 else 'right'}")


def hull():
    """Fixed burgundy sides under the wings."""
    m = Mesh()
    for side in (1, -1):
        faces = [patch(m, (XC - A + inset, CUT), side, 0.0, SPLIT, inset, inset > 0)
                 for inset in (0.0, WALL)]
        m.grid(np.stack([faces[0][:, -1], faces[1][:, -1]]))
    return m


def on_body(x, height, side, lift):
    """Point on the outside of the body at length x and height above the rim, raised by lift."""
    rest = 1 - np.abs((x - XC) / A) ** N - np.abs(height / H) ** N
    y = B * np.maximum(rest, 1e-9) ** (1 / N)
    p = np.stack([x, side * y, RIM + height], -1)
    n = np.stack([signed_pow((x - XC) / A, N - 1) / A, side * (y / B) ** (N - 1) / B,
                  (height / H) ** (N - 1) / H], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return p + lift * n, n


PLATE_X, PLATE_Z, PLATE_L, PLATE_H = -0.178, 0.0265, 0.168, 0.044


def plate(side):
    """Ivory name field that follows the curve of the body."""
    m, half, r = Mesh(), PLATE_L / 2, 0.012
    x = np.concatenate([-half + r * (1 - np.cos(np.linspace(0, np.pi / 2, 10))),
                        np.linspace(-half + r, half - r, 30)[1:-1],
                        half - r * (1 - np.cos(np.linspace(np.pi / 2, 0, 10)))])
    corner = np.maximum(np.abs(x) - (half - r), 0)
    top = PLATE_H / 2 - r + np.sqrt(np.maximum(r * r - corner ** 2, 0))
    u = np.linspace(-1, 1, 12)
    height = PLATE_Z + np.outer(top, u)
    m.grid(*on_body(np.repeat(x[:, None] + PLATE_X, 12, 1), height, side, 0.0022))
    ring_x = np.concatenate([x, x[::-1], x[:1]]) + PLATE_X
    ring_z = PLATE_Z + np.concatenate([top, -top[::-1], top[:1]])
    m.grid(np.stack([on_body(ring_x, ring_z, side, -0.001)[0],
                     on_body(ring_x, ring_z, side, 0.0022)[0]]))
    m.save(f"plate_{'left' if side > 0 else 'right'}")


def letters():
    """V E' L O R A as strokes: lists of (x, z) points in a 1-high letter box, and widths."""
    a = np.linspace(0, 2 * np.pi, 41)
    bowl = np.linspace(np.pi / 2, -np.pi / 2, 15)
    ring = np.stack([0.40 + 0.33 * np.cos(a), 0.5 + 0.43 * np.sin(a)], 1)
    half = np.stack([0.36 + 0.21 * np.cos(bowl), 0.70 + 0.23 * np.sin(bowl)], 1)
    return [([[(0.04, 1), (0.36, 0)], [(0.36, 0), (0.68, 1)]], 0.72),
            ([[(0.07, 0), (0.07, 1)], [(0.07, 0.93), (0.54, 0.93)], [(0.07, 0.5), (0.48, 0.5)],
              [(0.07, 0.07), (0.54, 0.07)], [(0.24, 1.10), (0.42, 1.28)]], 0.58),
            ([[(0.07, 0), (0.07, 1)], [(0.07, 0.07), (0.52, 0.07)]], 0.55),
            ([ring], 0.80),
            ([[(0.07, 0), (0.07, 1)], [(0.07, 0.93), (0.36, 0.93)], half,
              [(0.07, 0.47), (0.36, 0.47)], [(0.32, 0.47), (0.62, 0)]], 0.65),
            ([[(0.02, 0), (0.36, 1)], [(0.36, 1), (0.70, 0)], [(0.14, 0.30), (0.58, 0.30)]], 0.72)]


def name(side):
    m, size, gap, w = Mesh(), 0.0265, 0.22, 0.16
    glyphs = letters()
    total = sum(g[1] for g in glyphs) + gap * (len(glyphs) - 1)
    pen = -total / 2
    for strokes, advance in glyphs:
        for stroke in strokes:
            s = np.asarray(stroke, float)
            if len(s) == 2:
                s = s[0] + np.linspace(0, 1, 9)[:, None] * (s[1] - s[0])
            d = np.gradient(s, axis=0)
            if np.allclose(s[0], s[-1]):
                d[0] = d[-1] = s[1] - s[-2]
            d /= np.linalg.norm(d, axis=1, keepdims=True)
            across = np.stack([-d[:, 1], d[:, 0]], 1) * w / 2
            quad = np.stack([s - across, s + across], 1)
            # read left to right when standing beside the robot
            x = PLATE_X - side * (pen + quad[:, :, 0]) * size
            z = PLATE_Z - 0.0155 + quad[:, :, 1] * size
            m.grid(*on_body(x, z, side, 0.0032))
        pen += advance + gap
    m.save(f"name_{'left' if side > 0 else 'right'}")


def belly():
    """Open tub under the wings. Its flat floor carries the arm."""
    m, a = Mesh(), np.linspace(0, 2 * np.pi, 121)

    def ring(scale, z):
        e = 2 / N
        x = XC + scale * A * signed_pow(np.cos(a), e)
        return np.stack([np.minimum(x, CUT + 0.03), scale * B * signed_pow(np.sin(a), e),
                         np.full_like(a, z - AXLE)], 1)
    centre = np.tile([XC, 0, 0.0], (len(a), 1))
    low, floor = centre.copy(), centre.copy()
    low[:, 2], floor[:, 2] = 0.055 - AXLE, 0.103 - AXLE
    m.solid_of_strips([low, ring(0.84, 0.055), ring(0.95, 0.070), ring(1.0, 0.092),
                       ring(1.0, 0.114), ring(0.955, 0.114), ring(0.955, 0.103), floor])
    m.save('belly')


def front_profile(x, grow=0.0):
    """Half-width scale of the thorax: starts at the wing cut and closes towards the head."""
    start = (1 - abs((CUT - XC) / A) ** N) ** (1 / N)
    t = np.clip((x - CUT) / 0.075, 0, 1)
    return start * (1 - t ** 2.4) ** (1 / 2.4) + grow


def thorax_surface(x, grow=0.0):
    x, a = np.meshgrid(x, np.linspace(0, 2 * np.pi, 81), indexing='ij')
    rho = front_profile(x, grow)
    z = signed_pow(np.sin(a), 2 / N)
    return np.stack([x, B * rho * signed_pow(np.cos(a), 2 / N),
                     RIM + np.where(z > 0, H, 0.075) * rho * z], -1)


def head():
    s = np.linspace(0, 1, 30)
    m = Mesh().grid(thorax_surface(CUT + 0.0015 + 0.0735 * np.sin(s * np.pi / 2)), flip=True)
    back = thorax_surface(np.array([CUT + 0.0015]))[0]
    m.grid(np.stack([np.tile(back.mean(0), (len(back), 1)), back]))
    m.ellipsoid([0.128, 0, 0.052], [0.046, 0.052, 0.040])
    m.save('head_charcoal')
    ivory = Mesh().grid(thorax_surface(np.linspace(CUT + 0.012, CUT + 0.024, 6), 0.012), flip=True)
    for y in (-0.034, 0.034):
        ivory.ellipsoid([0.156, y, 0.064], [0.013, 0.012, 0.013], 16)
    ivory.save('head_ivory')
    silver, tips = Mesh(), hull()
    for y in (-1, 1):
        silver.tube([[0.140, y * 0.022, 0.085], [0.180, y * 0.072, 0.122], [0.212, y * 0.112, 0.128]],
                    0.0024)
        tips.ellipsoid([0.212, y * 0.112, 0.128], [0.007] * 3, 12)
        fender(tips, y)
    silver.save('head_silver')
    tips.save('body_burgundy')


def fender(m, side):
    a = np.radians(np.linspace(8, 176, 50))

    def arc(r, y):
        return np.stack([r * np.cos(a), np.full_like(a, side * y), r * np.sin(a)], 1)
    strips = [arc(0.080, 0.143), arc(0.086, 0.143), arc(0.088, 0.150), arc(0.088, 0.187),
              arc(0.086, 0.194), arc(0.080, 0.194), arc(0.080, 0.143)]
    m.solid_of_strips(strips)
    # brackets to the belly, below the wing rim
    m.box(np.array([0.080, side * 0.112, 0.026]), [0.014, 0.072, 0.010])
    m.box(np.array([-0.080, side * 0.136, 0.026]), [0.014, 0.024, 0.010])


def wheel():
    """Silver ring and five spokes, standing proud of both faces of the tyre."""
    m, a = Mesh(), np.linspace(0, 2 * np.pi, 61)

    def ring(r, y):
        return np.stack([r * np.cos(a), np.full_like(a, y), r * np.sin(a)], 1)
    y = 0.0225
    m.solid_of_strips([ring(0.044, -y), ring(0.051, -y), ring(0.051, y), ring(0.044, y),
                       ring(0.044, -y)])
    for k in range(5):
        t = 2 * np.pi * k / 5
        r = np.array([[np.cos(t), 0, -np.sin(t)], [0, 1, 0], [np.sin(t), 0, np.cos(t)]])
        m.box(r @ np.array([0.024, 0, 0]), [0.046, 2 * y - 0.001, 0.010], r)
    m.save('wheel_silver')


if __name__ == '__main__':
    for s in (1, -1):
        wing(s)
        plate(s)
        name(s)
    belly()
    head()
    wheel()
    print('\n'.join(f'{p.name}: {p.stat().st_size // 1024} kB' for p in sorted(OUT.glob('*.obj'))))

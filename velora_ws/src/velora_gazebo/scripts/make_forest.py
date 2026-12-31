#!/usr/bin/env python3
"""Makes the forest scenery (meshes and textures) in velora_gazebo/models/forest.

Only needed after changing the scenery:  python3 make_forest.py
Everything here is decoration. The shapes that can be touched are in worlds/forest_world.sdf.
"""
import os

import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter, map_coordinates

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'forest')
rng = np.random.default_rng(7)

START, TARGET, DELIVERY = 0.0, 2.0, -0.65         # x positions along the path
# x, y, trunk radius. The first six have a collision shape in the world file.
TREES = [(-1.35, 1.75, .19), (.30, 2.05, .17), (1.75, 1.70, .20), (3.35, 1.45, .22), (-2.9, .95, .23),
         (4.3, -.6, .22), (-.55, 3.3, .24), (1.1, 3.5, .22), (2.7, 3.1, .24), (-2.4, 3.2, .22),
         (-4.3, 2.3, .27), (4.7, 2.9, .27), (.3, 5.2, .28), (-1.7, 5.4, .28), (2.1, 5.3, .28),
         (-4.2, -1.6, .25), (4.0, -3.6, .25), (-2.6, -4.4, .27), (1.0, -5.2, .27), (3.9, 5.6, .3),
         (-3.9, 5.0, .3), (6.3, 1.2, .3), (-6.2, .2, .3)]

# ---------------------------------------------------------------- noise and colours
LATTICE = rng.random((64, 64))


def noise(x, y, scale):
    x, y = np.broadcast_arrays(x, y)
    points = [y.ravel() * scale + 20, x.ravel() * scale + 20]
    return map_coordinates(LATTICE, points, order=1, mode='grid-wrap').reshape(x.shape)


def fbm(x, y, scale):
    return .55 * noise(x, y, scale) + .28 * noise(x, y, scale * 2.1) + .17 * noise(x, y, scale * 4.3)


def rgb(code):
    return np.array([int(code[i:i + 2], 16) for i in (1, 3, 5)], float)


def blend(a, b, t):
    t = np.clip(t, 0, 1)[..., None]
    a = rgb(a) if isinstance(a, str) else a
    b = rgb(b) if isinstance(b, str) else b
    return a * (1 - t) + b * t


def save(name, picture):
    Image.fromarray(np.clip(picture, 0, 255).astype(np.uint8)).save(os.path.join(OUT, name), optimize=True)


# One small picture holds every plant colour: one line per material, from dark to light
RAMPS = dict(grass=('#2c5a18', '#a9cf52'), fern=('#2b6a22', '#a2d650'), leaf=('#376c20', '#bfe266'),
             dry=('#6e3a1c', '#d99a44'), red=('#8e1712', '#ea3a2c'), cream=('#a99a7c', '#fff7e8'),
             tan=('#9c5f2a', '#efb767'), stone=('#6f6e66', '#dcd7c8'), twig=('#432d1b', '#cda468'),
             nut=('#8a4c17', '#e09a48'), cap=('#4a3018', '#96704a'), wood=('#a87c48', '#f0d6a8'),
             bark=('#2e2118', '#8b6a4b'), moss=('#48691f', '#9cbc48'), yellow=('#d79a17', '#ffe26a'))
ROW = {name: 1 - (i + .5) / 16 for i, name in enumerate(RAMPS)}


def make_palette():
    picture = np.zeros((512, 256, 3))
    for i, (dark, light) in enumerate(RAMPS.values()):
        picture[i * 32:(i + 1) * 32] = blend(dark, light, np.linspace(0, 1, 256))[None]
    save('plants.png', picture)


# ---------------------------------------------------------------- mesh building
class Mesh:
    def __init__(self):
        self.v, self.n, self.t, self.f, self.count = [], [], [], [], 0

    def add(self, v, n, t, f, both_sides=False):
        f = np.asarray(f) + self.count
        self.v.append(v)
        self.n.append(n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9))
        self.t.append(t)
        self.f.append(np.vstack([f, f[:, ::-1]]) if both_sides else f)
        self.count += len(v)

    def paint(self, v, n, f, colour, shade, both_sides=False):
        """Add a part that takes its colour from one line of plants.png."""
        shade = np.clip(np.broadcast_to(shade, len(v)), .02, .98)
        self.add(v, n, np.column_stack([shade, np.full(len(v), ROW[colour])]), f, both_sides)

    def copies(self, v, n, f, colour, shade, turn, place, both_sides=True):
        """Many copies of one small part: turn is (k,3,3), place is (k,3), shade is (k,points)."""
        k, p = len(place), len(v)
        faces = (np.asarray(f)[None] + (np.arange(k) * p)[:, None, None]).reshape(-1, 3)
        self.paint((np.einsum('kij,pj->kpi', turn, v) + place[:, None]).reshape(-1, 3),
                   np.einsum('kij,pj->kpi', turn, n).reshape(-1, 3) if n.ndim == 2 else n.reshape(-1, 3),
                   faces, colour, np.asarray(shade).reshape(-1), both_sides)

    def write(self, name, picture='plants.png', digits=3, glow=False):
        v, n, t, f = (np.vstack(a) for a in (self.v, self.n, self.t, self.f))
        with open(os.path.join(OUT, name), 'w') as out:
            out.write('# VELORA forest, made by make_forest.py\n'
                      f'mtllib {name[:-4]}.mtl\nusemtl {name[:-4]}\n')
            np.savetxt(out, v, 'v %.{0}f %.{0}f %.{0}f'.format(digits))
            np.savetxt(out, t, 'vt %.4f %.4f')
            np.savetxt(out, n, 'vn %.2f %.2f %.2f')
            np.savetxt(out, np.repeat(f + 1, 3, axis=1), 'f %d/%d/%d %d/%d/%d %d/%d/%d')
        # The picture is given here and not in the world file: Gazebo's 'ogre' engine
        # would treat it as transparent there, and draw objects through each other
        light = 'Ka 0 0 0\nKd 0 0 0\nKe 1 1 1' if glow else 'Ka 1 1 1\nKd 1 1 1'
        with open(os.path.join(OUT, name[:-4] + '.mtl'), 'w') as out:
            out.write(f'newmtl {name[:-4]}\n{light}\nKs 0 0 0\nd 1\nillum 1\nmap_Kd {picture}\n')
        print(f'{name}: {len(f)} triangles')


def normals(v, f):
    n = np.zeros_like(v)
    face = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    for i in range(3):
        np.add.at(n, f[:, i], face)
    return n


def grid_faces(rows, columns):
    """Faces of a surface given as rows of points; every row closes on itself."""
    r, c = np.meshgrid(np.arange(rows - 1), np.arange(columns), indexing='ij')
    a, b = r * columns + c, r * columns + (c + 1) % columns
    return np.vstack([np.stack([a, b, b + columns], -1).reshape(-1, 3),
                      np.stack([a, b + columns, a + columns], -1).reshape(-1, 3)])


def turned(profile, sides=24):
    """Surface of revolution from (radius, height) points listed from bottom to top."""
    p = np.asarray(profile, float)
    a = np.arange(sides) / sides * 2 * np.pi
    v = np.stack([p[:, :1] * np.cos(a), p[:, :1] * np.sin(a), np.repeat(p[:, 1:], sides, 1)], -1).reshape(-1, 3)
    f = grid_faces(len(p), sides)
    return v, normals(v, f), f


def rotation(yaw, pitch, roll=0.0):
    yaw, pitch, roll = np.broadcast_arrays(yaw, pitch, roll)
    cy, sy, cp, sp, cr, sr = (g(a) for a in (yaw, pitch, roll) for g in (np.cos, np.sin))
    return np.stack([np.stack([cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], -1),
                     np.stack([sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], -1),
                     np.stack([-sp, cp * sr, cp * cr], -1)], -2)


LEAF_V = np.array([[0, 0, 0], [.45, -.27, .10], [.5, 0, .04], [.45, .27, .10], [1, 0, -.02]])
LEAF_F = [[0, 1, 2], [0, 2, 3], [1, 4, 2], [2, 4, 3]]
UP = np.array([0, 0, 1.0])


def leaves(mesh, place, size, yaw, pitch, roll, colour, tone, width=1.0):
    k = len(place)
    turn = rotation(yaw, pitch, roll) * np.broadcast_to(size, k)[:, None, None]
    n = np.einsum('kij,j->ki', turn, UP)
    n = n * np.sign(n[:, 2:] + 1e-6) / np.linalg.norm(n, axis=1, keepdims=True) + [0, -.25, .5]
    shade = np.asarray(tone)[:, None] + np.array([-.12, 0, -.1, .06, .1])
    mesh.copies(LEAF_V * [1, width, 1], np.repeat(n[:, None], 5, 1), LEAF_F, colour, shade, turn, place)


# ---------------------------------------------------------------- ground
def clear_path(x, y):
    """0 on the path, 1 in the grass. The path is wide enough for the robot to turn at both ends."""
    d = np.abs(y) - .47
    for centre, radius in ((START, .62), (TARGET, .66), (DELIVERY, .5)):
        d = np.minimum(d, np.hypot(x - centre, y) - radius)
    d = np.where(x > 2.2, np.maximum(d, np.hypot(np.maximum(x - 2.2, 0), y) - .75), d)
    return np.clip((d + .16 * (fbm(x, y, 2.3) - .5)) / .14, 0, 1)


def height(x, y):
    """Exactly flat where the robot drives, gentle hills further away."""
    far = np.maximum(0, np.maximum(np.abs(y) - .95, np.maximum(x - 3.2, -x - 1.9)))
    return far * .07 + np.minimum(1, far) * .32 * (fbm(x + 40, y, .7) - .25)


SIZE = 14.0


def spread(s):
    """Puts more ground detail around the robot than far away."""
    return SIZE * (.24 * s + .76 * s ** 3)


def make_ground():
    s = np.linspace(-1, 1, 161)
    sx, sy = np.meshgrid(s, s)
    x, y = spread(sx).ravel() + .8, spread(sy).ravel()
    v = np.column_stack([x, y, height(x, y)])
    i = np.arange(160 * 161).reshape(160, 161)[:, :160].ravel()
    f = np.vstack([np.column_stack([i, i + 1, i + 162]), np.column_stack([i, i + 162, i + 161])])
    m = Mesh()
    m.add(v, normals(v, f), np.column_stack([(sx.ravel() + 1) / 2, (sy.ravel() + 1) / 2]), f)
    m.write('ground.obj', 'ground.png')

    p = 2048
    q = (np.arange(p) + .5) / p * 2 - 1
    x, y = np.meshgrid(spread(q) + .8, spread(-q))
    grass = blend('#4a6a24', '#93ae46', 1.7 * fbm(x, y, 3.0) - .35)
    grass = blend(grass, '#7a5a30', 2.2 * fbm(x + 9, y, 1.7) - 1.25)
    earth = blend('#7d5d3c', '#bb9462', 1.8 * fbm(x, y, 2.6) - .4)
    earth *= (.86 + .28 * noise(x, y, 45))[..., None]
    earth = blend(earth, '#d8cbb0', (noise(x + 3, y, 60) - .93) * 12)              # tiny stones
    picture = blend(earth, grass, clear_path(x, y)) * (.9 + .2 * noise(x, y, 23))[..., None]
    for centre, colour, strength in ((START, '#F1E8E5', .85), (TARGET, '#641E35', .85)):
        d = np.hypot(x - centre, y)
        ring = np.clip(1.6 - np.abs(d - .40) / .009, 0, 1) + .22 * (d < .40)
        picture = blend(picture, colour, ring * strength * (.75 + .4 * noise(x, y, 30)))
    light = np.clip((fbm(x + 5, y + 2, 1.25) - .43) * 7, 0, 1)                     # sun through the leaves
    picture *= (.80 + .34 * light)[..., None] * np.array([1.03, 1.0, .93])
    save('ground.png', picture)


# ---------------------------------------------------------------- trees
def make_trees():
    m, rings, sides, top = Mesh(), 26, 28, 5.2
    z = top * np.linspace(0, 1, rings) ** 1.7
    a = np.arange(sides + 1) / sides * 2 * np.pi
    for x, y, r in TREES:
        phase, lean = rng.uniform(0, 9), rng.uniform(-.06, .06, 2)
        A, Z = np.meshgrid(a, z)
        roots = np.exp(-Z / (r * 1.2)) * (.55 + .42 * np.sin(5 * A + phase) + .2 * np.sin(3 * A + 2 * phase))
        rad = r * (1 - .32 * Z / top) * (1 + .7 * roots + .05 * np.sin(9 * A + phase + Z))
        v = np.stack([x + rad * np.cos(A) + lean[0] * Z, y + rad * np.sin(A) + lean[1] * Z,
                      height(np.array(x), np.array(y)) - .06 + Z], -1).reshape(-1, 3)
        i = (np.arange(rings - 1)[:, None] * (sides + 1) + np.arange(sides)).ravel()
        f = np.vstack([np.column_stack([i, i + 1, i + sides + 2]), np.column_stack([i, i + sides + 2, i + sides + 1])])
        n = np.stack([np.cos(A), np.sin(A), .25 * np.exp(-Z / .2)], -1).reshape(-1, 3) + .6 * np.nan_to_num(
            normals(v, f) / np.maximum(np.linalg.norm(normals(v, f), axis=1, keepdims=True), 1e-9))
        m.add(v, n, np.column_stack([(A / np.pi + phase).ravel(), (Z / top).ravel()]), f)
    m.write('trees.obj', 'bark.png')

    h, w = 1024, 512
    raw = rng.random((h, w))
    ridge = gaussian_filter(raw, (26, 3), mode='wrap')
    fine = gaussian_filter(raw[::-1], (7, 1.2), mode='wrap')
    ridge, fine = ((q - q.min()) / np.ptp(q) for q in (ridge, fine))
    bark = blend('#30231a', '#94714f', 1.9 * (.7 * ridge + .3 * fine) - .45)
    level = (1 - (np.arange(h) + .5) / h)[:, None] * top
    patches = gaussian_filter(rng.random((h, w)), (16, 14), mode='wrap')
    patches = (patches - patches.min()) / np.ptp(patches)
    green = blend('#4c6c22', '#a3c04a', ridge * .7 + fine * .4)
    save('bark.png', blend(bark, green, (patches - .47) * 5 * np.exp(-level * .75) + (.22 - level) * 3))


def make_leaves():
    m = Mesh()
    near = [(x, y, r) for x, y, r in TREES if y > 1.2]
    place, tone = [], []
    for x, y, r in near:                                        # branches high in the trees
        for _ in range(5):
            c = np.array([x, y, 0]) + [*rng.uniform(-1.0, 1.0, 2), rng.uniform(2.0, 3.6)]
            d = rng.normal(size=(80, 3)) * [.34, .34, .2]
            place.append(c + d)
            tone.append(.5 + .9 * d[:, 2] + rng.uniform(-.2, .25, 80))
    for _ in range(26):                                         # bushes between the trunks
        x, y = rng.uniform(-5, 6), rng.uniform(2.3, 5.5)
        d = rng.normal(size=(100, 3)) * [.32, .3, .22]
        c = np.array([x, y, height(np.array(x), np.array(y)) + .38])
        p = c + d
        p[:, 2] = np.maximum(p[:, 2], .1)
        place.append(p)
        tone.append(.42 + .8 * d[:, 2] + rng.uniform(-.2, .25, 100))
    place, tone = np.vstack(place), np.concatenate(tone)
    k = len(place)
    leaves(m, place, rng.uniform(.09, .17, k), rng.uniform(0, 6.3, k), rng.uniform(-.5, .9, k),
           rng.uniform(-.7, .7, k), 'leaf', tone, 1.1)
    m.write('leaves.obj')


# ---------------------------------------------------------------- small plants
def make_grass():
    m, k = Mesh(), 26000
    x, y = .8 + rng.normal(0, 2.3, k), rng.normal(.5, 1.9, k)
    keep = (clear_path(x, y) > .75) & (fbm(x + 3, y, 1.4) > .36) & (np.abs(x) < 8) & (y > -1.75)
    x, y = x[keep][:12500], y[keep][:12500]
    k = len(x)
    tall = rng.uniform(.05, .13, k) * np.where(y > 0, 1.25, .85)
    v = np.array([[0, -.5, 0], [0, .5, 0], [.10, -.36, .55], [.10, .36, .55], [.38, 0, 1]])
    scale = np.stack([tall, rng.uniform(.005, .009, k), tall], -1)
    turn = rotation(rng.uniform(0, 6.3, k), rng.uniform(-.2, .3, k)) * scale[:, None, :]
    place = np.column_stack([x, y, height(x, y) - .004])
    tone = rng.uniform(-.12, .22, k)[:, None] + np.array([.12, .12, .5, .5, .85])
    n = np.repeat(np.array([[0, -.35, 1.0]]), 5, 0)
    m.copies(v, np.repeat(n[None], k, 0), [[0, 1, 3], [0, 3, 2], [2, 3, 4]], 'grass', tone, turn, place)
    m.write('grass.obj')


def fern(m, x, y, size):
    fronds, pairs = 10, 17
    f, k, side = (a.ravel() for a in np.meshgrid(np.arange(fronds), np.arange(pairs), [-1, 1], indexing='ij'))
    a = f / fronds * 2 * np.pi + rng.uniform(-.2, .2, fronds)[f]
    long = size * rng.uniform(.75, 1.15, fronds)[f]
    t = (k + 1.5) / (pairs + 1)
    place = np.column_stack([x + np.cos(a) * long * t * .95, y + np.sin(a) * long * t * .95,
                             height(np.array(x), np.array(y)) + long * (1.15 * t - t * t) + .01])
    w = size * .27 * np.sin(np.pi * np.minimum(1, t * .86 + .14)) + .006
    leaves(m, place, w, a + side * 1.15, np.arctan((2 * t - 1.15) / .95) * .6, 0, 'fern',
           .25 + .5 * t + rng.uniform(-.08, .12, len(t)), .62)


def mushroom(m, x, y, tall, r, colour, dots=0):
    base = np.array([x, y, float(height(np.array(x), np.array(y)))])
    v, n, f = turned([(r * .36, 0), (r * .27, tall * .3), (r * .22, tall * .85), (r * .26, tall)], 12)
    m.paint(v + base, n, f, 'cream', .45 + .4 * v[:, 2] / tall)
    v, n, f = turned([(r * .24, tall - r * .02), (r * .97, tall - r * .12)], 20)
    m.paint(v + base, -np.abs(n) * [0, 0, 1], f, 'cream', .3, True)
    t = np.linspace(np.pi / 2, .02, 8)
    v, n, f = turned(np.column_stack([r * np.sin(t), tall - r * .12 + .62 * r * np.cos(t)]), 20)
    m.paint(v + base, n, f, colour, .45 + .5 * (v[:, 2] - tall) / (r * .5))
    for i in range(dots):
        t, a, s = np.arccos(1 - (i + .6) / dots * .85), i * 2.4, r * rng.uniform(.07, .13)
        c = np.array([r * np.sin(t) * np.cos(a), r * np.sin(t) * np.sin(a), .62 * r * np.cos(t)])
        out = c / [1, 1, .38]
        out /= np.linalg.norm(out)
        u = np.cross(out, [.3, .9, .1])
        u /= np.linalg.norm(u)
        w, q = np.cross(out, u), np.arange(7) / 7 * 2 * np.pi
        p = c + base + [0, 0, tall - r * .12] + s * (np.outer(np.cos(q), u) + np.outer(np.sin(q), w)) + out * r * .012
        p = np.vstack([p, c + base + [0, 0, tall - r * .12] + out * s * .4])
        m.paint(p, np.repeat(out[None], 8, 0), [[j, (j + 1) % 7, 7] for j in range(7)], 'cream', .97, True)


def stone(m, x, y, s, moss=True):
    t, a = np.meshgrid(np.linspace(np.pi, 0, 11), np.arange(16) / 16 * 2 * np.pi, indexing='ij')
    d = np.stack([np.sin(t) * np.cos(a), np.sin(t) * np.sin(a), np.cos(t)], -1).reshape(-1, 3)
    o = rng.uniform(0, 30)
    v = d * (.75 + .5 * noise(d[:, 0] + o, d[:, 1] + d[:, 2], 1.4))[:, None] * [1.2, .95, .72] * s
    f = grid_faces(11, 16)
    n = normals(v, f)
    n[:16], n[-16:] = [0, 0, -1], [0, 0, 1]
    v = v + [x, y, float(height(np.array(x), np.array(y))) + s * .25]
    up = n[:, 2] / np.maximum(np.linalg.norm(n, axis=1), 1e-9)
    green = moss & (up[f].mean(1) > .55)
    tone = .3 + .3 * up + .35 * noise(d[:, 0] * 2 + o, d[:, 1] * 2 + d[:, 2], 1.7)
    m.paint(v, n, f[~green], 'stone', tone)
    if green.any():
        m.paint(v, n, f[green], 'moss', tone)


def make_plants():
    m = Mesh()
    for x, y, s in ((-1.75, 1.15, .40), (-.75, 1.25, .42), (.75, 1.35, .44), (1.35, 1.12, .36), (2.45, 1.25, .42),
                    (3.2, .9, .36), (-2.3, .55, .34), (-.2, 1.9, .45), (1.1, 2.3, .5), (2.4, 2.2, .5),
                    (-1.9, 2.4, .5), (3.4, -.95, .36), (-2.2, -.95, .34), (3.9, 2.1, .5)):
        fern(m, x, y, s)
    for x, y, h, r, c, dots in ((-1.12, .88, .14, .08, 'red', 14), (-1.27, .80, .085, .05, 'red', 10),
                                (.42, .95, .12, .07, 'red', 13), (.55, .87, .07, .042, 'red', 9),
                                (1.18, .86, .10, .065, 'tan', 0), (1.30, .80, .065, .042, 'tan', 0),
                                (2.95, .82, .13, .075, 'red', 14), (2.82, .92, .08, .05, 'red', 10),
                                (-1.75, -.72, .09, .055, 'tan', 0), (3.05, -.75, .08, .05, 'red', 10)):
        mushroom(m, x, y, h, r, c, dots)
    for x, y, s in ((-.28, 1.0, .13), (-.08, 1.1, .08), (1.95, 1.08, .15), (2.13, 1.0, .08), (3.15, .35, .13),
                    (-1.75, .62, .1), (-1.6, -.78, .08), (3.2, -.5, .1)):
        stone(m, x, y, s)
    k = 0
    while k < 95:                                               # small stones along the path
        x, y = rng.uniform(-1.5, 3.1), rng.uniform(-1, 1)
        if .15 < clear_path(np.array(x), np.array(y)) < .85:
            stone(m, x, y, rng.uniform(.012, .03), False)
            k += 1
    x, y = .8 + rng.normal(0, 1.9, 900), rng.normal(.4, 1.5, 900)     # dry leaves on the grass
    keep = (clear_path(x, y) > .4) & (y > -1.7)
    x, y = x[keep], y[keep]
    k = len(x)
    leaves(m, np.column_stack([x, y, height(x, y) + .012]), rng.uniform(.03, .06, k), rng.uniform(0, 6.3, k),
           rng.uniform(-.3, .3, k), rng.uniform(-.3, .3, k), 'dry', rng.uniform(.1, .9, k), 1.2)
    for _ in range(34):                                         # small flowers
        x, y = rng.uniform(-2, 3.4), rng.uniform(.72, 1.7)
        if clear_path(np.array(x), np.array(y)) < .9:
            continue
        h, a = rng.uniform(.07, .14), np.arange(8) / 8 * 2 * np.pi
        c = np.array([x, y, float(height(np.array(x), np.array(y)))])
        v, n, f = turned([(.0025, 0), (.002, h)], 5)
        m.paint(v + c, n, f, 'grass', .5)
        top = np.repeat((c + [0, 0, h])[None], 8, 0)
        leaves(m, top, .026, a, np.full(8, -.35), 0, 'cream', np.full(8, .9), .8)
        v, n, f = turned([(.008, 0), (.006, .005), (.0002, .007)], 7)
        m.paint(v + c + [0, 0, h], n, f, 'yellow', .6)
    m.write('plants.obj')


# ---------------------------------------------------------------- stumps, nest and acorn
def stump(m, r, tall, foot):
    a = np.arange(40) / 40 * 2 * np.pi
    A, Z = np.meshgrid(a, tall * np.linspace(0, 1, 17) ** 1.3, indexing='xy')
    grain = noise(np.cos(A) * 3, np.sin(A) * 3 + Z * 4, 2.2)
    rad = r * (.94 + .06 * grain) + (foot - r) * np.exp(-Z / (tall * .12)) * (.6 + .4 * np.sin(5 * A))
    v = np.stack([rad * np.cos(A), rad * np.sin(A), Z], -1).reshape(-1, 3)
    f = grid_faces(17, 40)
    mid = v[f].mean(1)
    mossy = mid[:, 2] < tall * (1.5 * noise(np.arctan2(mid[:, 1], mid[:, 0]) * 2 + 7, mid[:, 2] * 9, 1) - .35)
    m.paint(v, normals(v, f), f[~mossy], 'bark', .15 + .85 * grain.ravel())
    m.paint(v, normals(v, f), f[mossy], 'moss', .2 + .6 * grain.ravel())
    rings = 15                                                  # year rings on the cut
    q = np.linspace(.001, 1, rings)[::-1]
    v = np.stack([np.outer(q, rad[-1] * np.cos(a)), np.outer(q, rad[-1] * np.sin(a)), np.full((rings, 40), tall)], -1)
    m.paint(v.reshape(-1, 3), np.repeat(UP[None], rings * 40, 0), grid_faces(rings, 40), 'wood',
            np.repeat(np.where(np.arange(rings) % 2, .35, .8), 40), True)


def make_stands():
    m = Mesh()
    stump(m, .031, .18, .046)
    m.write('stump.obj', digits=4)
    m = Mesh()
    stump(m, .068, .18, .080)
    k = 330                                                     # the nest: a low ring of twigs
    a, q = rng.uniform(0, 2 * np.pi, k), rng.uniform(0, 1, k)
    r = .058 + .010 * np.sin(np.pi * q) * rng.uniform(-1, 1, k)
    long = rng.uniform(.030, .055, k)
    v = np.array([[-.5, 0, 1], [-.5, .87, -.5], [-.5, -.87, -.5], [.5, 0, .6], [.5, .5, -.3], [.5, -.5, -.3]])
    f = [[0, 3, 4], [0, 4, 1], [1, 4, 5], [1, 5, 2], [2, 5, 3], [2, 3, 0]]
    turn = rotation(a + np.pi / 2 + rng.uniform(-.35, .35, k), rng.uniform(-.22, .22, k))
    turn = turn * np.stack([long, np.full(k, .0014), np.full(k, .0014)], -1)[:, None, :]
    place = np.column_stack([r * np.cos(a), r * np.sin(a), .182 + .020 * q])
    n = np.stack([np.cos(a) * .4, np.sin(a) * .4, .4 + q], -1)
    m.copies(v, np.repeat(n[:, None], 6, 1), f, 'twig',
             np.repeat((.15 + .5 * q + rng.uniform(-.1, .35, k))[:, None], 6, 1), turn, place)
    m.write('nest.obj', digits=4)


def make_acorn():
    """4 cm wide, like the test cube. Its centre is the point the gripper aims at."""
    m = Mesh()
    v, n, f = turned([(.0003, -.020), (.004, -.0185), (.010, -.0155), (.0155, -.009), (.0188, -.001),
                      (.0196, .006), (.019, .011)], 28)
    m.paint(v, n, f, 'nut', .35 + .3 * np.clip(v[:, 0] * 25 - v[:, 1] * 25 + .5, 0, 1) + .25 * (v[:, 2] + .02) / .03)
    t = np.linspace(np.pi / 2, .03, 9)
    v, n, f = turned([(.0190, .0075), *np.column_stack([.0208 * np.sin(t), .009 + .017 * np.cos(t)])], 28)
    m.paint(v, n, f, 'cap', .3)
    ball_v, ball_n, ball_f = turned([(.0001, -1), (.8, -.5), (.8, .5), (.0001, 1)], 6)
    k = np.arange(130)
    t, a = np.arccos(1 - (k + .5) / 130), k * 2.39996
    place = np.column_stack([.0205 * np.sin(t) * np.cos(a), .0205 * np.sin(t) * np.sin(a), .009 + .0168 * np.cos(t)])
    m.copies(ball_v, ball_n, ball_f, 'cap', np.repeat((.5 + .4 * (k % 3) / 2)[:, None], len(ball_v), 1),
             np.repeat(np.eye(3)[None] * .0019, 130, 0), place, False)
    v, n, f = turned([(.0024, .024), (.0016, .036), (.0002, .037)], 8)
    m.paint(v, n, f, 'cap', .15)
    m.write('acorn.obj', digits=5)


# ---------------------------------------------------------------- background
def make_backdrop():
    """A painted forest on a large dome around the scene."""
    rows, sides, r = 14, 48, 13.0
    e = np.linspace(-.12, np.pi / 2, rows)
    a = np.arange(sides + 1) / sides * 2 * np.pi
    A, E = np.meshgrid(a, e)
    v = np.stack([.8 + r * np.cos(E) * np.cos(A), r * np.cos(E) * np.sin(A), r * np.sin(E)], -1).reshape(-1, 3)
    i = (np.arange(rows - 1)[:, None] * (sides + 1) + np.arange(sides)).ravel()
    f = np.vstack([np.column_stack([i, i + sides + 2, i + 1]), np.column_stack([i, i + sides + 1, i + sides + 2])])
    m = Mesh()
    m.add(v, np.array([.8, 0, 0]) - v, np.column_stack([4 * A.ravel() / (2 * np.pi), np.sin(np.maximum(E, 0)).ravel()]), f)
    m.write('backdrop.obj', 'backdrop.png', glow=True)
    w, h = 2048, 1024
    up = 1 - (np.arange(h) + .5) / h
    X, U = np.meshgrid(np.arange(w), up)
    picture = blend('#e9efb6', '#cfe3b4', U * 2.2)
    picture = blend(picture, '#b9d8d6', (U - .45) * 2)
    for depth, (colour, count, wide) in enumerate((('#b9cf95', 26, 16), ('#93b071', 17, 26), ('#6d8752', 9, 40))):
        for c in rng.uniform(0, w, count):
            size = wide * rng.uniform(.6, 1.3)
            d = np.abs((X - c - 30 * (U - .3) * rng.uniform(-1, 1) + w / 2) % w - w / 2)
            edge = size * (1 - .35 * U + .8 * np.exp(-U * 22))
            fade = .9 * np.clip((1.0 - U) * 3, 0, 1)
            picture = blend(picture, colour, np.clip((edge - d) / (3 - depth * .6), 0, 1) * fade)
        crown = gaussian_filter(rng.random((h, w)), (15 + 5 * depth, 18 + 6 * depth), mode=('nearest', 'wrap'))
        crown = (crown - crown.mean()) / crown.std()
        where = 1.1 - 5 * np.abs(U - .47 - .05 * depth) + .55 * crown + 0.9 * np.exp(-U * (16 + 8 * depth))
        picture = blend(picture, colour, np.clip(where * 2.2, 0, 1) * .8)
    grain = gaussian_filter(rng.random((h, w)), 2.2, mode='wrap')
    picture *= (1 + .9 * (grain - .5))[..., None]
    save('backdrop.png', picture)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    for make in (make_palette, make_ground, make_trees, make_leaves, make_grass, make_plants, make_stands,
                 make_acorn, make_backdrop):
        make()

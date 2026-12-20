#!/usr/bin/env python3
"""
ROUGH LATERITE FIELD generator for the LATERITE ROVER.

Same layout as the red-soil test ground (berm, heaps, pit, mound, trench, start pad),
but much harder, and with physics on everything:

  GROUND   rough surface (bumps, tyre ruts, erosion gullies, stepped rock outcrop,
           rubble on the berm, deeper pit and trench), split into 3 SOIL TYPES:
             compact laterite  - firm, grippy        (mu 0.95)
             loose soil        - heaps / berm sides  (mu 0.60, softer contact)
             gravel / scree    - rocky zones         (mu 0.50)
  ROCKS    loose rocks  : DYNAMIC (real mass, 2000 kg/m3) - wheels push, roll and climb them
           boulders     : static, heavy obstacles
           bedrock      : static, half buried
  TREES    standing trees (static trunks you can hit), bushes (static obstacles)
  GROUND   thousands of small bumps / clods, dry-soil cracks in the texture
  DUST     particle emitter plugin loaded - the rover's wheels throw dust (laterite_dust.py)
  CONES    dynamic waypoint cones

Needs: pip install numpy scipy pillow
Run:   python3 tools/make_rough_terrain.py            (same layout every time)
       python3 tools/make_rough_terrain.py --seed 7   (new random rocks / texture)
Writes models/rough_laterite_field/ and worlds/rough_laterite_field.sdf (+ _lite.sdf for the Jetson)
"""
import argparse
import math
import os
import struct

import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter, map_coordinates, zoom
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
MODEL = 'rough_laterite_field'
MODEL_DIR = os.path.join(ROOT, 'models', MODEL)
MESH_DIR = os.path.join(MODEL_DIR, 'meshes')
URI = f'model://{MODEL}/meshes'

HALF = 18.0          # terrain spans -18..18 m
WALL = 15.0          # compound wall at +-15 m
RES = 0.08           # visual grid (m) - fine enough for small bumps
CRES = 0.12          # collision grid (m) - wheels feel the small bumps
TEX = 4096
ROCK_DENSITY = 2000.0
WOOD_DENSITY = 600.0

# ----------------------------------------------------------------------------- layout
RIDGE = dict(x=9.0, y0=-6.5, y1=6.5, h=1.45, sigma=1.8)
BACK_BERM = dict(y=12.6, x0=-12.0, x1=12.5, h=0.9, sigma=1.1)
HEAPS = [(-5.0, 7.0, 1.0, 1.7), (-1.6, 9.2, 0.8, 1.4), (3.2, 9.8, 1.1, 1.9), (-9.5, -3.0, 0.85, 1.5),
         (-6.5, -9.5, 0.75, 1.4), (12.0, -10.5, 1.0, 1.7), (-11.0, 8.5, 0.7, 1.3), (6.0, 9.0, 0.6, 1.2),
         (-12.5, 2.5, 0.65, 1.2), (1.0, -11.5, 0.7, 1.3), (12.5, 9.5, 0.8, 1.4), (-2.5, -5.5, 0.45, 1.0)]
MOUND = dict(x=3.5, y=-7.5, h=0.65, sigma=1.6)
PIT = dict(x=5.0, y=4.0, rx=1.8, ry=1.2, depth=0.50)
DITCH = dict(x=-4.0, y0=-6.5, y1=3.0, depth=0.28, half_w=0.5)
OUTCROP = dict(x0=-13.0, x1=-5.5, y0=-13.5, y1=-6.0)     # stepped rock ledges
ROCK_GARDEN = dict(x0=2.2, x1=6.5, y0=-4.5, y1=-0.8)
BOULDER_FIELD = dict(x0=-13.0, x1=-7.0, y0=-1.0, y1=6.0)
GULLIES = [[(-14, 10.5), (-9, 9.0), (-6, 10.8), (-2, 11.0)], [(13.5, -2.5), (12.0, -5.0), (13.0, -8.0), (11.5, -12.5)]]
RUTS = [(-14.0, -0.8), (-3.0, -0.6), (1.0, -1.6), (7.0, -2.2), (14.0, -1.5)]   # vehicle track (two ruts)
PAD_R = 2.4


def fbm(shape, rng, octaves):
    out = np.zeros(shape)
    for sigma, w in octaves:
        n = gaussian_filter(rng.standard_normal(shape), sigma, mode='wrap')
        out += w * n / (n.std() + 1e-9)
    return out / sum(w for _, w in octaves)


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def dist_to_polyline(X, Y, pts):
    d = np.full(X.shape, 1e9)
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        vx, vy = x1 - x0, y1 - y0
        t = np.clip(((X - x0) * vx + (Y - y0) * vy) / (vx * vx + vy * vy), 0, 1)
        d = np.minimum(d, np.hypot(X - (x0 + t * vx), Y - (y0 + t * vy)))
    return d


def box_mask(X, Y, b, soft=1.0):
    return (smoothstep(b['x0'] - soft, b['x0'] + soft, X) * (1 - smoothstep(b['x1'] - soft, b['x1'] + soft, X)) *
            smoothstep(b['y0'] - soft, b['y0'] + soft, Y) * (1 - smoothstep(b['y1'] - soft, b['y1'] + soft, Y)))


# ----------------------------------------------------------------------------- height field
def build_height(rng):
    n = int(round(2 * HALF / RES)) + 1
    xs = np.linspace(-HALF, HALF, n)
    X, Y = np.meshgrid(xs, xs)
    H = np.zeros_like(X)
    lump = fbm(X.shape, rng, [(5, 1.0), (2.0, 0.6), (0.9, 0.3)])

    # rockiness: where the ground turns into rocky crust / gravel
    rocky = np.clip(0.55 * smoothstep(0.6, 1.6, fbm(X.shape, rng, [(45, 1.0), (18, 0.5)]))
                    + box_mask(X, Y, OUTCROP) + 0.8 * box_mask(X, Y, ROCK_GARDEN, 0.6)
                    + 0.8 * box_mask(X, Y, BOULDER_FIELD, 0.8), 0, 1)

    # 1. rough base: big undulation + 30 cm bumps + fine roughness, much rougher where rocky
    H += 0.08 * fbm(X.shape, rng, [(45, 1.0), (16, 0.6)])
    H += (0.035 + 0.04 * rocky) * fbm(X.shape, rng, [(3.0, 1.0), (1.5, 0.5)])
    H += 0.012 * fbm(X.shape, rng, [(0.8, 1.0)])

    # 1b. SMALL BUMPS everywhere: thousands of little soil mounds and dents (3-8 cm, 15-50 cm wide)
    #     like real trampled ground, plus hard clods; more on loose / rocky ground
    loose_pref = 0.6 + 0.8 * rocky
    for sigma_m, amp, density in ((0.07, 0.035, 0.45), (0.14, 0.05, 0.12), (0.25, 0.06, 0.03)):
        imp = (rng.random(X.shape) < density * RES * RES / (sigma_m * sigma_m) * 0.2).astype(float)
        imp *= rng.uniform(-0.45, 1.0, X.shape)                       # mostly mounds, some dents
        b = gaussian_filter(imp, sigma_m / RES) * (2 * np.pi * (sigma_m / RES) ** 2)
        H += amp * np.clip(b, -1.0, 1.4) * loose_pref
    ridged = 1 - np.abs(fbm(X.shape, rng, [(4.0, 1.0), (2.0, 0.5)]))          # sharp crests = rocky crust
    H += 0.10 * rocky * (ridged - 0.5)

    # 2. stepped rock outcrop: terraced ledges 12 cm high
    o = box_mask(X, Y, OUTCROP, 1.2)
    base = 0.55 * smoothstep(-0.5, 1.5, fbm(X.shape, rng, [(30, 1.0), (10, 0.4)])) + 0.25
    terr = np.floor(base / 0.12) * 0.12 + 0.03 * np.clip((base % 0.12) / 0.12, 0, 1)
    H += o * (terr + 0.04 * lump)

    # 3. long berm with rubble lumps on its flanks
    r = RIDGE
    wander = 0.6 * fbm(X.shape, rng, [(45, 1.0)])
    dx = X - (r['x'] + wander)
    along = smoothstep(r['y0'] - 2.5, r['y0'] + 1.0, Y) * (1 - smoothstep(r['y1'] - 1.0, r['y1'] + 2.5, Y))
    ridge = r['h'] * np.exp(-dx ** 2 / (2 * r['sigma'] ** 2)) * along
    flank = np.exp(-(np.abs(dx) - 1.6) ** 2 / 0.8) * along
    H += ridge * (1 + 0.12 * lump) + 0.10 * flank * np.clip(lump, 0, None)

    # 4. back berm of dumped soil
    b = BACK_BERM
    along = smoothstep(b['x0'] - 1.5, b['x0'] + 1.0, X) * (1 - smoothstep(b['x1'] - 1.0, b['x1'] + 1.5, X))
    berm = b['h'] * np.exp(-(Y - b['y']) ** 2 / (2 * b['sigma'] ** 2)) * along
    berm *= (1 + 0.35 * fbm(X.shape, rng, [(20, 1.0)]))
    H += np.clip(berm, 0, None) * (1 + 0.2 * lump)

    # 5. dumped heaps
    heap_mask = np.zeros_like(H)
    for hx, hy, hh, hr in HEAPS:
        d = np.hypot(X - hx, Y - hy) / hr
        cone = hh * (0.5 * (1 - smoothstep(0.0, 1.0, d)) + 0.5 * np.clip(1 - d, 0, None) ** 1.35)
        H += cone * (1 + 0.28 * lump)
        heap_mask = np.maximum(heap_mask, smoothstep(1.15, 0.6, d))

    # 6. mound
    m = MOUND
    H += m['h'] * np.exp(-((X - m['x']) ** 2 + (Y - m['y']) ** 2) / (2 * m['sigma'] ** 2))

    # 7. deeper pit with rubble floor and spoil rim
    p = PIT
    e = np.sqrt(((X - p['x']) / p['rx']) ** 2 + ((Y - p['y']) / p['ry']) ** 2)
    inside = 1 - smoothstep(0.55, 1.0, e)
    H -= p['depth'] * inside
    H += inside * 0.08 * np.clip(lump, 0, None)
    H += 0.16 * np.exp(-((e - 1.25) ** 2) / 0.05) * (1 + 0.5 * lump)

    # 8. deeper trench
    d = DITCH
    across = np.abs(X - d['x'] - 0.3 * np.sin(Y * 0.6))
    along = smoothstep(d['y0'] - 0.5, d['y0'] + 0.5, Y) * (1 - smoothstep(d['y1'] - 0.5, d['y1'] + 0.5, Y))
    H -= d['depth'] * (1 - smoothstep(d['half_w'] * 0.35, d['half_w'], across)) * along

    # 9. erosion gullies (winding channels)
    gully = np.zeros_like(H)
    for g in GULLIES:
        dist = dist_to_polyline(X, Y, g) + 0.15 * fbm(X.shape, rng, [(6, 1.0)])
        gully = np.maximum(gully, 1 - smoothstep(0.12, 0.45, dist))
    H -= 0.22 * gully

    # 10. old vehicle track: two ruts 1.0 m apart
    rut = np.zeros_like(H)
    for off in (-0.5, 0.5):
        pts = [(x, y + off) for x, y in RUTS]
        rut = np.maximum(rut, 1 - smoothstep(0.06, 0.16, dist_to_polyline(X, Y, pts)))
    H -= 0.07 * rut

    # flat start pad at z = 0
    pad = 1 - smoothstep(PAD_R, PAD_R + 1.2, np.hypot(X, Y))
    H = H * (1 - pad)
    rocky = rocky * (1 - pad)

    masks = dict(rocky=rocky, heap=heap_mask, gully=gully, rut=rut, pit=(H < -0.1).astype(float),
                 ridge_flank=flank, outcrop=o)
    return xs, H, masks


def height_at(xs, H, x, y):
    i = (np.asarray(x) - xs[0]) / RES
    j = (np.asarray(y) - xs[0]) / RES
    return map_coordinates(H, [np.atleast_1d(j), np.atleast_1d(i)], order=1, mode='nearest')


def slope_at(xs, H, x, y, d=0.2):
    hx = (height_at(xs, H, x + d, y) - height_at(xs, H, x - d, y)) / (2 * d)
    hy = (height_at(xs, H, x, y + d) - height_at(xs, H, x, y - d)) / (2 * d)
    return float(np.degrees(np.arctan(np.hypot(hx, hy))[0]))


# ----------------------------------------------------------------------------- soil zones
def soil_zones(xs, H, masks):
    """0 = compact laterite, 1 = loose soil, 2 = gravel/scree"""
    gy, gx = np.gradient(H, RES)
    slope = np.hypot(gx, gy)
    X, Y = np.meshgrid(xs, xs)
    ridge_zone = np.exp(-(X - RIDGE['x']) ** 2 / (2 * (RIDGE['sigma'] * 1.4) ** 2)) * (Y > RIDGE['y0'] - 2) * (Y < RIDGE['y1'] + 2)
    berm_zone = np.exp(-(Y - BACK_BERM['y']) ** 2 / (2 * (BACK_BERM['sigma'] * 1.5) ** 2)) * (np.abs(X) < 13.5)
    loose = (masks['heap'] > 0.35) | (berm_zone > 0.4) | ((ridge_zone > 0.35) & (slope > 0.30)) | (masks['pit'] > 0.5)
    gravel = (masks['rocky'] > 0.45) | (masks['gully'] > 0.5)
    z = np.zeros(H.shape, np.int8)
    z[loose] = 1
    z[gravel & ~loose] = 2
    return z


SOIL = {  # name, mu, mu2, kp, kd, colour note
    0: ('compact', 0.95, 0.95, 1.0e7, 100.0),
    1: ('loose', 0.60, 0.60, 2.0e5, 500.0),
    2: ('gravel', 0.50, 0.50, 1.0e6, 200.0),
}


# ----------------------------------------------------------------------------- textures
def build_texture(rng, xs, H, masks, zones):
    n = H.shape[0]
    f = TEX / n
    up = lambda a, o=1: zoom(a, f, order=o)[:TEX, :TEX]
    Ht = up(H)
    gy, gx = np.gradient(H, RES)
    slope = up(np.hypot(gx, gy))
    rocky, heap, gully, rut, pit = (up(masks[k]) for k in ('rocky', 'heap', 'gully', 'rut', 'pit'))
    loose = up((zones == 1).astype(float))

    big = fbm((TEX, TEX), rng, [(220, 1.0), (90, 0.6)])
    mid = fbm((TEX, TEX), rng, [(30, 1.0), (12, 0.6)])
    fine = fbm((TEX, TEX), rng, [(1.2, 1.0), (3.0, 0.5)])

    compact = np.array([204, 104, 58], float)
    dusty = np.array([214, 132, 86], float)
    deep = np.array([168, 72, 40], float)
    loose_c = np.array([172, 90, 54], float)
    crust = np.array([128, 60, 38], float)       # dark lateritic hard-pan / rock crust
    gravel_c = np.array([150, 96, 70], float)
    moist = np.array([140, 62, 36], float)
    olive = np.array([128, 112, 72], float)

    w_dusty = 0.55 * smoothstep(0.8, 1.8, big + 0.4 * mid)[..., None]
    w_deep = smoothstep(0.3, 1.4, -big + 0.5 * mid)[..., None]
    col = compact * (1 - w_dusty) + dusty * w_dusty
    col = col * (1 - 0.6 * w_deep) + deep * (0.6 * w_deep)
    wl = np.clip(heap + 0.7 * loose, 0, 1)[..., None]
    col = col * (1 - 0.7 * wl) + loose_c * (0.7 * wl)
    clods = fbm((TEX, TEX), rng, [(5, 1.0), (2, 0.6)])
    col *= (1 + 0.18 * wl * clods[..., None])

    # rocky crust: dark, pitted, with lighter gravel between
    wr = rocky[..., None]
    pits = smoothstep(0.4, 1.2, fbm((TEX, TEX), rng, [(2.5, 1.0), (1.0, 0.5)]))[..., None]
    rock_col = crust * (1 - 0.5 * pits) + gravel_c * (0.5 * pits)
    col = col * (1 - 0.75 * wr) + rock_col * (0.75 * wr)

    # gullies / ruts / pit floor: darker, damper
    wm = np.clip(gully + 0.8 * rut + 0.6 * pit, 0, 1)[..., None]
    col = col * (1 - 0.55 * wm) + moist * (0.55 * wm)

    # weeds near the walls and on the berm top
    edge = smoothstep(WALL - 2.5, WALL - 0.3, np.maximum(
        np.abs(np.linspace(-HALF, HALF, TEX))[None, :], np.abs(np.linspace(-HALF, HALF, TEX))[:, None]))
    weed_zone = np.clip(0.6 * edge + 0.5 * smoothstep(0.8, 1.3, Ht) * (1 - wr[..., 0]), 0, 1)
    weeds = (smoothstep(0.9, 1.6, fbm((TEX, TEX), rng, [(4, 1.0), (1.5, 0.5)])) * weed_zone)[..., None]
    col = col * (1 - 0.7 * weeds) + olive * (0.7 * weeds)

    # dry-soil CRACKS on compact ground (Voronoi cell edges, ~30 cm cells), faint on loose soil
    from scipy.spatial import cKDTree
    LOW = TEX // 2
    seeds = rng.uniform(-HALF, HALF, (int((2 * HALF / 0.32) ** 2), 2))
    gx, gy = np.meshgrid(np.linspace(-HALF, HALF, LOW), np.linspace(-HALF, HALF, LOW))
    dd, _ = cKDTree(seeds).query(np.stack([gx.ravel(), gy.ravel()], 1), k=2, workers=-1)
    edge_d = (dd[:, 1] - dd[:, 0]).reshape(LOW, LOW)
    cracks = zoom(np.clip(1 - edge_d / 0.025, 0, 1), 2, order=1)[:TEX, :TEX]
    cracks *= smoothstep(0.2, 0.9, fbm((TEX, TEX), rng, [(60, 1.0)]) + 0.6)   # cracked in patches
    cracks *= (1 - 0.8 * wl[..., 0]) * (1 - 0.7 * wr[..., 0])
    col *= (1 - 0.32 * cracks)[..., None]
    # clods: small lumps with a lit top and shaded underside
    clod = fbm((TEX, TEX), rng, [(3.0, 1.0), (1.5, 0.5)])
    col *= (1 + 0.10 * np.clip(clod, -1.5, 1.5) * (0.5 + wl[..., 0]))[..., None]

    # grit: lots of pebbles, more in rocky / loose areas
    col *= (1 + 0.10 * mid[..., None] + 0.10 * fine[..., None])
    speck = rng.random((TEX, TEX))
    dark = gaussian_filter((speck < 0.012 + 0.05 * (wl[..., 0] + wr[..., 0])).astype(float), 0.8) * 2.2
    light = gaussian_filter((speck > 0.990 - 0.01 * wr[..., 0]).astype(float), 0.7) * 2.0
    col *= (1 - 0.38 * np.clip(dark, 0, 1))[..., None]
    col += (50 * np.clip(light, 0, 1))[..., None]

    # baked ambient occlusion so bumps read in the 3D view
    cav = Ht - gaussian_filter(Ht, 25)
    col *= (1 + np.clip(cav, -0.3, 0.3) * 1.1)[..., None]
    cav_s = Ht - gaussian_filter(Ht, 5)                     # small bumps: lit tops, dark hollows
    col *= (1 + np.clip(cav_s * 6.0, -0.25, 0.25))[..., None]
    col *= (1 - 0.12 * smoothstep(0.4, 1.0, slope))[..., None]

    img = np.clip(col, 0, 255).astype(np.uint8)
    return Image.fromarray(img[::-1])            # row 0 = +y (top); OBJ v=0 is the image bottom


def build_rock_texture(rng, size=1024):
    base = np.array([150, 70, 42], float)
    ochre = np.array([196, 120, 66], float)
    dark = np.array([88, 40, 26], float)
    a = fbm((size, size), rng, [(40, 1.0), (12, 0.7), (3, 0.4)])
    col = base + (ochre - base) * smoothstep(0.1, 1.3, a)[..., None]
    pores = np.clip(gaussian_filter((rng.random((size, size)) < 0.012).astype(float), 1.4) * 9, 0, 0.8)
    col = col * (1 - pores)[..., None] + dark * pores[..., None]
    col *= (1 + 0.14 * fbm((size, size), rng, [(1.0, 1.0)]))[..., None]
    return Image.fromarray(np.clip(col, 0, 255).astype(np.uint8))


def build_bark_texture(rng, size=512):
    base = np.array([92, 70, 52], float)
    streak = fbm((size, size), rng, [(1.5, 1.0)])
    streak = gaussian_filter(streak, (12, 0.8))           # long vertical grain
    col = base * (1 + 0.35 * streak / (np.abs(streak).max() + 1e-9))[..., None]
    return Image.fromarray(np.clip(col, 0, 255).astype(np.uint8))


# ----------------------------------------------------------------------------- mesh io
def grid_mesh(xs, H, step):
    xs_s = xs[::step]
    Hs = H[::step, ::step]
    n = len(xs_s)
    X, Y = np.meshgrid(xs_s, xs_s)
    V = np.stack([X.ravel(), Y.ravel(), Hs.ravel()], 1)
    idx = np.arange(n * n).reshape(n, n)
    a, b, c, d = idx[:-1, :-1], idx[:-1, 1:], idx[1:, :-1], idx[1:, 1:]
    F = np.concatenate([np.stack([a, b, d], -1).reshape(-1, 3), np.stack([a, d, c], -1).reshape(-1, 3)])
    return V, F


def resample(xs, H, res):
    n = int(round(2 * HALF / res)) + 1
    xn = np.linspace(-HALF, HALF, n)
    Xn, Yn = np.meshgrid(xn, xn)
    Hn = height_at(xs, H, Xn.ravel(), Yn.ravel()).reshape(n, n)
    return xn, Hn


def vertex_normals(V, F):
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    N = np.zeros_like(V)
    for k in range(3):
        np.add.at(N, F[:, k], fn)
    return N / (np.linalg.norm(N, axis=1, keepdims=True) + 1e-12)


def write_obj(path, V, F, UV=None, N=None, mtl=None, mat=None):
    with open(path, 'w') as f:
        f.write('# generated by make_rough_terrain.py\n')
        if mtl:
            f.write(f'mtllib {mtl}\n')
        f.write(''.join(f'v {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in V))
        if UV is not None:
            f.write(''.join(f'vt {u:.5f} {v:.5f}\n' for u, v in UV))
        if N is not None:
            f.write(''.join(f'vn {x:.4f} {y:.4f} {z:.4f}\n' for x, y, z in N))
        if mat:
            f.write(f'usemtl {mat}\n')
        F1 = F + 1
        if UV is not None and N is not None:
            f.write(''.join(f'f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n' for a, b, c in F1))
        elif UV is not None:
            f.write(''.join(f'f {a}/{a} {b}/{b} {c}/{c}\n' for a, b, c in F1))
        else:
            f.write(''.join(f'f {a} {b} {c}\n' for a, b, c in F1))


def write_mtl(path, name, texture):
    with open(path, 'w') as f:
        f.write(f'newmtl {name}\nKa 1 1 1\nKd 1 1 1\nKs 0.03 0.03 0.03\nNs 4\nd 1\nillum 2\nmap_Kd {texture}\n')


def write_stl(path, V, F):
    with open(path, 'wb') as f:
        f.write(b'rough_laterite_field collision'.ljust(80, b' '))
        f.write(struct.pack('<I', len(F)))
        tri = V[F]
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        nrm /= (np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12)
        rec = np.zeros(len(F), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
        rec['n'] = nrm
        rec['v'] = tri
        f.write(rec.tobytes())


def make_rock(rng):
    """Angular laterite block, ~1 m across, bottom at z=0. Returns V, UV, N, F, extents, volume."""
    k = rng.integers(18, 34)
    p = rng.standard_normal((k, 3))
    p /= np.linalg.norm(p, axis=1, keepdims=True)
    p *= (1 + 0.2 * rng.standard_normal((k, 1)))
    p *= np.array([0.5, 0.5 * rng.uniform(0.6, 0.95), 0.5 * rng.uniform(0.45, 0.8)])
    hull = ConvexHull(p)
    P = p - np.array([0, 0, p[:, 2].min()])
    cen = P[hull.vertices].mean(0)
    V, UV, N, F = [], [], [], []
    for s in hull.simplices:
        tri = P[s]
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        if np.dot(n, tri.mean(0) - cen) < 0:
            tri = tri[::-1]
            n = -n
        n /= np.linalg.norm(n)
        ax = int(np.argmax(np.abs(n)))
        uvax = [i for i in range(3) if i != ax]
        base = len(V)
        for v in tri:
            V.append(v)
            UV.append((v[uvax[0]] * 1.6 + 0.5, v[uvax[1]] * 1.6 + 0.5))
            N.append(n)
        F.append((base, base + 1, base + 2))
    V = np.array(V)
    return V, np.array(UV), np.array(N), np.array(F), V.max(0) - V.min(0), V.min(0) + (V.max(0) - V.min(0)) / 2, hull.volume


def make_cone():
    V, F = [], []
    seg = 24
    b, t = 0.16, 0.03
    V += [(-b, -b, 0), (b, -b, 0), (b, b, 0), (-b, b, 0), (-b, -b, t), (b, -b, t), (b, b, t), (-b, b, t)]
    F += [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
          (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    r0, r1, h = 0.12, 0.022, 0.45
    o = len(V)
    V += [(r0 * math.cos(2 * math.pi * i / seg), r0 * math.sin(2 * math.pi * i / seg), t) for i in range(seg)]
    V += [(r1 * math.cos(2 * math.pi * i / seg), r1 * math.sin(2 * math.pi * i / seg), h) for i in range(seg)]
    top = len(V)
    V.append((0, 0, h))
    for i in range(seg):
        j = (i + 1) % seg
        F += [(o + i, o + j, o + seg + j), (o + i, o + seg + j, o + seg + i), (o + seg + i, o + seg + j, top)]
    return np.array(V, float), np.array(F)


# ----------------------------------------------------------------------------- SDF snippets
def mat(r, g, b):
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular></material>')


def surface(mu, kp=1e7, kd=100.0):
    return (f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>'
            f'<contact><ode><kp>{kp:.0f}</kp><kd>{kd}</kd><max_vel>1.0</max_vel><min_depth>0.002</min_depth></ode></contact></surface>')


def inertia_box(m, sx, sy, sz):
    return (f'<inertia><ixx>{m * (sy * sy + sz * sz) / 12:.6f}</ixx><iyy>{m * (sx * sx + sz * sz) / 12:.6f}</iyy>'
            f'<izz>{m * (sx * sx + sy * sy) / 12:.6f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>')


def sdf_static_rock(name, pose, k, scale, mu=0.9):
    sc = ' '.join(f'{s:.3f}' for s in scale)
    uri = f'{URI}/rock_{k}.obj'
    return (f'    <model name="{name}"><static>true</static><pose>{pose}</pose><link name="link">'
            f'<collision name="c"><geometry><mesh><uri>{uri}</uri><scale>{sc}</scale></mesh></geometry>{surface(mu)}</collision>'
            f'<visual name="v"><geometry><mesh><uri>{uri}</uri><scale>{sc}</scale></mesh></geometry></visual>'
            f'</link></model>\n')


def sdf_loose_rock(name, x, y, z, yaw, k, scale, ext, ctr, vol):
    """Dynamic rock: mesh for looks, box for physics (fast + stable), mass from volume."""
    sx, sy, sz = (ext * scale)
    m = max(0.05, ROCK_DENSITY * vol * scale[0] * scale[1] * scale[2])
    bx, by, bz = sx * 0.88, sy * 0.88, sz * 0.85
    cz = sz / 2
    cx, cy = ctr[0] * scale[0], ctr[1] * scale[1]
    sc = ' '.join(f'{s:.3f}' for s in scale)
    uri = f'{URI}/rock_{k}.obj'
    return (f'    <model name="{name}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.2f}</pose><link name="link">'
            f'<inertial><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose><mass>{m:.3f}</mass>{inertia_box(m, sx, sy, sz)}</inertial>'
            f'<collision name="c"><pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose><geometry><box><size>{bx:.3f} {by:.3f} {bz:.3f}</size></box></geometry>'
            f'{surface(0.8, 1e7, 100)}</collision>'
            f'<visual name="v"><geometry><mesh><uri>{uri}</uri><scale>{sc}</scale></mesh></geometry></visual>'
            f'</link></model>\n'), m


def sdf_log(name, x, y, z, yaw, L, r, rng):
    m = WOOD_DENSITY * math.pi * r * r * L
    ixx = m * r * r / 2
    iyy = m * (3 * r * r + L * L) / 12
    stub = ''
    for k in range(rng.integers(1, 3)):          # broken-off branch stubs (visual)
        px = rng.uniform(-L / 3, L / 3)
        a = rng.uniform(0.6, 1.2) * (1 if k % 2 else -1)
        stub += (f'<visual name="stub{k}"><pose>{px:.2f} {r * 0.9 * math.sin(a):.3f} {r * 0.9 * math.cos(a):.3f} {a:.2f} 0 0</pose>'
                 f'<geometry><cylinder><radius>{r * 0.35:.3f}</radius><length>{r * 2.2:.3f}</length></cylinder></geometry>{mat(0.33, 0.25, 0.18)}</visual>')
    return (f'    <model name="{name}"><pose>{x:.2f} {y:.2f} {z:.3f} 0 1.5708 {yaw:.2f}</pose><link name="link">'
            f'<inertial><mass>{m:.2f}</mass><inertia><ixx>{iyy:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{ixx:.4f}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
            f'<collision name="c"><geometry><cylinder><radius>{r:.3f}</radius><length>{L:.2f}</length></cylinder></geometry>{surface(0.7)}</collision>'
            f'<visual name="v"><geometry><cylinder><radius>{r:.3f}</radius><length>{L:.2f}</length></cylinder></geometry>'
            f'{mat(0.36, 0.27, 0.19)}</visual>{stub}'
            f'</link></model>\n'), m


def sdf_tree(name, x, y, z, rng, scale=1.0):
    th = rng.uniform(3.0, 5.0) * scale
    tr = rng.uniform(0.12, 0.22) * scale
    cr = rng.uniform(1.4, 2.4) * scale
    s = (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} {z - 0.1:.2f} 0 0 0</pose><link name="link">'
         f'<collision name="trunk_c"><pose>0 0 {th / 2:.2f} 0 0 0</pose><geometry><cylinder><radius>{tr:.2f}</radius>'
         f'<length>{th:.2f}</length></cylinder></geometry>{surface(0.8)}</collision>'
         f'<collision name="roots_c"><pose>0 0 0.08 0 0 0</pose><geometry><cylinder><radius>{tr * 1.9:.2f}</radius>'
         f'<length>0.16</length></cylinder></geometry></collision>'
         f'<visual name="trunk"><pose>0 0 {th / 2:.2f} 0 0 0</pose><geometry><cylinder><radius>{tr:.2f}</radius>'
         f'<length>{th:.2f}</length></cylinder></geometry>{mat(0.30, 0.24, 0.18)}</visual>'
         f'<visual name="roots"><pose>0 0 0.08 0 0 0</pose><geometry><cylinder><radius>{tr * 1.9:.2f}</radius>'
         f'<length>0.16</length></cylinder></geometry>{mat(0.28, 0.21, 0.15)}</visual>')
    for k in range(4):
        ox, oy, oz = rng.uniform(-0.9, 0.9) * scale, rng.uniform(-0.9, 0.9) * scale, th + rng.uniform(-0.3, 0.8) * scale
        g = rng.uniform(0.32, 0.48)
        s += (f'<visual name="leaf{k}"><pose>{ox:.2f} {oy:.2f} {oz:.2f} 0 0 0</pose><geometry><sphere>'
              f'<radius>{cr * rng.uniform(0.6, 0.9):.2f}</radius></sphere></geometry>{mat(0.18, round(g, 2), 0.12)}</visual>')
    return s + '</link></model>\n'


def sdf_stump(name, x, y, z, rng):
    r = rng.uniform(0.12, 0.22)
    h = rng.uniform(0.15, 0.38)
    return (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} {z + h / 2 - 0.05:.3f} 0 0 {rng.uniform(0, 6):.2f}</pose><link name="link">'
            f'<collision name="c"><geometry><cylinder><radius>{r:.2f}</radius><length>{h + 0.1:.2f}</length></cylinder></geometry>{surface(0.8)}</collision>'
            f'<visual name="v"><geometry><cylinder><radius>{r:.2f}</radius><length>{h + 0.1:.2f}</length></cylinder></geometry>{mat(0.34, 0.26, 0.18)}</visual>'
            f'<visual name="top"><pose>0 0 {(h + 0.1) / 2:.3f} 0 0 0</pose><geometry><cylinder><radius>{r * 0.92:.2f}</radius><length>0.005</length></cylinder></geometry>{mat(0.62, 0.48, 0.32)}</visual>'
            f'</link></model>\n')


def sdf_bush(name, x, y, z, rng):
    r = rng.uniform(0.3, 0.6)
    s = (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} {z:.3f} 0 0 0</pose><link name="link">'
         f'<collision name="c"><pose>0 0 {r * 0.45:.2f} 0 0 0</pose><geometry><cylinder><radius>{r * 0.55:.2f}</radius>'
         f'<length>{r * 0.9:.2f}</length></cylinder></geometry>{surface(0.6)}</collision>')
    for k in range(5):
        g = rng.uniform(0.30, 0.42)
        s += (f'<visual name="b{k}"><pose>{rng.uniform(-r, r) * 0.5:.2f} {rng.uniform(-r, r) * 0.5:.2f} {r * rng.uniform(0.3, 0.6):.2f} 0 0 0</pose>'
              f'<geometry><sphere><radius>{r * rng.uniform(0.45, 0.7):.2f}</radius></sphere></geometry>{mat(0.25, round(g, 2), 0.14)}</visual>')
    return s + '</link></model>\n'


def sdf_cone(name, x, y, z, color):
    r, g, b = color
    return (f'    <model name="{name}"><pose>{x:.2f} {y:.2f} {z + 0.01:.3f} 0 0 0</pose><link name="link">'
            f'<inertial><pose>0 0 0.12 0 0 0</pose><mass>0.6</mass><inertia><ixx>0.006</ixx><iyy>0.006</iyy><izz>0.004</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
            f'<collision name="base"><pose>0 0 0.015 0 0 0</pose><geometry><box><size>0.32 0.32 0.03</size></box></geometry></collision>'
            f'<collision name="body"><pose>0 0 0.24 0 0 0</pose><geometry><cylinder><radius>0.07</radius><length>0.42</length>'
            f'</cylinder></geometry></collision>'
            f'<visual name="v"><geometry><mesh><uri>{URI}/marker_cone.obj</uri></mesh></geometry>{mat(r, g, b)}</visual>'
            f'</link></model>\n')


def sdf_box(name, pose, size, color, collide=True):
    geo = f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
    col = f'<collision name="c">{geo}</collision>' if collide else ''
    return (f'    <model name="{name}"><static>true</static><pose>{pose}</pose><link name="link">{col}'
            f'<visual name="v">{geo}{mat(*color)}</visual></link></model>\n')


# ----------------------------------------------------------------------------- placement helper
class Placer:
    """Keeps objects from overlapping (2D circles)."""
    def __init__(self):
        self.items = []

    def free(self, x, y, r, gap=0.04):
        return all(math.hypot(x - a, y - b) > r + c + gap for a, b, c in self.items)

    def add(self, x, y, r):
        self.items.append((x, y, r))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=2026)
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    os.makedirs(MESH_DIR, exist_ok=True)

    with open(os.path.join(MODEL_DIR, 'model.config'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<model>\n  <name>{MODEL}</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.10">model.sdf</sdf>\n  <description>Rough red laterite rover test field meshes</description>\n</model>\n')

    print('height field...')
    xs, H, masks = build_height(rng)
    zones = soil_zones(xs, H, masks)
    print(f'  height {H.min():.2f} .. {H.max():.2f} m, soil: compact {np.mean(zones == 0) * 100:.0f}%  '
          f'loose {np.mean(zones == 1) * 100:.0f}%  gravel {np.mean(zones == 2) * 100:.0f}%')

    print('meshes...')
    V, F = grid_mesh(xs, H, 1)
    UV = (V[:, :2] + HALF) / (2 * HALF)
    write_obj(os.path.join(MESH_DIR, 'field_surface.obj'), V, F, UV, vertex_normals(V, F), 'field_surface.mtl', 'red_soil')
    write_mtl(os.path.join(MESH_DIR, 'field_surface.mtl'), 'red_soil', 'red_soil.jpg')
    # collision: one mesh per soil type (triangle goes to the zone at its centre)
    xc, Hc = resample(xs, H, CRES)
    Vc, Fc = grid_mesh(xc, Hc, 1)
    cen = Vc[Fc].mean(1)
    zc = zones[np.clip(np.round((cen[:, 1] + HALF) / RES).astype(int), 0, len(xs) - 1),
               np.clip(np.round((cen[:, 0] + HALF) / RES).astype(int), 0, len(xs) - 1)]
    for zid, (name, *_r) in SOIL.items():
        write_stl(os.path.join(MESH_DIR, f'field_{name}.stl'), Vc, Fc[zc == zid])
        print(f'  collision {name:8s}: {np.sum(zc == zid):6d} triangles')
    with open(os.path.join(MODEL_DIR, 'model.sdf'), 'w') as f:
        cols = ''.join(f'<collision name="{n}"><geometry><mesh><uri>{URI}/field_{n}.stl</uri></mesh></geometry>{surface(mu, kp, kd)}</collision>'
                       for n, mu, mu2, kp, kd in SOIL.values())
        f.write(f'<?xml version="1.0"?>\n<sdf version="1.10"><model name="{MODEL}"><static>true</static><link name="link">{cols}'
                f'<visual name="v"><geometry><mesh><uri>{URI}/field_surface.obj</uri></mesh></geometry></visual>'
                f'</link></model></sdf>\n')

    print('textures...')
    build_texture(rng, xs, H, masks, zones).save(os.path.join(MESH_DIR, 'red_soil.jpg'), quality=88)
    build_rock_texture(rng).save(os.path.join(MESH_DIR, 'laterite_stone.jpg'), quality=90)

    print('rocks, cone...')
    N_ROCK = 12
    rocks = []
    for k in range(N_ROCK):
        Vr, UVr, Nr, Fr, ext, ctr, vol = make_rock(rng)
        write_obj(os.path.join(MESH_DIR, f'rock_{k}.obj'), Vr, Fr, UVr, Nr, 'stone.mtl', 'stone')
        rocks.append((ext, ctr, vol))
    write_mtl(os.path.join(MESH_DIR, 'stone.mtl'), 'stone', 'laterite_stone.jpg')
    Vk, Fk = make_cone()
    write_obj(os.path.join(MESH_DIR, 'marker_cone.obj'), Vk, Fk)

    # ------------------------------------------------------------------ objects
    place = Placer()
    static_out, loose_out, nature_out = [], [], []
    loose_lite_names = set()
    counts = dict(boulder=0, bedrock=0, loose=0, mass=0.0)
    hz = lambda x, y: float(height_at(xs, H, x, y)[0])
    inside = lambda x, y, m=0.8: abs(x) < WALL - m and abs(y) < WALL - m
    on_pad = lambda x, y, m=0.0: math.hypot(x, y) < PAD_R + 0.6 + m

    # cones first (so nothing is placed on them)
    ORANGE, RED, BLUE, GREEN = (0.95, 0.38, 0.05), (0.85, 0.08, 0.06), (0.10, 0.30, 0.85), (0.15, 0.75, 0.30)
    cones = [('cone_start', 2.6, 1.6, ORANGE), ('cone_mound_top', MOUND['x'], MOUND['y'] + 0.35, ORANGE),
             ('cone_berm_top', RIDGE['x'] + 0.3, 3.5, GREEN), ('cone_pit', PIT['x'] + 2.4, PIT['y'] - 0.3, RED),
             ('cone_rocks', ROCK_GARDEN['x1'] + 0.6, -2.4, RED), ('cone_trench', DITCH['x'] - 1.3, -1.0, BLUE),
             ('cone_heap', -3.2, 5.0, BLUE), ('cone_far', 12.5, 6.5, GREEN), ('cone_back', -8.0, 4.0, ORANGE),
             ('cone_outcrop', -9.0, -9.5, GREEN)]
    cone_sdf = []
    for name, x, y, c in cones:
        cone_sdf.append(sdf_cone(name, x, y, hz(x, y), c))
        place.add(x, y, 0.3)
    place.add(0, 0, PAD_R + 0.3)                     # keep the start pad clear

    def static_rock(name, x, y, size, sink, mu=0.9):
        k = int(rng.integers(N_ROCK))
        ext = rocks[k][0]
        s = size / ext[0]
        scale = np.array([s, s * rng.uniform(0.8, 1.2), s * rng.uniform(0.8, 1.2)])
        z = hz(x, y) - sink * ext[2] * scale[2]
        pose = f'{x:.2f} {y:.2f} {z:.3f} {rng.uniform(-0.25, 0.25):.2f} {rng.uniform(-0.25, 0.25):.2f} {rng.uniform(-3.1, 3.1):.2f}'
        static_out.append(sdf_static_rock(name, pose, k, scale, mu))
        place.add(x, y, size * 0.5)

    def loose_rock(x, y, size, lite):
        if slope_at(xs, H, x, y) > 24:              # would slide straight away
            return False
        k = int(rng.integers(N_ROCK))
        ext, ctr, vol = rocks[k]
        s = size / ext[0]
        scale = np.array([s, s * rng.uniform(0.75, 1.15), s * rng.uniform(0.7, 1.1)])
        foot = max(ext[0] * scale[0], ext[1] * scale[1]) / 2
        gx = np.linspace(-foot, foot, 4)
        zmax = max(hz(x + a, y + b) for a in gx for b in gx)
        name = f'loose_rock_{counts["loose"]}'
        sdf, m = sdf_loose_rock(name, x, y, zmax + 0.006, float(rng.uniform(-3.1, 3.1)), k, scale, ext, ctr, vol)
        loose_out.append((name, sdf))
        if lite:
            loose_lite_names.add(name)
        counts['loose'] += 1
        counts['mass'] += m
        place.add(x, y, foot)
        return True

    def scatter(n, region, size_rng, fn, tries=40, **kw):
        done = 0
        for _ in range(n * tries):
            if done >= n:
                break
            x, y = rng.uniform(region[0], region[1]), rng.uniform(region[2], region[3])
            size = rng.uniform(*size_rng)
            if not inside(x, y) or on_pad(x, y) or not place.free(x, y, size * 0.55):
                continue
            if fn(x, y, size, **kw) is not False:
                done += 1
        return done

    # 1. big static boulders: outcrop, boulder field, along the walls, a few in the open
    def boulder(x, y, size):
        counts['boulder'] += 1
        static_rock(f'boulder_{counts["boulder"]}', x, y, size, sink=0.25)
    o, bf = OUTCROP, BOULDER_FIELD
    scatter(14, (o['x0'], o['x1'], o['y0'], o['y1']), (0.5, 1.1), boulder)
    scatter(12, (bf['x0'], bf['x1'], bf['y0'], bf['y1']), (0.45, 0.95), boulder)
    scatter(10, (-14, 14, -14, 14), (0.55, 1.0), lambda x, y, s: boulder(x, y, s) if max(abs(x), abs(y)) > 12 else False)
    scatter(6, (-12, 12, -12, 12), (0.45, 0.75), boulder)

    # 2. half-buried bedrock slabs (static, climbable 10-25 cm steps)
    def bedrock(x, y, size):
        counts['bedrock'] += 1
        static_rock(f'bedrock_{counts["bedrock"]}', x, y, size, sink=0.55, mu=0.85)
    g = ROCK_GARDEN
    scatter(16, (g['x0'], g['x1'], g['y0'], g['y1']), (0.3, 0.5), bedrock)
    scatter(14, (o['x0'], o['x1'], o['y0'], o['y1']), (0.35, 0.6), bedrock)
    scatter(18, (-13, 13, -13, 13), (0.3, 0.55), bedrock)

    # 3. LOOSE dynamic rocks (every 3rd also goes in the lite world)
    def lr(x, y, size, every=3):
        return loose_rock(x, y, size, lite=(counts['loose'] % every == 0))
    scatter(55, (g['x0'], g['x1'], g['y0'], g['y1']), (0.08, 0.28), lr)                    # rock garden
    scatter(30, (o['x0'], o['x1'], o['y0'], o['y1']), (0.10, 0.30), lr)                    # outcrop rubble
    scatter(25, (bf['x0'], bf['x1'], bf['y0'], bf['y1']), (0.08, 0.25), lr)                # boulder field
    for _ in range(18):                                                                    # pit rubble + rim
        a, e = rng.uniform(0, 2 * math.pi), rng.uniform(0.2, 1.5)
        x, y = PIT['x'] + PIT['rx'] * e * math.cos(a), PIT['y'] + PIT['ry'] * e * math.sin(a)
        s = rng.uniform(0.10, 0.30)
        if place.free(x, y, s * 0.55):
            lr(x, y, s)
    scatter(22, (RIDGE['x'] - 3.5, RIDGE['x'] + 3.5, RIDGE['y0'], RIDGE['y1']), (0.08, 0.22), lr)   # berm rubble
    scatter(20, (-1.5, 8.0, -1.4, 1.4), (0.05, 0.12), lr, every=2)                         # gravel in the lane
    scatter(95, (-14, 14, -14, 14), (0.05, 0.22), lr)                                      # everywhere

    # 4. trees, stumps, bushes, logs
    tree_spots = [(-13.4, -13.2, 1.0), (13.1, 13.3, 1.0), (-13.6, 2.0, 0.9), (-7.8, 12.8, 0.8), (13.2, -6.5, 0.9), (-2.5, -13.4, 0.8)]
    for i, (x, y, sc) in enumerate(tree_spots):
        nature_out.append(sdf_tree(f'field_tree_{i}', x, y, hz(x, y), rng, sc))
        place.add(x, y, 0.5)
    t = 0
    for _ in range(26):                                        # outside the wall
        side = rng.integers(4)
        u = rng.uniform(-HALF + 1, HALF - 1)
        d = rng.uniform(WALL + 0.8, HALF - 0.5)
        x, y = [(u, d), (u, -d), (d, u), (-d, u)][side]
        if side == 0 and abs(x) < 17:
            continue
        nature_out.append(sdf_tree(f'tree_{t}', x, y, hz(x, y), rng))
        t += 1
    n_stump = 0                                  # no stumps / fallen logs (removed on request)
    n_bush = scatter(16, (-14, 14, -14, 14), (0.7, 1.1),
                     lambda x, y, s: nature_out.append(sdf_bush(f'bush_{len(nature_out)}', x, y, hz(x, y), rng))
                     if max(abs(x), abs(y)) > 7 or rng.random() < 0.3 else False)
    logs, lite_logs, log_mass = [], set(), 0.0

    # walls, buildings (static scenery)
    scen = []
    wl = 2 * WALL + 0.3
    for name, pose, size in [('wall_n', f'0 {WALL} 1.0 0 0 0', (wl, 0.25, 2.0)), ('wall_s', f'0 {-WALL} 1.0 0 0 0', (wl, 0.25, 2.0)),
                             ('wall_e', f'{WALL} 0 1.0 0 0 0', (0.25, wl, 2.0)), ('wall_w', f'{-WALL} 0 1.0 0 0 0', (0.25, wl, 2.0))]:
        scen.append(sdf_box(name, pose, size, (0.86, 0.85, 0.80)))
    for name, pose, size in [('coping_n', f'0 {WALL} 2.05 0 0 0', (wl, 0.32, 0.1)), ('coping_s', f'0 {-WALL} 2.05 0 0 0', (wl, 0.32, 0.1)),
                             ('coping_e', f'{WALL} 0 2.05 0 0 0', (0.32, wl, 0.1)), ('coping_w', f'{-WALL} 0 2.05 0 0 0', (0.32, wl, 0.1))]:
        scen.append(sdf_box(name, pose, size, (0.45, 0.45, 0.45), collide=False))
    scen.append(sdf_box('shed_body', f'0 {WALL + 7.5} 2.5 0 0 0', (34, 8, 5), (0.90, 0.90, 0.88), collide=False))
    for k, side in enumerate((1, -1)):
        scen.append(sdf_box(f'shed_roof_{k}', f'0 {WALL + 7.5 + side * 2.0} 5.6 {side * 0.22} 0 0', (34.5, 4.4, 0.12), (0.16, 0.22, 0.34), collide=False))
    scen.append(sdf_box('block_building', f'{WALL + 6} -6 2.2 0 0 0', (8, 12, 4.4), (0.88, 0.88, 0.86), collide=False))
    scen.append(sdf_box('block_roof', f'{WALL + 6} -6 4.5 0 0 0', (8.6, 12.6, 0.25), (0.42, 0.40, 0.38), collide=False))
    scen.append(sdf_box('mast', f'{-WALL - 6} {WALL + 4} 9 0 0 0', (0.5, 0.5, 18), (0.78, 0.78, 0.80), collide=False))

    # ------------------------------------------------------------------ write worlds
    def world(name, lite):
        n_loose = sum(1 for nm, _ in loose_out if (not lite or nm in loose_lite_names))
        n_logs = sum(1 for nm, _ in logs if (not lite or nm in lite_logs))
        soil_cols = ''.join(
            f'\n        <collision name="soil_{n}">  <!-- {n}: mu {mu} -->\n'
            f'          <geometry><mesh><uri>{URI}/field_{n}.stl</uri></mesh></geometry>\n'
            f'          {surface(mu, kp, kd)}\n        </collision>'
            for n, mu, mu2, kp, kd in SOIL.values())
        out = [f'''<?xml version="1.0" ?>
<!-- ROUGH LATERITE FIELD{' (LITE)' if lite else ''} - GENERATED by tools/make_rough_terrain.py (seed {args.seed}).
     Rover starts at (0,0) on a flat pad facing +x.
       +x 9 m      long berm 1.45 m high with rubble flanks (loose soil, mu 0.6)
       (5, 4)      excavated pit 0.5 m deep, rubble floor
       x 2..6.5, y -0.8..-4.5   rock garden: bedrock steps + loose rocks
       x -13..-5.5, y -13.5..-6 stepped rock outcrop (12 cm ledges), boulders, scree (mu 0.5)
       x -13..-7, y -1..6       boulder field
       x -4        winding trench 0.28 m deep
       small bumps and clods everywhere, 2 erosion gullies, a rutted vehicle track, 12 soil heaps, trees, bushes
     PHYSICS: {n_loose} loose rocks are DYNAMIC (mass, can be pushed / rolled / climbed / picked up).
              Boulders, bedrock, trees, bushes, walls are static obstacles.
              Wheel DUST: particle emitters on the rover, driven by laterite_dust.py.
              Ground has 3 soil types: compact (mu 0.95), loose (mu 0.60), gravel (mu 0.50). -->
<sdf version="1.10">
  <world name="{name}">

    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <!-- wheel dust (particle emitters on the rover) -->
    <plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>
    <!-- camera/lidar "Sensors" system left out so the sim runs headless (Jetson). The IMU does not need it.
         Add it back when you put a camera on the rover:
         <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin> -->

    <gravity>0 0 -9.81</gravity>

    <scene>
      <ambient>0.55 0.52 0.50 1</ambient>
      <background>0.72 0.80 0.88 1</background>
      <sky></sky>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>1.0 0.95 0.86 1</diffuse>
      <specular>0.15 0.15 0.15 1</specular>
      <direction>-0.45 0.35 -0.82</direction>
    </light>

    <!-- ground: one visual, three soil-type collision meshes -->
    <model name="rough_laterite_ground">
      <static>true</static>
      <link name="link">{soil_cols}
        <visual name="visual">
          <geometry><mesh><uri>{URI}/field_surface.obj</uri></mesh></geometry>
        </visual>
      </link>
    </model>

    <model name="safety_floor">
      <static>true</static>
      <pose>0 0 -3 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
      </link>
    </model>

    <!-- ======== static boulders and bedrock ======== -->
''']
        out += static_out
        out.append('\n    <!-- ======== LOOSE ROCKS (dynamic) ======== -->\n')
        out += [s for nm, s in loose_out if (not lite or nm in loose_lite_names)]
        out.append('\n    <!-- ======== trees, stumps, bushes ======== -->\n')
        out += nature_out
        out.append('\n    <!-- ======== waypoint cones (dynamic) ======== -->\n')
        out += cone_sdf
        out.append('\n    <!-- ======== walls and buildings ======== -->\n')
        out += scen
        out.append('\n  </world>\n</sdf>\n')
        return ''.join(out), n_loose, n_logs

    for fname, lite in (('rough_laterite_field.sdf', False), ('rough_laterite_field_lite.sdf', True)):
        txt, nl, ng = world(fname[:-4], lite)
        with open(os.path.join(ROOT, 'worlds', fname), 'w') as f:
            f.write(txt)
        print(f'  {fname}: {nl} loose rocks, {ng} logs')
    print(f'done: {counts["boulder"]} boulders, {counts["bedrock"]} bedrock, {counts["loose"]} loose rocks '
          f'({counts["mass"]:.0f} kg total), {len(tree_spots)} field trees, '
          f'{n_stump} stumps, {n_bush} bushes, {len(cones)} cones')


if __name__ == '__main__':
    main()

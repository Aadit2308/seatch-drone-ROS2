"""Build the search-and-rescue world on top of the EXISTING mountain heightmap.

The heightmap is never changed. This adds roads (painted into the ground texture), buildings,
trees and radio masts, then writes:
  data/obstacles.csv      every solid object (used by navigation and the dashboard)
  data/heightmap.pgm      same heights in a format C++ can read without libraries
  data/ground_*.png       ground textures, 1024 and 2048 px
  data/roads.json
  worlds/sar_<profile>.sdf.in   Gazebo worlds, @DATA@ is filled in at launch

Run from the package folder:  python3 -m simulation_world.generate_world
"""
import csv
import heapq
import json
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from simulation_world.terrain_map import SIZE_XY, SIZE_Z, TerrainMap, home_slot

SEED = 11
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA, WORLDS = os.path.join(ROOT, 'data'), os.path.join(ROOT, 'worlds')

PROFILES = {   # step (s), shadows, texture, tree canopy detail
    'lightweight': dict(step=0.008, shadows='false', tex=1024),
    'balanced': dict(step=0.005, shadows='true', tex=1024),
    'high': dict(step=0.004, shadows='true', tex=2048),
}


def plan_road(tm, a, b, step=5.0):
    """A* that prefers gentle ground, so roads run through valleys."""
    n = int(SIZE_XY / step)
    axis = -SIZE_XY / 2 + (np.arange(n) + 0.5) * step
    H = tm.height(axis[:, None], axis[None, :])
    idx = lambda p: tuple(int(np.clip((c + SIZE_XY / 2) / step, 0, n - 1)) for c in p)
    s, g = idx(a), idx(b)
    dist, prev, heap = {s: 0.0}, {}, [(0.0, s)]
    while heap:
        d, u = heapq.heappop(heap)
        if u == g:
            break
        if d > dist[u]:
            continue
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                v = (u[0] + di, u[1] + dj)
                if v == u or not (1 <= v[0] < n - 1 and 1 <= v[1] < n - 1):
                    continue
                run = step * math.hypot(di, dj)
                grade = abs(H[v] - H[u]) / run
                nd = d + run * (1 + 25 * grade * grade)
                if nd < dist.get(v, 1e18):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(heap, (nd, v))
    pts, u = [g], g
    while u != s:
        u = prev[u]
        pts.append(u)
    p = np.array([[axis[i], axis[j]] for i, j in reversed(pts)])
    for _ in range(4):
        p[1:-1] = (p[:-2] + 2 * p[1:-1] + p[2:]) / 4
    return p


def road_distance(roads, x, y):
    best = 1e9
    for r in roads:
        a, b = r[:-1], r[1:]
        ab = b - a
        t = np.clip(((x - a[:, 0]) * ab[:, 0] + (y - a[:, 1]) * ab[:, 1]) / (ab ** 2).sum(1), 0, 1)
        best = min(best, np.hypot(a[:, 0] + t * ab[:, 0] - x, a[:, 1] + t * ab[:, 1] - y).min())
    return best


def place_objects(tm, roads, rng):
    objs = []

    def clear(x, y, r):
        return all(math.hypot(x - o['x'], y - o['y']) > r + 0.5 * math.hypot(o['sx'], o['sy']) for o in objs)

    def building(kind, x, y, sx, sy, h, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        ground = [float(tm.height(x + c * u * sx / 2 - s * v * sy / 2, y + s * u * sx / 2 + c * v * sy / 2))
                  for u in (-1, 0, 1) for v in (-1, 0, 1)]
        objs.append(dict(kind=kind, x=x, y=y, base=min(ground) - 0.5, top=max(ground) + h, sx=sx, sy=sy, yaw=yaw))

    # West pad: rescue base. The launch grid in the middle stays open.
    building('hangar', -143, 14, 10, 16, 7, 0)
    building('hangar', -143, -14, 10, 16, 7, 0)
    building('tower', -139, 30, 5, 5, 14, 0)
    building('block', -118, 31, 18, 8, 6, 0)
    # East pad: village
    for x, y, sx, sy, h, yaw in [(104, 20, 9, 8, 6, .1), (118, 24, 10, 9, 9, 0), (133, 20, 9, 9, 12, 0),
                                 (143, 6, 9, 10, 15, 0), (143, -10, 9, 10, 10, 0), (132, -23, 11, 9, 8, 0),
                                 (117, -26, 9, 8, 6, .1), (104, -19, 8, 9, 6, -.1), (121, 6, 9, 9, 18, 0),
                                 (121, -9, 9, 8, 7, 0), (98, 3, 7, 9, 5, 0)]:
        building('house' if h <= 7 else 'block', x, y, sx, sy, h, yaw)
    # South pad: work camp
    for x, y, sx, sy, h, yaw in [(-24, -128, 14, 9, 8, 0), (-22, -110, 9, 9, 5, .2), (22, -128, 16, 10, 9, 0),
                                 (24, -109, 9, 8, 5, -.2), (0, -138, 12, 8, 6, 0)]:
        building('hangar' if h >= 8 else 'house', x, y, sx, sy, h, yaw)
    # Cabins beside the mountain roads
    cabins = 0
    for _ in range(4000):
        if cabins >= 14:
            break
        r = roads[rng.integers(len(roads))]
        i = rng.integers(1, len(r) - 1)
        d = r[i + 1] - r[i - 1]
        d = d / np.linalg.norm(d)
        side = rng.choice([-1, 1]) * rng.uniform(9, 13)
        x, y = r[i, 0] - d[1] * side, r[i, 1] + d[0] * side
        if max(abs(x), abs(y)) > 138 or min(math.hypot(x + 120, y), math.hypot(x - 120, y), math.hypot(x, y + 120)) < 44:
            continue
        if tm.slope(x, y, 4) > 0.42 or road_distance(roads, x, y) < 7.5 or not clear(x, y, 9):
            continue
        building('house', x, y, 7, 6, rng.uniform(4.5, 6), math.atan2(d[1], d[0]))
        cabins += 1
    # Radio masts on three summits
    for px, py in [(64, 63), (-92, 78), (-37, -43)]:
        g = float(tm.height(px, py))
        objs.append(dict(kind='mast', x=px, y=py, base=g - 0.5, top=g + 14, sx=0.8, sy=0.8, yaw=0))
    # Trees: clumped, below the snow line, off the roads and pads
    trees = 0
    seeds = rng.uniform(-140, 140, (26, 2))
    for _ in range(40000):
        if trees >= 260:
            break
        cx, cy = seeds[rng.integers(len(seeds))]
        x, y = rng.normal(cx, 15), rng.normal(cy, 15)
        if max(abs(x), abs(y)) > 146:
            continue
        g = float(tm.height(x, y))
        if g > 31 or tm.slope(x, y) > 0.95 or road_distance(roads, x, y) < 5 or not clear(x, y, 2.6):
            continue
        if math.hypot(x + 120, y) < 36 or math.hypot(x - 120, y) < 34 or math.hypot(x, y + 120) < 32:
            continue
        w, h = rng.uniform(2.6, 4.2), rng.uniform(5, 9.5)
        objs.append(dict(kind='tree', x=x, y=y, base=g - 0.3, top=g + h, sx=w, sy=w, yaw=0))
        trees += 1
    return objs


def noise(rng, n, cells):
    small = Image.fromarray((rng.random((cells, cells)) * 255).astype(np.uint8))
    return np.asarray(small.resize((n, n), Image.BICUBIC), dtype=np.float32) / 255 - 0.5


def ground_texture(tm, roads, n, rng):
    ax = np.linspace(-SIZE_XY / 2, SIZE_XY / 2, n)
    H = np.asarray(tm.height(ax[None, :], ax[::-1, None]), dtype=np.float32)
    # a wide baseline hides the 8-bit height steps
    slope = np.asarray(tm.slope(ax[None, :], ax[::-1, None], 3.0), dtype=np.float32)
    n1 = noise(rng, n, 12) + 0.6 * noise(rng, n, 48) + 0.4 * noise(rng, n, 190)
    fine = noise(rng, n, n // 3)
    ramp = lambda v, a, b: np.clip((v - a) / (b - a), 0, 1)[..., None]
    grass = np.array([92, 112, 58], np.float32) + n1[..., None] * np.array([46, 34, 24]) 
    rock = np.array([124, 116, 106], np.float32) + n1[..., None] * 42
    snow = np.array([236, 240, 246], np.float32)
    img = grass
    img = img + (rock - img) * ramp(slope + 0.35 * n1, 0.62, 0.98)
    img = img + (rock - img) * ramp(H + 9 * n1, 25, 34) * 0.85
    img = img + (snow - img) * ramp(H + 7 * n1 - 6 * np.clip(slope - 0.8, 0, 1), 33, 38)
    img = img + fine[..., None] * 22
    px = lambda p: [((x + SIZE_XY / 2) / SIZE_XY * n, (SIZE_XY / 2 - y) / SIZE_XY * n) for x, y in p]
    k = n / SIZE_XY
    for width, color, blur in ((6.2, (138, 124, 98), .5), (4.4, (92, 92, 94), .25)):
        m = Image.new('L', (n, n), 0)
        d = ImageDraw.Draw(m)
        for r in roads:
            d.line(px(r), fill=255, width=max(2, int(width * k)), joint='curve')
        m = np.asarray(m.filter(ImageFilter.GaussianBlur(blur * k)), np.float32)[..., None] / 255
        img = img + (np.array(color, np.float32) + fine[..., None] * 14 - img) * m
    out = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(out)
    for i in range(15):                                   # painted launch circles
        (cx, cy), = px([home_slot(i)])
        d.ellipse([cx - 1.6 * k, cy - 1.6 * k, cx + 1.6 * k, cy + 1.6 * k], fill=(70, 74, 78), outline=(240, 240, 235), width=max(1, int(.3 * k)))
    return out


COLORS = {'hangar': '0.55 0.6 0.63', 'tower': '0.85 0.84 0.8', 'block': '0.78 0.72 0.62', 'house': '0.86 0.8 0.7',
          'mast': '0.75 0.2 0.15'}


def world_sdf(name, objs, step, shadows, tex):
    parts = []
    mat = lambda c: f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.05 0.05 0.05 1</specular></material>'
    for i, o in enumerate(objs):
        h = o['top'] - o['base']
        pose = f"{o['x']:.3f} {o['y']:.3f} {o['base'] + h / 2:.3f} 0 0 {o['yaw']:.4f}"
        if o['kind'] == 'tree':
            r, trunk = o['sx'] / 2, h * 0.28
            g = 0.26 + 0.12 * ((i * 37) % 10) / 10
            parts.append(f'''<collision name="c{i}"><pose>{pose}</pose><geometry><cylinder><radius>{r:.2f}</radius><length>{h:.2f}</length></cylinder></geometry></collision>
<visual name="t{i}"><pose>{o['x']:.3f} {o['y']:.3f} {o['base'] + trunk / 2:.3f} 0 0 0</pose><geometry><cylinder><radius>0.2</radius><length>{trunk:.2f}</length></cylinder></geometry>{mat('0.3 0.2 0.12')}</visual>
<visual name="v{i}"><pose>{o['x']:.3f} {o['y']:.3f} {o['base'] + trunk + (h - trunk) / 2:.3f} 0 0 0</pose><geometry><cone><radius>{r:.2f}</radius><length>{h - trunk:.2f}</length></cone></geometry>{mat(f'0.12 {g:.2f} 0.14')}</visual>''')
        else:
            geo = (f"<cylinder><radius>{o['sx'] / 2}</radius><length>{h:.3f}</length></cylinder>" if o['kind'] == 'mast'
                   else f"<box><size>{o['sx']} {o['sy']} {h:.3f}</size></box>")
            parts.append(f'<collision name="c{i}"><pose>{pose}</pose><geometry>{geo}</geometry></collision>\n'
                         f'<visual name="v{i}"><pose>{pose}</pose><geometry>{geo}</geometry>{mat(COLORS[o["kind"]])}</visual>')
            if o['kind'] != 'mast':
                roof = f"{o['x']:.3f} {o['y']:.3f} {o['top'] + 0.01:.3f} 0 0 {o['yaw']:.4f}"
                parts.append(f'<visual name="r{i}"><pose>{roof}</pose><geometry><box><size>{o["sx"] + .5} {o["sy"] + .5} 0.25</size></box></geometry>{mat("0.45 0.22 0.17" if o["kind"] == "house" else "0.35 0.37 0.4")}</visual>')
    hm = f'<uri>file://@DATA@/mountains_heightmap.png</uri><size>{SIZE_XY} {SIZE_XY} {SIZE_Z}</size><pos>0 0 0</pos>'
    return f'''<?xml version="1.0"?>
<!-- Generated by simulation_world/generate_world.py. Profile: {name}. World frame = ENU = ROS "world" frame. -->
<sdf version="1.9">
  <world name="sar">
    <physics type="dart"><max_step_size>{step}</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <gravity>0 0 -9.8</gravity>
    <scene><ambient>0.5 0.52 0.55 1</ambient><background>0.62 0.75 0.88 1</background><shadows>{shadows}</shadows><grid>false</grid></scene>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"><dynamic_pose_hertz>@RATE@</dynamic_pose_hertz></plugin>
    <plugin filename="DroneMotionSystem" name="drone_simulation::DroneMotionSystem"><publish_rate>@RATE@</publish_rate></plugin>
    <light type="directional" name="sun"><cast_shadows>{shadows}</cast_shadows><pose>0 0 200 0 0 0</pose>
      <diffuse>0.95 0.92 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.45 0.35 -0.82</direction></light>
    <model name="terrain"><static>true</static><link name="link">
      <collision name="collision"><geometry><heightmap>{hm}</heightmap></geometry></collision>
      <visual name="visual"><geometry><heightmap>
        <texture><diffuse>file://@DATA@/ground_{tex}.png</diffuse><normal>file://@DATA@/flat_normal.png</normal><size>{SIZE_XY}</size></texture>
        {hm}</heightmap></geometry></visual>
    </link></model>
    <model name="structures"><static>true</static><link name="link">
{chr(10).join(parts)}
    </link></model>
  </world>
</sdf>
'''


def main():
    os.makedirs(WORLDS, exist_ok=True)
    tm = TerrainMap(DATA)
    tm.obstacles = []
    rng = np.random.default_rng(SEED)
    roads = [plan_road(tm, a, b) for a, b in [((-108, 0), (108, 0)), ((0, -112), (-14, 4)), ((-14, 4), (-10, 140))]]
    objs = place_objects(tm, roads, rng)
    # no building may stand on a road
    objs = [o for o in objs if o['kind'] in ('mast', 'tree') or road_distance(roads, o['x'], o['y']) > 0.5 * max(o['sx'], o['sy']) + 2]
    with open(os.path.join(DATA, 'obstacles.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, ['kind', 'x', 'y', 'base', 'top', 'sx', 'sy', 'yaw'])
        w.writeheader()
        for o in objs:
            w.writerow({k: (v if isinstance(v, str) else round(float(v), 3)) for k, v in o.items()})
    Image.open(os.path.join(DATA, 'mountains_heightmap.png')).convert('L').save(os.path.join(DATA, 'heightmap.pgm'))
    Image.new('RGB', (16, 16), (128, 128, 255)).save(os.path.join(DATA, 'flat_normal.png'))
    json.dump([np.round(r, 2).tolist() for r in roads], open(os.path.join(DATA, 'roads.json'), 'w'))
    for n in (1024, 2048):
        ground_texture(tm, roads, n, np.random.default_rng(SEED)).save(os.path.join(DATA, f'ground_{n}.png'))
    for name, p in PROFILES.items():
        with open(os.path.join(WORLDS, f'sar_{name}.sdf.in'), 'w') as f:
            f.write(world_sdf(name, objs, **p))
    kinds = {}
    for o in objs:
        kinds[o['kind']] = kinds.get(o['kind'], 0) + 1
    print('objects:', kinds)


if __name__ == '__main__':
    main()

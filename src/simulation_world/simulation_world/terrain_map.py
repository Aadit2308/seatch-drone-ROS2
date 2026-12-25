"""Read-only access to the map: heights, buildings, trees. Frame: ENU metres, origin at map centre."""
import csv
import math
import os

import numpy as np
from PIL import Image

SIZE_XY = 300.0
SIZE_Z = 45.0
HOME = (-120.0, 0.0)          # launch pad, the old "Team A" pad


def default_data_dir():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('simulation_world'), 'data')


def home_slot(index):
    """Launch position of drone number `index` (0-based): 3 columns, 5 m apart."""
    return HOME[0] - 5.0 + 5.0 * (index % 3), HOME[1] - 10.0 + 5.0 * (index // 3)


class TerrainMap:
    def __init__(self, data_dir=None):
        d = data_dir or default_data_dir()
        img = np.asarray(Image.open(os.path.join(d, 'mountains_heightmap.png')).convert('L'), dtype=np.float32)
        self.h = img / 255.0 * SIZE_Z       # row 0 = north
        self.n = self.h.shape[0]
        self.obstacles = []
        path = os.path.join(d, 'obstacles.csv')
        if os.path.exists(path):
            with open(path) as f:
                for r in csv.DictReader(f):
                    self.obstacles.append({k: (v if k == 'kind' else float(v)) for k, v in r.items()})

    def height(self, x, y):
        c = np.clip((np.asarray(x, float) + SIZE_XY / 2) / SIZE_XY * (self.n - 1), 0, self.n - 1.001)
        r = np.clip((SIZE_XY / 2 - np.asarray(y, float)) / SIZE_XY * (self.n - 1), 0, self.n - 1.001)
        c0, r0 = c.astype(int), r.astype(int)
        fc, fr = c - c0, r - r0
        h = self.h
        return ((h[r0, c0] * (1 - fc) + h[r0, c0 + 1] * fc) * (1 - fr)
                + (h[r0 + 1, c0] * (1 - fc) + h[r0 + 1, c0 + 1] * fc) * fr)

    def slope(self, x, y, d=2.0):
        gx = (self.height(x + d, y) - self.height(x - d, y)) / (2 * d)
        gy = (self.height(x, y + d) - self.height(x, y - d)) / (2 * d)
        return np.hypot(gx, gy)

    def distance_to_obstacle(self, x, y, z):
        """Exact distance from a point to the nearest building/tree/mast surface (0 when inside)."""
        best = float('inf')
        for o in self.obstacles:
            dx, dy = x - o['x'], y - o['y']
            if o['kind'] in ('tree', 'mast'):
                dh = max(0.0, math.hypot(dx, dy) - o['sx'] / 2)
            else:
                c, s = math.cos(o['yaw']), math.sin(o['yaw'])
                u, v = abs(c * dx + s * dy) - o['sx'] / 2, abs(-s * dx + c * dy) - o['sy'] / 2
                dh = math.hypot(max(u, 0.0), max(v, 0.0))
            dv = max(0.0, z - o['top'], o['base'] - z)
            best = min(best, math.hypot(dh, dv))
        return best

    def line_of_sight(self, a, b, steps=24):
        t = np.linspace(0.04, 0.96, steps)
        x, y, z = (a[i] + (b[i] - a[i]) * t for i in range(3))
        return bool(np.all(z > self.height(x, y)))

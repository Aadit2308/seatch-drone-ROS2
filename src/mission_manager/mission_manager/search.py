"""Search-and-rescue logic without ROS: survivors, search grid, task sharing, group slots."""
import math

import numpy as np

CELL = 30.0
#              survivors, time limit s
DIFFICULTY = {'easy': (4, 900), 'normal': (6, 720), 'hard': (8, 600)}


def hex_slots(n, spacing=6.5):
    """n points around (0, 0), at least `spacing` apart, nearest first."""
    pts = [(spacing * (i + j / 2), spacing * j * math.sqrt(3) / 2) for i in range(-5, 6) for j in range(-5, 6)]
    return sorted(pts, key=lambda p: (round(math.hypot(*p), 3), math.atan2(p[1], p[0])))[:n]


def share_slots(positions, target):
    """Give every drone its own slot around a shared target; drones with the longest trip choose first."""
    free = [(target[0] + dx, target[1] + dy) for dx, dy in hex_slots(len(positions))]
    out = {}
    for name in sorted(positions, key=lambda n: (-math.dist(positions[n], target), n)):
        best = min(free, key=lambda s: math.dist(s, positions[name]))
        free.remove(best)
        out[name] = best
    return out


def place_survivors(terrain, count, seed):
    rng = np.random.default_rng([seed, 303])
    out = []
    for _ in range(20000):
        if len(out) == count:
            break
        x, y = rng.uniform(-128, 128, 2)
        if math.hypot(x + 120, y) < 55 or terrain.slope(x, y) > 0.6:
            continue
        z = float(terrain.height(x, y))
        if terrain.distance_to_obstacle(x, y, z + 1) < 3 or any(math.dist((x, y), s[:2]) < 38 for s in out):
            continue
        out.append((float(x), float(y), z))
    return out


def sensor_radius(visibility):
    """How far from straight below a drone can still recognise a person."""
    return 26.0 * float(np.clip(visibility / 250.0, 0.45, 1.0))


class SearchGrid:
    """Cells to visit. When a sweep ends with people still missing, the next sweep is shifted half a cell."""

    def __init__(self):
        self.sweep = 0
        self.start_sweep()

    def start_sweep(self):
        off = CELL / 2 if self.sweep % 2 else 0.0
        axis = np.arange(-120, 121, CELL)
        if off:
            axis = axis[:-1] + off
        self.cells = [(float(x), float(y)) for y in axis for x in axis]
        self.done = [False] * len(self.cells)
        self.skipped = set()
        self.sweep += 1

    def blocked(self, i, zones):
        x, y = self.cells[i]
        return any(math.hypot(x - z[0], y - z[1]) < z[2] + 5 for z in zones)

    def visit(self, x, y, reach=9.0):
        for i, c in enumerate(self.cells):
            if not self.done[i] and math.hypot(c[0] - x, c[1] - y) < reach:
                self.done[i] = True

    def coverage(self):
        return sum(self.done) / len(self.done)

    def finished(self, zones):
        return all(d or i in self.skipped or self.blocked(i, zones) for i, d in enumerate(self.done))

    def choose(self, pos, other_targets, taken, zones):
        """Nearest open cell, with a bonus for keeping away from where the others are heading."""
        best, best_cost = None, float('inf')
        for i, c in enumerate(self.cells):
            if self.done[i] or i in taken or i in self.skipped or self.blocked(i, zones):
                continue
            cost = math.dist(c, pos)
            if other_targets:
                cost -= 0.4 * min(70.0, min(math.dist(c, o) for o in other_targets))
            if cost < best_cost:
                best, best_cost = i, cost
        return best

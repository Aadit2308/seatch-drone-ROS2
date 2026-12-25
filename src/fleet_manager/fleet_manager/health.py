"""Battery, radio link and fault models. Pure logic, no ROS."""
import math
from dataclasses import dataclass, field

import numpy as np

#              flight endurance s, faults per drone per hour of flight
DIFFICULTY = {'easy': (900.0, 0.0), 'normal': (600.0, 4.0), 'hard': (420.0, 7.0)}
RELAYS = [(-120, 0, 12), (64, 63, 58), (-92, 78, 50), (-37, -43, 48)]   # base + the three summit masts
LOW_BATTERY, DEAD_BATTERY = 20.0, 3.0


@dataclass
class DroneHealth:
    battery: float = 100.0
    link: float = 1.0
    latency: float = 0.05
    loss: float = 0.0
    fault: str = ''
    returning: bool = False
    flown: bool = False
    queue: list = field(default_factory=list)     # radio messages in flight: [deliver_at, tries, msg]


def battery_step(level, dt, flying, speed, climb, endurance):
    if not flying:
        return level
    load = 0.75 + 0.25 * (speed / 7.0) ** 2 + 0.12 * max(0.0, climb)
    return max(0.0, level - 100.0 * dt / endurance * load)


def link_quality(terrain, pos, visibility):
    """Best quality over all relays: falls with distance, blocked terrain and bad weather."""
    best = 0.0
    weather = 0.15 * max(0.0, 1 - visibility / 300.0)
    for r in RELAYS:
        d = math.dist(pos, r)
        q = 1.0 - d / 330.0 - weather
        if q > best and not terrain.line_of_sight(r, (pos[0], pos[1], pos[2] + 1.0)):
            q -= 0.35
        best = max(best, q)
    return float(np.clip(best, 0.0, 1.0))


def link_effects(q):
    """quality -> (delay in seconds, packet loss 0..1)"""
    return 0.05 + 0.6 * (1 - q) ** 2, float(np.clip(1.1 - 2.2 * q, 0.01, 0.95))


def deliver(queue, now, loss, rng, send, retry=1.0, max_tries=12):
    """Simulated radio: every message is delayed and may be lost, then sent again."""
    keep = []
    for item in queue:
        if now < item[0]:
            keep.append(item)
        elif rng.random() >= loss:
            send(item[2])
        elif item[1] < max_tries:
            keep.append([now + retry, item[1] + 1, item[2]])
    queue[:] = keep

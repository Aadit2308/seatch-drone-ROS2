"""Watches a running simulation and checks it against the exact map geometry.

It does not trust the navigation code: distances are recomputed from /tf and obstacles.csv.
"""
import itertools
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from simulation_world.terrain_map import TerrainMap
from swarm_interfaces.msg import Environment, FleetStatus, MissionEvent, MissionStatus
from swarm_interfaces.srv import AssignDestination, ConfigureFleet, MissionControl, SetEnvironment
from tf2_msgs.msg import TFMessage

class Monitor(Node):
    def __init__(self):
        super().__init__('scenario_monitor')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = TerrainMap()
        self.pos, self.fleet, self.mission, self.env = {}, None, None, None
        self.events, self.plans, self.sim = [], {}, 0.0
        self.reset_stats()
        self.create_subscription(TFMessage, '/tf', self.on_tf, 50)
        self.create_subscription(FleetStatus, '/fleet/status', lambda m: setattr(self, 'fleet', m), 5)
        self.create_subscription(MissionStatus, '/mission/status', lambda m: setattr(self, 'mission', m), latched)
        self.create_subscription(Environment, '/environment', lambda m: setattr(self, 'env', m), latched)
        self.create_subscription(MissionEvent, '/mission/events', self.events.append, 50)
        self.create_subscription(Clock, '/clock', self.on_clock, 5)
        self.srv = {'assign': self.create_client(AssignDestination, '/mission/assign'),
                    'control': self.create_client(MissionControl, '/mission/control'),
                    'fleet': self.create_client(ConfigureFleet, '/fleet/configure'),
                    'env': self.create_client(SetEnvironment, '/environment/set')}

    def reset_stats(self):
        self.min_sep, self.min_obstacle, self.min_ground, self.max_tilt = 1e9, 1e9, 1e9, 0.0
        self.ground_who = ''
        self.sep_who, self.obstacle_who, self.samples, self.zone_time = '', '', 0, 0.0
        self.travel = {}

    def on_clock(self, m):
        self.sim = m.clock.sec + m.clock.nanosec * 1e-9

    def on_tf(self, m):
        now = {}
        for t in m.transforms:
            p, q = t.transform.translation, t.transform.rotation
            name = t.child_frame_id.split('/')[0]
            now[name] = (p.x, p.y, p.z)
            up = 1 - 2 * (q.x * q.x + q.y * q.y)
            if name in self.pos:
                self.travel[name] = self.travel.get(name, 0.0) + math.dist(now[name], self.pos[name])
            agl = p.z - float(self.map.height(p.x, p.y))
            if agl > 2.0:
                self.max_tilt = max(self.max_tilt, math.degrees(math.acos(max(-1, min(1, up)))))
                d = self.map.distance_to_obstacle(p.x, p.y, p.z)
                if d < self.min_obstacle:
                    self.min_obstacle, self.obstacle_who = d, f'{name} at ({p.x:.0f}, {p.y:.0f}, {p.z:.0f})'
                if self.env and any(math.hypot(p.x - z.x, p.y - z.y) < z.radius for z in self.env.zones):
                    self.zone_time += 0.1
            if agl < self.min_ground:
                self.min_ground, self.ground_who = agl, f'{name} at ({p.x:.0f}, {p.y:.0f}) slope {float(self.map.slope(p.x, p.y)):.2f}'
        for a, b in itertools.combinations(now, 2):
            if now[a][2] > float(self.map.height(*now[a][:2])) + 1.5:
                d = math.dist(now[a], now[b])
                if d < self.min_sep:
                    self.min_sep, self.sep_who = d, f'{a}/{b}'
        self.pos.update(now)
        self.samples += 1

    # ---------------- helpers for scenarios ----------------
    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, condition, sim_seconds, wall_seconds=900):
        start, wall = self.sim, time.time()
        while time.time() - wall < wall_seconds:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
            if self.sim - start > sim_seconds:
                break
        return False

    def call(self, which, **fields):
        cli = self.srv[which]
        if not cli.wait_for_service(20):
            raise RuntimeError(f'service {which} is not available')
        req = cli.srv_type.Request()
        for k, v in fields.items():
            setattr(req, k, v)
        f = cli.call_async(req)
        rclpy.spin_until_future_complete(self, f, timeout_sec=15)
        if f.result() is None:
            raise RuntimeError(f'service {which} did not answer')
        return f.result()

    def assign(self, drones, x, y, z=0.0, land=False):
        r = AssignDestination.Request(drones=drones, land=land)
        r.target.x, r.target.y, r.target.z = float(x), float(y), float(z)
        return self.call('assign', drones=r.drones, target=r.target, land=land)

    def drone(self, name):
        return next(d for d in self.fleet.drones if d.name == name)

    def ready(self, n):
        return (self.fleet is not None and self.mission is not None and len(self.fleet.drones) == n and len(self.pos) >= n
                and all(d.detail != 'spawning' for d in self.fleet.drones))

    def stats(self):
        r = lambda v: None if v > 1e8 else round(v, 2)
        return {'closest_drones_m': r(self.min_sep), 'closest_drones': self.sep_who,
                'closest_obstacle_m': r(self.min_obstacle), 'closest_obstacle': self.obstacle_who,
                'lowest_agl_m': r(self.min_ground), 'lowest': self.ground_who, 'max_tilt_deg': round(self.max_tilt, 1),
                'seconds_in_no_fly_zones': round(self.zone_time, 1), 'samples': self.samples}

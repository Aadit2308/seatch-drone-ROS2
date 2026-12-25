"""Registers and spawns drones, simulates battery, radio and faults, publishes /fleet/status."""
import math
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from sensor_msgs.msg import BatteryState
from simulation_world.terrain_map import HOME, TerrainMap, home_slot
from std_srvs.srv import Trigger
from swarm_interfaces.msg import DroneStatus, Environment, FleetStatus, MissionEvent, NavCommand, NavStatus
from swarm_interfaces.srv import ConfigureFleet
from tf2_msgs.msg import TFMessage

from fleet_manager.health import (DEAD_BATTERY, DIFFICULTY, LOW_BATTERY, DroneHealth, battery_step, deliver,
                                  link_effects, link_quality)

MAX_DRONES = 15
NAV_TEXT = {NavStatus.GROUNDED: 'on the ground', NavStatus.PLANNING: 'planning route', NavStatus.FLYING: 'en route',
            NavStatus.ARRIVED: 'at destination', NavStatus.LANDING: 'landing', NavStatus.HOLDING: 'holding position',
            NavStatus.NO_PATH: 'no safe route'}


class Drone:
    def __init__(self, slot):
        self.slot = slot
        self.name = f'drone_{slot + 1:02d}'
        self.health = DroneHealth()
        self.pos = None
        self.vel = np.zeros(3)
        self.stamp = 0.0
        self.yaw = 0.0
        self.nav = NavStatus()
        self.spawn_sent = -1e9            # when the last spawn request went out
        self.handles = []


class FleetNode(Node):
    def __init__(self):
        super().__init__('fleet_manager')
        self.count = self.declare_parameter('drones', 12).value
        self.terrain = TerrainMap()
        self.drones = {}
        self.env = Environment(visibility=600.0, difficulty='normal', seed=1)
        self.last = None
        self.settle_until = -1.0
        self.local_id = 1 << 30                  # ids for commands created here, never clash with missions
        self.rng = np.random.default_rng([1, 202])
        with open(os.path.join(get_package_share_directory('drone_description'), 'models', 'sar_drone', 'model.sdf')) as f:
            self.sdf = f.read()

        self.pub = self.create_publisher(FleetStatus, '/fleet/status', 5)
        self.events = self.create_publisher(MissionEvent, '/mission/events', 20)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 10)
        self.create_subscription(Environment, '/environment', self.on_env,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(ConfigureFleet, '/fleet/configure', self.on_configure)
        self.create_service(Trigger, '/fleet/reset', self.on_reset)
        self.spawn_cli = self.create_client(SpawnEntity, '/world/sar/create')
        self.delete_cli = self.create_client(DeleteEntity, '/world/sar/remove')
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.spawn_missing)
        self.ticks = 0
        self.set_count(self.count)

    # ---------------- registration ----------------
    def set_count(self, n):
        n = max(1, min(MAX_DRONES, n))
        while len(self.drones) > n:
            self.remove(sorted(self.drones)[-1])
        slot = 0
        while len(self.drones) < n:
            if f'drone_{slot + 1:02d}' not in self.drones:
                self.add(slot)
            slot += 1

    def add(self, slot):
        d = Drone(slot)
        ns = f'/friendly/{d.name}'
        d.nav_pub = self.create_publisher(NavCommand, ns + '/nav_command', 10)
        d.battery_pub = self.create_publisher(BatteryState, ns + '/battery', 2)
        d.handles = [
            self.create_subscription(NavStatus, ns + '/nav_status', lambda m, d=d: setattr(d, 'nav', m), 5),
            self.create_subscription(NavCommand, ns + '/uplink', lambda m, d=d: self.on_uplink(d, m), 10)]
        self.drones[d.name] = d

    def remove(self, name):
        d = self.drones.pop(name)
        for h in d.handles:
            self.destroy_subscription(h)
        self.destroy_publisher(d.nav_pub)
        self.destroy_publisher(d.battery_pub)
        req = DeleteEntity.Request()
        req.entity.name, req.entity.type = name, Entity.MODEL
        self.delete_cli.call_async(req)

    def spawn_missing(self):
        if not self.spawn_cli.service_is_ready():
            return
        for d in self.drones.values():
            # a request can get lost while services are still connecting, so ask again after 4 s
            if d.pos is None and self.now() - d.spawn_sent > 4.0:
                x, y = home_slot(d.slot)
                req = SpawnEntity.Request()
                f = req.entity_factory
                f.name, f.sdf, f.allow_renaming = d.name, self.sdf, False
                f.pose.position.x, f.pose.position.y = x, y
                f.pose.position.z = float(self.terrain.height(x, y)) + 0.2
                d.spawn_sent = self.now()
                self.spawn_cli.call_async(req)

    # ---------------- inputs ----------------
    def on_env(self, m):
        if m.seed != self.env.seed:
            self.rng = np.random.default_rng([m.seed, 202])
        self.env = m

    def on_tf(self, m):
        for t in m.transforms:
            d = self.drones.get(t.child_frame_id.split('/')[0])
            if d is None:
                continue
            p, q = t.transform.translation, t.transform.rotation
            new, now = np.array([p.x, p.y, p.z]), t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            if d.pos is not None and now > d.stamp:
                v = (new - d.pos) / (now - d.stamp)
                # a reset moves drones instantly; that jump is not flight and must not drain the battery
                d.vel = np.zeros(3) if np.linalg.norm(v) > 40 else d.vel + 0.5 * (v - d.vel)
            d.pos, d.stamp = new, now
            d.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_uplink(self, d, m):
        h = d.health
        if h.fault or (h.returning and m.command != NavCommand.GOTO_LAND):
            return                                     # already coming home or down
        h.queue = [q for q in h.queue if q[2].id > m.id]
        h.queue.append([self.now() + h.latency, 1, m])

    def on_configure(self, req, res):
        res.success = True
        if req.action == 'set_count':
            self.set_count(req.count)
            res.message = f'Fleet has {len(self.drones)} drones'
        elif req.action == 'add':
            res.success = len(self.drones) < MAX_DRONES
            if res.success:
                self.set_count(len(self.drones) + 1)
            res.message = 'Drone added' if res.success else f'The limit is {MAX_DRONES} drones'
        elif req.action == 'remove' and req.drone in self.drones:
            res.success = len(self.drones) > 1
            if res.success:
                self.remove(req.drone)
            res.message = f'{req.drone} removed' if res.success else 'At least one drone must stay'
        elif req.action == 'fault' and req.drone in self.drones:
            self.fail(self.drones[req.drone], 'motor fault (triggered by operator)')
            res.message = f'{req.drone} is making an emergency landing'
        else:
            res.success, res.message = False, 'Unknown action or drone'
        return res

    def on_reset(self, _, res):
        self.rng = np.random.default_rng([self.env.seed, 202])
        for d in self.drones.values():
            d.health = DroneHealth()
            d.vel = np.zeros(3)
        self.settle_until = self.now() + 1.0       # the other nodes reset at slightly different moments
        res.success = True
        return res

    # ---------------- simulation ----------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def order(self, d, command, x=0.0, y=0.0):
        """Onboard decision, so it does not go over the radio."""
        self.local_id += 1
        m = NavCommand(id=self.local_id, command=command)
        m.target.x, m.target.y, m.target.z = float(x), float(y), 14.0
        d.health.queue.clear()
        d.nav_pub.publish(m)

    def event(self, kind, d, text):
        e = MissionEvent(kind=kind, drone=d.name, text=text, stamp=self.get_clock().now().to_msg())
        if d.pos is not None:
            e.position.x, e.position.y, e.position.z = map(float, d.pos)
        self.events.publish(e)

    def fail(self, d, why):
        if not d.health.fault:
            d.health.fault = why
            self.order(d, NavCommand.LAND)
            self.event('fault', d, f'{d.name}: {why}, emergency landing')

    def tick(self):
        now = self.now()
        dt = 0.0 if self.last is None else min(max(now - self.last, 0.0), 0.5)
        self.last = now
        self.ticks += 1
        endurance, faults = DIFFICULTY.get(self.env.difficulty, DIFFICULTY['normal'])
        out = FleetStatus(stamp=self.get_clock().now().to_msg())
        for d in self.drones.values():
            h = d.health
            grounded = d.nav.state == NavStatus.GROUNDED
            flying = d.pos is not None and not grounded and d.nav.altitude_agl > 0.8
            if now < self.settle_until:
                h = d.health = DroneHealth()
                flying = False
            h.flown |= flying
            if d.pos is not None:
                h.battery = battery_step(h.battery, dt, flying, float(np.linalg.norm(d.vel)), d.vel[2], endurance)
                at_home = grounded and math.hypot(d.pos[0] - HOME[0], d.pos[1] - HOME[1]) < 30
                if at_home and not h.fault:
                    h.returning = False
                    h.battery = min(100.0, h.battery + 3.0 * dt)
                if (self.ticks + d.slot) % 10 == 0:
                    h.link = link_quality(self.terrain, d.pos, self.env.visibility)
                    h.latency, h.loss = link_effects(h.link)
                deliver(h.queue, now, h.loss, self.rng, d.nav_pub.publish)
                if flying and not h.fault:
                    if self.rng.random() < faults / 3600.0 * dt:
                        self.fail(d, str(self.rng.choice(['motor fault', 'sensor fault', 'power fault'])))
                    elif h.battery < DEAD_BATTERY:
                        self.fail(d, 'battery empty')
                    elif h.battery < LOW_BATTERY and not h.returning:
                        h.returning = True
                        self.order(d, NavCommand.GOTO_LAND, *home_slot(d.slot))
                        self.event('battery', d, f'{d.name}: battery low, returning to recharge')
            out.drones.append(self.status(d, grounded))
            if self.ticks % 10 == 0:
                d.battery_pub.publish(BatteryState(percentage=h.battery / 100.0, present=True))
        if self.ticks % 2 == 0:
            out.drones.sort(key=lambda s: s.name)
            self.pub.publish(out)

    def status(self, d, grounded):
        h, n, s = d.health, d.nav, DroneStatus(name=d.name)
        s.detail = NAV_TEXT.get(n.state, '')
        if h.fault:
            s.state, s.detail = 'FAILED', h.fault
        elif d.pos is None:
            s.state, s.detail = 'READY', 'spawning'
        elif grounded:
            s.state = 'LANDED' if h.flown else 'READY'
            if h.battery < 95:
                s.detail = 'recharging' if math.hypot(d.pos[0] - HOME[0], d.pos[1] - HOME[1]) < 30 else s.detail
        elif h.returning:
            s.state = 'RETURNING'
        else:
            s.state = 'HOLDING' if n.state in (NavStatus.ARRIVED, NavStatus.HOLDING, NavStatus.NO_PATH) else 'FLYING'
        if d.pos is not None:
            s.position.x, s.position.y, s.position.z = map(float, d.pos)
        s.yaw, s.speed, s.altitude_agl = float(d.yaw), float(np.linalg.norm(d.vel)), n.altitude_agl
        s.battery, s.link_quality, s.latency_ms, s.packet_loss = h.battery, h.link, h.latency * 1000.0, h.loss
        s.has_goal, s.goal = n.has_goal, n.goal
        s.progress = float(np.clip(1 - n.remaining / n.total, 0, 1)) if n.has_goal and n.total > 0.1 else 0.0
        return s


def main():
    rclpy.init()
    try:
        rclpy.spin(FleetNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()

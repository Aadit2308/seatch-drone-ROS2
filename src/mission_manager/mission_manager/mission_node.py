"""Mission state, destinations and the search-and-rescue coordinator."""
import math
import threading

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.srv import ControlWorld
from simulation_world.terrain_map import TerrainMap, home_slot
from std_srvs.srv import Trigger
from swarm_interfaces.action import FlyTo
from swarm_interfaces.msg import Environment, FleetStatus, MissionEvent, MissionStatus, NavCommand, NavStatus
from swarm_interfaces.srv import AssignDestination, MissionControl
from visualization_msgs.msg import Marker, MarkerArray

from mission_manager.search import DIFFICULTY, SearchGrid, place_survivors, sensor_radius, share_slots

SEARCH_AGL = 14.0


class Order:
    """The latest instruction for one drone."""

    def __init__(self, ident, kind, target, cell=None):
        self.id, self.kind, self.target, self.cell = ident, kind, target, cell    # kind: manual, search, home
        self.done = False
        self.failed = ''
        self.age = 0.0
        self.no_path = 0.0


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.lock = threading.RLock()
        self.terrain = TerrainMap()
        self.fleet = {}
        self.nav = {}
        self.links = {}
        self.env = Environment(visibility=600.0, difficulty='normal', seed=1)
        self.ident = 0
        self.last = None
        self.clear()

        group = ReentrantCallbackGroup()
        logic = MutuallyExclusiveCallbackGroup()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(MissionStatus, '/mission/status', latched)
        self.event_pub = self.create_publisher(MissionEvent, '/mission/events', 20)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission/markers', latched)
        self.create_subscription(FleetStatus, '/fleet/status', self.on_fleet, 5, callback_group=logic)
        self.create_subscription(Environment, '/environment', self.on_env, latched, callback_group=logic)
        self.create_service(AssignDestination, '/mission/assign', self.on_assign, callback_group=logic)
        self.create_service(MissionControl, '/mission/control', self.on_control, callback_group=logic)
        self.world = self.create_client(ControlWorld, '/world/sar/control', callback_group=group)
        self.resets = [self.create_client(Trigger, s, callback_group=group) for s in (
            '/safe_navigation/reset', '/drone_simulation/reset', '/fleet/reset', '/environment/reset')]
        ActionServer(self, FlyTo, '/mission/fly_to', self.run_fly_to, callback_group=group,
                     goal_callback=self.accept_fly_to, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(0.5, self.tick, callback_group=logic)

    # ---------------- state ----------------
    def clear(self):
        self.state, self.mode, self.elapsed = 'READY', 'search', 0.0
        self.orders, self.pending = {}, {}
        self.grid = SearchGrid()
        self.found, self.seen = [], {}
        self.completed = 0
        self.going_home = False
        self.outcome = None
        self.new_survivors()

    def new_survivors(self):
        count, self.limit = DIFFICULTY.get(self.env.difficulty, DIFFICULTY['normal'])
        self.survivors = place_survivors(self.terrain, count, self.env.seed)

    def on_env(self, m):
        with self.lock:
            changed = (m.seed, m.difficulty) != (self.env.seed, self.env.difficulty)
            self.env = m
            if changed and self.state == 'READY':
                self.new_survivors()

    def on_fleet(self, m):
        with self.lock:
            self.fleet = {d.name: d for d in m.drones}
            for n in self.fleet:
                if n not in self.links:
                    ns = f'/friendly/{n}'
                    self.links[n] = (self.create_publisher(NavCommand, ns + '/uplink', 10),
                                     self.create_subscription(NavStatus, ns + '/nav_status',
                                                              lambda s, n=n: self.nav.__setitem__(n, s), 5))
            for n in [n for n in self.links if n not in self.fleet]:
                pub, sub = self.links.pop(n)
                self.destroy_publisher(pub)
                self.destroy_subscription(sub)
                for store in (self.nav, self.orders, self.pending):
                    store.pop(n, None)

    def event(self, kind, text, drone='', pos=None):
        e = MissionEvent(kind=kind, drone=drone, text=text, stamp=self.get_clock().now().to_msg())
        if pos is not None:
            e.position.x, e.position.y, e.position.z = map(float, pos)
        self.event_pub.publish(e)

    # ---------------- commands ----------------
    def available(self, n):
        d = self.fleet.get(n)
        return d is not None and d.state not in ('FAILED', 'RETURNING') and d.detail not in ('spawning',)

    def send(self, n, kind, x, y, agl, land, cell=None):
        self.ident += 1
        m = NavCommand(id=self.ident, command=NavCommand.GOTO_LAND if land else NavCommand.GOTO)
        m.target.x, m.target.y, m.target.z = float(x), float(y), float(agl)
        self.orders[n] = Order(self.ident, kind, (x, y), cell)
        self.links[n][0].publish(m)
        return self.orders[n]

    def on_assign(self, req, res):
        with self.lock:
            unknown = [n for n in req.drones if n not in self.fleet]
            names = [n for n in (req.drones or sorted(self.fleet)) if self.available(n)]
            t = req.target
            if unknown:
                res.message = f'Unknown drone: {", ".join(unknown)}'
            elif not names:
                res.message = 'None of these drones can take orders right now'
            elif not all(map(math.isfinite, (t.x, t.y, t.z))) or max(abs(t.x), abs(t.y)) > 146:
                res.message = 'That point is outside the map'
            elif any(math.hypot(t.x - z.x, t.y - z.y) < z.radius for z in self.env.zones):
                res.message = 'That point is inside a no-fly zone'
            else:
                pos = {n: (self.fleet[n].position.x, self.fleet[n].position.y) for n in names}
                for n, slot in share_slots(pos, (t.x, t.y)).items():
                    slot = tuple(max(-143.0, min(143.0, c)) for c in slot)
                    self.pending[n] = (slot[0], slot[1], t.z or 12.0, req.land)
                if self.state in ('SUCCESS', 'FAILED'):       # give new orders after a finished mission
                    self.state, self.mode, self.going_home, self.outcome = 'RUNNING', 'manual', False, None
                if self.state == 'RUNNING':
                    self.flush_pending()
                res.success = True
                res.message = (f'{len(names)} drone{"s" if len(names) > 1 else ""} '
                               + ('on the way' if self.state == 'RUNNING' else 'ready to go. Press Start'))
        return res

    def flush_pending(self):
        for n, (x, y, agl, land) in list(self.pending.items()):
            if self.available(n):
                self.send(n, 'manual', x, y, agl, land)
        self.pending.clear()

    def pause(self, paused):
        req = ControlWorld.Request()
        req.world_control.pause = paused
        self.world.call_async(req)

    def on_control(self, req, res):
        with self.lock:
            c = req.command
            res.success = True
            if c == 'start' and self.state == 'READY':
                self.mode = req.mode or 'search'
                if self.mode == 'manual' and not self.pending:
                    res.success, res.message = False, 'Give at least one drone a destination first'
                    return res
                self.state = 'RUNNING'
                self.flush_pending()
                res.message = 'Mission started'
                self.event('mission', f'{"Search" if self.mode == "search" else "Destination"} mission started')
            elif c == 'pause' and self.state == 'RUNNING':
                self.state, res.message = 'PAUSED', 'Paused'
                self.pause(True)
            elif c == 'resume' and self.state == 'PAUSED':
                self.state, res.message = 'RUNNING', 'Resumed'
                self.pause(False)
            elif c == 'return_home' and self.state == 'RUNNING':
                self.recall()
                res.message = 'All drones are returning'
            elif c == 'reset':
                self.pause(False)
                for cli in self.resets:
                    cli.call_async(Trigger.Request())
                self.clear()
                res.message = 'Simulation reset'
                self.event('reset', 'Simulation reset')
            else:
                res.success, res.message = False, f'Cannot {c.replace("_", " ")} while {self.state.lower()}'
            self.publish()
        return res

    def recall(self):
        self.going_home = True
        self.pending.clear()
        for n, d in self.fleet.items():
            if self.available(n) and d.state not in ('READY', 'LANDED'):
                x, y = home_slot(int(n.split('_')[1]) - 1)
                self.send(n, 'home', x, y, SEARCH_AGL, True)

    # ---------------- FlyTo action ----------------
    def accept_fly_to(self, g):
        return GoalResponse.ACCEPT if g.drone in self.fleet else GoalResponse.REJECT

    def run_fly_to(self, handle):
        g, result = handle.request, FlyTo.Result()
        req = AssignDestination.Request(drones=[g.drone], target=g.target, land=g.land)
        res = self.on_assign(req, AssignDestination.Response())
        if not res.success or self.state != 'RUNNING':
            result.message = res.message if not res.success else 'Start the mission first'
            handle.abort()
            return result
        with self.lock:
            order = self.orders[g.drone]
        while rclpy.ok():
            self.get_clock().sleep_for(rclpy.duration.Duration(seconds=0.5))
            d, n = self.fleet.get(g.drone), self.nav.get(g.drone)
            if order.done:
                result.success, result.message = True, 'Arrived'
                handle.succeed()
                return result
            if d is None or d.state in ('FAILED', 'RETURNING') or order.failed or self.orders.get(g.drone) is not order:
                result.message = order.failed or 'Drone unavailable or given another order'
                handle.abort()
                return result
            if handle.is_cancel_requested:
                with self.lock:
                    self.ident += 1
                    self.links[g.drone][0].publish(NavCommand(id=self.ident, command=NavCommand.HOLD))
                    self.orders.pop(g.drone, None)
                result.message = 'Cancelled'
                handle.canceled()
                return result
            handle.publish_feedback(FlyTo.Feedback(remaining=n.remaining if n else 0.0, state=d.detail))
        return result

    # ---------------- mission logic, twice per simulated second ----------------
    def tick(self):
        with self.lock:
            now = self.get_clock().now().nanoseconds * 1e-9
            dt = 0.0 if self.last is None else min(max(now - self.last, 0.0), 2.0)
            self.last = now
            if self.state == 'RUNNING':
                self.elapsed += dt
                self.check_orders(dt)
                if self.mode == 'search':
                    self.search(dt)
                self.check_end()
            self.publish()

    def check_orders(self, dt):
        for n, o in list(self.orders.items()):
            nav, d = self.nav.get(n), self.fleet.get(n)
            if o.done or o.failed or nav is None or d is None:
                continue
            o.age += dt
            if d.state in ('FAILED', 'RETURNING'):
                o.failed = 'drone unavailable'
                if o.kind == 'manual':
                    self.event('failed', f'{n} did not reach its destination ({d.detail})', n)
                continue
            if nav.command_id != o.id:
                continue                                  # the radio message has not arrived yet
            if nav.state in (NavStatus.ARRIVED, NavStatus.GROUNDED) and o.age > 1.0:
                o.done = True
                if o.kind == 'manual':
                    self.completed += 1
                    self.event('arrived', f'{n} reached its destination', n)
            o.no_path = o.no_path + dt if nav.state == NavStatus.NO_PATH else 0.0
            if o.no_path > 8:
                o.failed = 'no safe route'
                if o.kind == 'manual':
                    self.event('failed', f'{n}: no safe route to that destination', n)

    def search(self, dt):
        zones = [(z.x, z.y, z.radius) for z in self.env.zones]
        radius = sensor_radius(self.env.visibility)
        for n, d in self.fleet.items():
            if d.state not in ('FLYING', 'HOLDING', 'RETURNING') or d.altitude_agl < 3:
                continue
            p = d.position
            self.grid.visit(p.x, p.y)
            for i, s in enumerate(self.survivors):
                if s in self.found or math.hypot(s[0] - p.x, s[1] - p.y) > radius or d.altitude_agl > 32:
                    continue
                if not self.terrain.line_of_sight((p.x, p.y, p.z), (s[0], s[1], s[2] + 1.5)):
                    continue
                self.seen[i] = self.seen.get(i, 0.0) + dt
                if self.seen[i] >= 1.0:                   # must be in view for a full second
                    self.found.append(s)
                    self.event('found', f'{n} found person {len(self.found)} of {len(self.survivors)}', n, s)
        if self.going_home:
            return
        if len(self.found) == len(self.survivors):
            self.outcome = 'SUCCESS'
            self.event('mission', 'Everyone is found. Drones are returning')
            self.recall()
            return
        for o in self.orders.values():                    # cells that cannot be reached this sweep
            if o.kind == 'search' and o.failed == 'no safe route':
                self.grid.skipped.add(o.cell)
        if self.grid.finished(zones):
            self.grid.start_sweep()
            self.orders = {n: o for n, o in self.orders.items() if o.kind != 'search'}
            self.event('mission', f'Area searched, {len(self.survivors) - len(self.found)} still missing. Starting sweep {self.grid.sweep}')
        open_order = lambda o: not (o.done or o.failed)
        for n in sorted(self.fleet):
            d = self.fleet[n]
            if not self.available(n) or d.battery < 30 or d.detail == 'recharging' and d.battery < 90:
                continue
            o = self.orders.get(n)
            if o and open_order(o):
                stuck = o.age > 75
                if o.kind == 'manual' or not (self.grid.done[o.cell] or self.grid.blocked(o.cell, zones) or stuck):
                    continue
            busy = [x for m, x in self.orders.items() if m != n and x.kind == 'search' and open_order(x)]
            i = self.grid.choose((d.position.x, d.position.y), [x.target for x in busy], {x.cell for x in busy}, zones)
            if i is not None:
                self.send(n, 'search', *self.grid.cells[i], SEARCH_AGL, False, i)

    def check_end(self):
        alive = [d for d in self.fleet.values() if d.state != 'FAILED']
        down = all(d.state in ('READY', 'LANDED') for d in alive)
        if self.mode == 'manual' and not self.going_home:
            mine = [o for o in self.orders.values() if o.kind == 'manual']
            if mine and all(o.done or o.failed for o in mine):
                bad = sum(bool(o.failed) for o in mine)
                self.finish('FAILED' if bad else 'SUCCESS', f'{len(mine) - bad} of {len(mine)} drones reached their destination')
            return
        if not alive:
            self.finish('FAILED', 'No working drones left')
        elif self.going_home and down and self.elapsed > 3:
            ok = self.mode == 'manual' or self.outcome == 'SUCCESS'
            self.finish('SUCCESS' if ok else 'FAILED', f'Fleet is down. Found {len(self.found)} of {len(self.survivors)} people'
                        if self.mode == 'search' else 'Fleet is back at base')
        elif self.mode == 'search' and self.elapsed > self.limit and not self.going_home:
            self.event('mission', 'Time is up. Drones are returning')
            self.recall()

    def finish(self, state, text):
        self.state = state
        self.event('success' if state == 'SUCCESS' else 'failed', f'{text}. Time {self.elapsed:.0f} s')
        if self.mode == 'manual':
            self.orders.clear()

    def completion(self):
        if self.mode == 'manual':
            mine = [(n, o) for n, o in self.orders.items() if o.kind == 'manual']
            if not mine:
                return 1.0 if self.state == 'SUCCESS' else 0.0
            return sum(1.0 if o.done else 0.0 if o.failed or n not in self.fleet else self.fleet[n].progress for n, o in mine) / len(mine)
        return len(self.found) / max(1, len(self.survivors))

    def publish(self):
        m = MissionStatus(state=self.state, mode=self.mode, elapsed=float(self.elapsed), time_limit=float(self.limit),
                          survivors_total=len(self.survivors), coverage=float(self.grid.coverage()),
                          completion=float(self.completion()), destinations_completed=self.completed,
                          cells=self.grid.done)
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, s in enumerate(self.found):
            k = Marker(ns='people', id=i, type=Marker.SPHERE)
            k.header.frame_id = 'world'
            k.pose.position.x, k.pose.position.y, k.pose.position.z = s
            k.pose.orientation.w = 1.0
            k.scale.x = k.scale.y = k.scale.z = 3.0
            k.color.r, k.color.g, k.color.b, k.color.a = 1.0, 0.8, 0.1, 1.0
            markers.markers.append(k)
            m.survivors_found.append(k.pose.position)
        for i, z in enumerate(self.env.zones):
            k = Marker(ns='no_fly', id=i, type=Marker.CYLINDER)
            k.header.frame_id = 'world'
            k.pose.position.x, k.pose.position.y, k.pose.position.z = z.x, z.y, 45.0
            k.pose.orientation.w = 1.0
            k.scale.x = k.scale.y = 2.0 * z.radius
            k.scale.z = 90.0
            k.color.r, k.color.a = 0.9, 0.25
            markers.markers.append(k)
        for i, d in enumerate(self.fleet.values()):
            k = Marker(ns='drones', id=i, type=Marker.CYLINDER)
            k.header.frame_id = f'{d.name}/base_link'
            k.frame_locked = True
            k.pose.orientation.w = 1.0
            k.scale.x = k.scale.y = 2.0
            k.scale.z = 0.5
            k.color.r, k.color.g, k.color.b, k.color.a = (0.6, 0.1, 0.1, 1.0) if d.state == 'FAILED' else (1.0, 0.5, 0.1, 1.0)
            markers.markers.append(k)
        self.status_pub.publish(m)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(MissionNode())
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()

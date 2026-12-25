"""Web dashboard. Serves the 3D page, streams live state, turns button clicks into ROS 2 service calls."""
import base64
import json
import mimetypes
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from simulation_world.terrain_map import HOME, SIZE_XY, SIZE_Z, TerrainMap
from swarm_interfaces.msg import Environment, FleetStatus, MissionEvent, MissionStatus
from swarm_interfaces.srv import AssignDestination, ConfigureFleet, MissionControl, SetEnvironment
from tf2_msgs.msg import TFMessage

from dashboard.system_load import LoadMeter

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
r2 = lambda v: round(float(v), 2)
xyz = lambda p: [r2(p.x), r2(p.y), r2(p.z)]


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 8080).value
        self.profile = self.declare_parameter('profile', 'lightweight').value
        self.web = os.path.join(get_package_share_directory('dashboard'), 'web')
        self.lock = threading.Lock()
        self.poses, self.fleet, self.mission, self.env = {}, [], {}, {}
        self.paths, self.path_subs, self.events, self.serial = {}, {}, deque(maxlen=60), 0
        self.clock, self.rtf, self.rtf_ref, self.load = 0.0, 0.0, (time.time(), 0.0), {}
        self.map_json = self.build_map()
        self.create_subscription(TFMessage, '/tf', self.on_tf, 10)
        self.create_subscription(FleetStatus, '/fleet/status', self.on_fleet, 5)
        self.create_subscription(MissionStatus, '/mission/status', self.on_mission, LATCHED)
        self.create_subscription(Environment, '/environment', self.on_env, LATCHED)
        self.create_subscription(MissionEvent, '/mission/events', self.on_event, 20)
        self.create_subscription(Clock, '/clock', self.on_clock, 1)
        self.clients_ = {'assign': self.create_client(AssignDestination, '/mission/assign'),
                         'mission': self.create_client(MissionControl, '/mission/control'),
                         'fleet': self.create_client(ConfigureFleet, '/fleet/configure'),
                         'environment': self.create_client(SetEnvironment, '/environment/set')}
        threading.Thread(target=self.measure, daemon=True).start()

    def build_map(self):
        t = TerrainMap()
        return json.dumps({'size': SIZE_XY, 'n': t.n, 'height': SIZE_Z, 'home': HOME, 'profile': self.profile,
                           'heights': base64.b64encode((t.h / SIZE_Z * 255 + 0.5).astype('uint8').tobytes()).decode(),
                           'obstacles': t.obstacles}).encode()

    # ---------------- ROS inputs ----------------
    def on_clock(self, m):
        self.clock = m.clock.sec + m.clock.nanosec * 1e-9

    def on_tf(self, m):
        with self.lock:
            for t in m.transforms:
                p, q = t.transform.translation, t.transform.rotation
                self.poses[t.child_frame_id.split('/')[0]] = [r2(p.x), r2(p.y), r2(p.z)] + [round(v, 3) for v in (q.x, q.y, q.z, q.w)]

    def on_fleet(self, m):
        rows = [{'name': d.name, 'state': d.state, 'detail': d.detail, 'agl': r2(d.altitude_agl), 'speed': r2(d.speed),
                 'battery': r2(d.battery), 'link': r2(d.link_quality), 'latency': round(d.latency_ms), 'loss': r2(d.packet_loss),
                 'goal': xyz(d.goal) if d.has_goal else None, 'progress': r2(d.progress)} for d in m.drones]
        names = {d.name for d in m.drones}
        with self.lock:
            self.fleet = rows
            for n in [n for n in self.poses if n not in names]:
                self.poses.pop(n)
        for n in names - self.path_subs.keys():
            self.path_subs[n] = self.create_subscription(Path, f'/friendly/{n}/plan', lambda p, n=n: self.on_path(n, p), LATCHED)
        for n in self.path_subs.keys() - names:
            self.destroy_subscription(self.path_subs.pop(n))
            self.paths.pop(n, None)

    def on_path(self, n, m):
        with self.lock:
            self.serial += 1
            self.paths[n] = (self.serial, [[r2(s.pose.position.x), r2(s.pose.position.y), r2(s.pose.position.z)] for s in m.poses])

    def on_mission(self, m):
        self.mission = {'state': m.state, 'mode': m.mode, 'elapsed': r2(m.elapsed), 'limit': m.time_limit, 'total': m.survivors_total,
                        'found': [xyz(p) for p in m.survivors_found], 'coverage': r2(m.coverage), 'completion': r2(m.completion),
                        'arrived': m.destinations_completed, 'cells': ''.join('1' if c else '0' for c in m.cells)}

    def on_env(self, m):
        self.env = {'weather': m.weather, 'wind': [r2(m.wind.x), r2(m.wind.y)], 'gust': r2(m.gust), 'visibility': round(m.visibility),
                    'difficulty': m.difficulty, 'seed': m.seed,
                    'zones': [{'id': z.id, 'x': r2(z.x), 'y': r2(z.y), 'r': r2(z.radius)} for z in m.zones]}

    def on_event(self, m):
        with self.lock:
            self.serial += 1
            self.events.append({'n': self.serial, 't': m.stamp.sec, 'kind': m.kind, 'drone': m.drone, 'text': m.text, 'pos': xyz(m.position)})

    def measure(self):
        meter = LoadMeter()
        while rclpy.ok():
            try:
                self.load = meter.sample()
            except Exception as e:                       # measuring must never stop the dashboard
                self.get_logger().warn(f'load measurement failed: {e}', throttle_duration_sec=60)
            wall, sim = self.rtf_ref
            now = time.time()
            self.rtf = max(0.0, r2((self.clock - sim) / (now - wall)))
            self.rtf_ref = (now, self.clock)
            time.sleep(3)

    # ---------------- outputs ----------------
    def snapshot(self, since):
        with self.lock:
            return self.serial, {
                'clock': r2(self.clock), 'rtf': self.rtf, 'load': self.load, 'poses': self.poses.copy(), 'fleet': self.fleet,
                'mission': self.mission, 'env': self.env,
                'paths': {n: p for n, (s, p) in self.paths.items() if s > since},
                'events': [e for e in self.events if e['n'] > since]}

    def command(self, body):
        """Turn one JSON request from the page into a service call."""
        kind = body.get('service')
        if kind not in self.clients_:
            return {'ok': False, 'message': 'Unknown command'}
        cli = self.clients_[kind]
        req = cli.srv_type.Request()
        if kind == 'assign':
            req.drones = [str(n) for n in body.get('drones', [])]
            req.target.x, req.target.y = float(body['x']), float(body['y'])
            req.target.z = float(body.get('altitude', 0))
            req.land = bool(body.get('land', False))
        elif kind == 'mission':
            req.command, req.mode = str(body.get('command', '')), str(body.get('mode', ''))
        elif kind == 'fleet':
            req.action, req.count, req.drone = str(body.get('action', '')), int(body.get('count', 0)), str(body.get('drone', ''))
        else:
            req.weather, req.difficulty, req.seed = str(body.get('weather', '')), str(body.get('difficulty', '')), int(body.get('seed', -1))
        if not cli.service_is_ready():
            return {'ok': False, 'message': 'The simulation is still starting'}
        done, f = threading.Event(), cli.call_async(req)
        f.add_done_callback(lambda _: done.set())
        if not done.wait(8) or f.result() is None:
            return {'ok': False, 'message': 'The simulation did not answer'}
        return {'ok': f.result().success, 'message': f.result().message}


def make_handler(node):
    root = os.path.realpath(node.web)
    data = os.path.join(get_package_share_directory('simulation_world'), 'data')

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def reply(self, code, kind, body):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlparse(self.path).path
            try:
                if path == '/api/map':
                    return self.reply(200, 'application/json', node.map_json)
                if path == '/api/stream':
                    return self.stream()
                if path in ('/ground_1024.png', '/ground_2048.png'):
                    full = os.path.join(data, path[1:])
                else:
                    full = os.path.realpath(os.path.join(root, 'index.html' if path == '/' else path.lstrip('/')))
                    if not full.startswith(root + os.sep) or not os.path.isfile(full):
                        return self.reply(404, 'text/plain', b'Not found')
                with open(full, 'rb') as f:
                    self.reply(200, mimetypes.guess_type(full)[0] or 'application/octet-stream', f.read())
            except (BrokenPipeError, ConnectionResetError):
                pass

        def stream(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            since = 0
            while rclpy.ok():
                since, state = node.snapshot(since)
                self.wfile.write(b'data: ' + json.dumps(state, separators=(',', ':')).encode() + b'\n\n')
                self.wfile.flush()
                time.sleep(0.1)

        def do_POST(self):
            # requiring JSON stops other websites from pressing buttons through your browser
            if urlparse(self.path).path != '/api/command' or 'application/json' not in self.headers.get('Content-Type', ''):
                return self.reply(404, 'text/plain', b'Not found')
            try:
                body = json.loads(self.rfile.read(min(int(self.headers.get('Content-Length', 0)), 65536)))
                out = node.command(body)
            except (ValueError, KeyError, TypeError, AssertionError) as e:
                out = {'ok': False, 'message': f'Bad request: {e}'}
            self.reply(200, 'application/json', json.dumps(out).encode())

    return Handler


def main():
    rclpy.init()
    node = DashboardNode()
    try:
        server = ThreadingHTTPServer((node.host, node.port), make_handler(node))
    except OSError as e:
        node.get_logger().fatal(f'cannot open port {node.port}: {e}. Try port:=8090')
        rclpy.try_shutdown()
        return
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'DASHBOARD READY: open http://localhost:{node.port} in a browser')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        rclpy.try_shutdown()

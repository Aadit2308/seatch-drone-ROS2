"""Publishes /environment (weather, wind, visibility, no-fly zones)."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from swarm_interfaces.msg import Environment, NoFlyZone
from swarm_interfaces.srv import SetEnvironment

from simulation_world.weather import EnvironmentModel


class EnvironmentNode(Node):
    def __init__(self):
        super().__init__('environment')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.model = EnvironmentModel(p('seed', 1), p('difficulty', 'normal'), p('weather', 'auto'))
        self.pub = self.create_publisher(Environment, '/environment',
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetEnvironment, '/environment/set', self.on_set)
        self.create_service(Trigger, '/environment/reset', self.on_reset)
        self.create_timer(1.0, self.tick)
        self.publish()

    def on_set(self, req, res):
        try:
            self.model.set(req.weather, req.difficulty, req.seed)
            res.success, res.message = True, 'Environment updated'
        except ValueError as e:
            res.success, res.message = False, str(e)
        self.publish()
        return res

    def on_reset(self, _, res):
        self.model.reset()
        self.publish()
        res.success = True
        return res

    def tick(self):
        self.model.step(1.0)
        self.publish()

    def publish(self):
        m, e = self.model, Environment()
        e.weather, e.difficulty, e.seed = m.weather, m.difficulty, int(m.seed)
        e.wind.x, e.wind.y = map(float, m.wind)
        e.gust, e.visibility = float(m.values[1]), float(m.values[2])
        e.zones = [NoFlyZone(id=z['id'], x=z['x'], y=z['y'], radius=z['r']) for z in m.zones]
        self.pub.publish(e)


def main():
    rclpy.init()
    try:
        rclpy.spin(EnvironmentNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()

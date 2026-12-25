"""Start everything.

  ros2 launch simulation_world sim.launch.py profile:=lightweight drones:=12
"""
import os
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

#            publish/control rate Hz, Gazebo window by default
PROFILES = {'lightweight': (10.0, False), 'balanced': (15.0, True), 'high': (20.0, True)}


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    profile = arg('profile')
    if profile not in PROFILES:
        raise RuntimeError(f'profile must be one of {", ".join(PROFILES)}')
    rate, window = PROFILES[profile]
    window = {'auto': window, 'true': True, 'false': False}[arg('gui')]
    share = get_package_share_directory('simulation_world')
    data = os.path.join(share, 'data')
    with open(os.path.join(share, 'worlds', f'sar_{profile}.sdf.in')) as f:
        world = f.read().replace('@DATA@', data).replace('@RATE@', str(rate))
    path = os.path.join(tempfile.mkdtemp(prefix='sar_world_'), 'sar.sdf')
    with open(path, 'w') as f:
        f.write(world)

    sim = {'use_sim_time': True}
    service = lambda n, t: f'/world/sar/{n}@ros_gz_interfaces/srv/{t}'
    nodes = [
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.pathsep.join(filter(None, [
            os.path.join(get_package_prefix('drone_simulation'), 'lib', 'drone_simulation'),
            os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')]))),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '-v', '2', path], output='screen', name='gazebo', on_exit=Shutdown()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', service('control', 'ControlWorld'),
                        service('create', 'SpawnEntity'), service('remove', 'DeleteEntity')]),
        Node(package='simulation_world', executable='environment_node', name='environment', output='screen',
             parameters=[sim, {'seed': int(arg('seed')), 'difficulty': arg('difficulty'), 'weather': arg('weather')}]),
        Node(package='safe_navigation', executable='navigation_node', name='safe_navigation', output='screen',
             parameters=[sim, {'map_dir': data, 'control_rate': rate}]),
        Node(package='fleet_manager', executable='fleet_node', name='fleet_manager', output='screen',
             parameters=[sim, {'drones': int(arg('drones'))}]),
        Node(package='mission_manager', executable='mission_node', name='mission_manager', output='screen', parameters=[sim]),
    ]
    if arg('dashboard') == 'true':
        nodes.append(Node(package='dashboard', executable='dashboard_node', name='dashboard', output='screen',
                          parameters=[{'host': arg('host'), 'port': int(arg('port')), 'profile': profile}]))
    if window:
        nodes.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '--gui-config', os.path.join(share, 'worlds', 'gui.config')], output='log', name='gazebo_window'))
    if arg('rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'rviz', 'sar.rviz')],
                          parameters=[sim], output='log'))
    if arg('record') == 'true':
        nodes.append(ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', os.path.join(os.getcwd(), 'sar_bag'), '/tf', '/fleet/status',
                                         '/mission/status', '/mission/events', '/environment', '/clock'], output='log'))
    return nodes


def generate_launch_description():
    args = [('profile', 'lightweight', 'lightweight, balanced or high'), ('drones', '12', '1 to 15'),
            ('difficulty', 'normal', 'easy, normal or hard'), ('weather', 'auto', 'clear, windy, rain, fog, storm or auto'),
            ('seed', '1', 'same seed = same survivors, zones and weather'), ('gui', 'auto', 'Gazebo window: auto, true, false'),
            ('dashboard', 'true', ''), ('host', '127.0.0.1', 'use 0.0.0.0 to open the dashboard from another computer'),
            ('port', '8080', ''), ('rviz', 'false', ''), ('record', 'false', 'save a rosbag2 recording')]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=t) for n, d, t in args]
                             + [OpaqueFunction(function=setup)])

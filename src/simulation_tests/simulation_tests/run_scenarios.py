"""Run repeatable flight scenarios in real Gazebo and write a report.

  ros2 run simulation_tests run_scenarios                 all short scenarios
  ros2 run simulation_tests run_scenarios single group    only these
  ros2 run simulation_tests run_scenarios --list
Report: sar_test_report.json in the current folder.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from dashboard.system_load import workload

from simulation_tests.monitor import Monitor


class Check:
    def __init__(self):
        self.items = []

    def __call__(self, name, ok, info=''):
        self.items.append({'check': name, 'passed': bool(ok), 'info': str(info)})
        print(f'   {"PASS" if ok else "FAIL"}  {name}  {info}', flush=True)

    def safe(self, m, separation=1.2):
        """Drones are 1 m wide, so centres closer than 1.0 m would touch."""
        s = m.stats()
        self('drones never touched', m.min_sep > separation, f"closest {s['closest_drones_m']} m {s['closest_drones']}")
        self('no obstacle was hit', m.min_obstacle > 0.5, f"closest {s['closest_obstacle_m']} m, {s['closest_obstacle']}")
        self('nobody went below the ground', m.min_ground > -0.1, f"lowest {s['lowest_agl_m']} m, {s['lowest']}")


def finished(m):
    return m.mission.state in ('SUCCESS', 'FAILED')


def single(m, c):
    """1. One drone flies over the mountains and lands in the village."""
    c('destination accepted', m.assign(['drone_01'], 120, -2, land=True).success)
    m.call('control', command='start', mode='manual')
    c('mission succeeded', m.wait(lambda: finished(m), 180) and m.mission.state == 'SUCCESS', f'{m.mission.elapsed:.0f} s')
    x, y, z = m.pos['drone_01']
    c('landed near the target', math.hypot(x - 120, y + 2) < 12 and z < 1.5, f'({x:.1f}, {y:.1f}, {z:.1f})')
    c.safe(m)


def group(m, c):
    """2. Ten drones share one destination."""
    c('destination accepted', m.assign([], 0, -118, land=True).success)
    m.call('control', command='start', mode='manual')
    c('mission succeeded', m.wait(lambda: finished(m), 260) and m.mission.state == 'SUCCESS', f'{m.mission.elapsed:.0f} s')
    c('all ten completed', m.mission.destinations_completed == 10, m.mission.destinations_completed)
    c.safe(m)


def different(m, c):
    """4-7. Different destinations that cross each other, one on top of a building, one refused."""
    targets = [(120, 6), (0, -118), (-10, 120), (64, 45), (110, -100), (-60, -90)]
    for i, (x, y) in enumerate(targets):
        r = m.assign([f'drone_{i + 1:02d}'], x, y)
        c(f'target {x},{y} accepted', r.success, r.message)
    c('target outside the map refused', not m.assign(['drone_01'], 500, 0).success)
    z = m.env.zones[0]
    c('target in a no-fly zone refused', not m.assign(['drone_01'], z.x, z.y).success)
    m.call('control', command='start', mode='manual')
    done = m.wait(lambda: finished(m), 260)
    c('mission succeeded', done and m.mission.state == 'SUCCESS', f'{m.mission.destinations_completed}/6 in {m.mission.elapsed:.0f} s')
    m.reset_stats()
    for i in range(6):          # now everyone swaps places through the middle of the map
        x, y = targets[(i + 3) % 6]
        m.assign([f'drone_{i + 1:02d}'], x, y)
    done = m.wait(lambda: m.mission.state == 'RUNNING', 10) and m.wait(lambda: finished(m), 260)
    c('crossing flights succeeded', done and m.mission.state == 'SUCCESS')
    c.safe(m)


def pause_reset(m, c):
    """Pause, resume, reset, add and remove."""
    m.assign([], 0, -60)
    m.call('control', command='start', mode='manual')
    m.wait(lambda: False, 12)
    m.call('control', command='pause')
    m.spin(1.5)
    before, t = dict(m.pos), m.sim
    m.spin(3)
    c('pause freezes the clock and drones', m.sim - t < 0.05 and all(math.dist(before[n], m.pos[n]) < 0.02 for n in before))
    m.call('control', command='resume')
    c('resume continues', m.wait(lambda: finished(m), 200) and m.mission.state == 'SUCCESS')
    m.call('control', command='reset')
    m.spin(4)
    home = all(p[0] < -110 and p[2] < 0.6 for p in m.pos.values())
    c('reset puts everyone home', home and m.mission.state == 'READY' and all(d.battery > 99 for d in m.fleet.drones))
    c('add a drone', m.call('fleet', action='add').success and m.wait(lambda: m.ready(5), 20))
    c('remove a drone', m.call('fleet', action='remove', drone='drone_02').success and m.wait(lambda: len(m.fleet.drones) == 4, 20))
    m.assign([], 0, -60)
    m.reset_stats()
    m.call('control', command='start', mode='manual')
    c('fleet flies again after reset', m.wait(lambda: finished(m), 200) and m.mission.state == 'SUCCESS')
    c.safe(m)


def rescue(m, c):
    """Full search and rescue with 12 drones, moving no-fly zones, weather and one forced fault."""
    m.call('control', command='start', mode='search')
    m.wait(lambda: False, 40)
    victim = next(d.name for d in m.fleet.drones if d.state == 'FLYING')
    m.call('fleet', action='fault', drone=victim)
    ok = m.wait(lambda: finished(m), 900)
    c('mission ended', ok, f'{m.mission.state} after {m.mission.elapsed:.0f} s')
    c('everyone found', m.mission.state == 'SUCCESS', f'{len(m.mission.survivors_found)}/{m.mission.survivors_total}')
    c('faulty drone reported', m.drone(victim).state == 'FAILED', m.drone(victim).detail)
    c.safe(m)


def full_fleet(m, c):
    """15 drones on hard: storm, faults, zones moving every 35 s."""
    m.call('control', command='start', mode='search')
    ok = m.wait(lambda: finished(m), 1000)
    c('mission ended and was judged', ok, f'{m.mission.state}, found {len(m.mission.survivors_found)}/{m.mission.survivors_total}, '
      f'{m.mission.elapsed:.0f} s, {sum(d.state == "FAILED" for d in m.fleet.drones)} drones lost to faults')
    c.safe(m)


def endurance(m, c):
    """Long run: missions repeat for 30 simulated minutes. Memory must not creep up."""
    first, runs, t0 = None, 0, m.sim
    while m.sim - t0 < 1800:
        m.call('control', command='start', mode='search')
        c(f'run {runs + 1} ended', m.wait(lambda: finished(m), 1000), f'{m.mission.state} {m.mission.elapsed:.0f} s')
        m.call('control', command='reset')
        m.spin(4)
        runs += 1
        mem = sum(v[0] for v in workload().values())
        first = first or mem
    c('memory stayed flat', mem < first * 1.1, f'{first:.0f} MB after run 1, {mem:.0f} MB after run {runs}')
    c.safe(m)


#             function, drones, launch options
SCENARIOS = {'single': (single, 1, {}), 'group': (group, 10, {}), 'different': (different, 6, {'weather': 'windy'}),
             'pause_reset': (pause_reset, 4, {}), 'rescue': (rescue, 12, {}),
             'full_fleet': (full_fleet, 15, {'difficulty': 'hard', 'weather': 'storm'}), 'endurance': (endurance, 12, {})}


def run(name, profile, dashboard):
    func, drones, options = SCENARIOS[name]
    options = {'profile': profile, 'gui': 'false', 'dashboard': str(dashboard).lower(), 'weather': 'clear', 'drones': drones, **options}
    print(f'\n== {name}: {func.__doc__.strip()}', flush=True)
    log = open(f'sar_test_{name}.log', 'w')
    proc = subprocess.Popen(['ros2', 'launch', 'simulation_world', 'sim.launch.py'] + [f'{k}:={v}' for k, v in options.items()],
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    c, result = Check(), {'scenario': name, 'description': func.__doc__.strip(), 'options': options}
    rclpy.init()
    m = Monitor()
    try:
        c('simulation started', m.wait(lambda: m.ready(drones), 60, 90), f'{drones} drones')
        if c.items[0]['passed']:
            m.spin(1)
            w0, s0, load0 = time.time(), m.sim, workload()
            func(m, c)
            wall, load = time.time() - w0, workload()
            result['performance'] = {
                'real_time_factor': round((m.sim - s0) / wall, 2), 'simulated_s': round(m.sim - s0),
                'memory_mb': {k: round(v[0]) for k, v in load.items()}, 'memory_total_mb': round(sum(v[0] for v in load.values())),
                'cpu_cores': {k: round((v[1] - load0.get(k, (0, v[1]))[1]) / wall, 2) for k, v in load.items()}}
            print('   ', result['performance'], flush=True)
        result['flight'] = m.stats()
        result['events'] = [f'{e.stamp.sec}s {e.text}' for e in m.events]
    except Exception as e:                       # one broken scenario must not stop the others
        c('scenario ran without errors', False, repr(e))
    finally:
        m.destroy_node()
        rclpy.shutdown()
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
        log.close()
        time.sleep(2)
    result['checks'], result['passed'] = c.items, all(i['passed'] for i in c.items)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('names', nargs='*', help='scenario names')
    p.add_argument('--profile', default='lightweight')
    p.add_argument('--dashboard', action='store_true', help='also run the dashboard server')
    p.add_argument('--list', action='store_true')
    a = p.parse_args()
    if a.list:
        for n, (f, k, _) in SCENARIOS.items():
            print(f'{n:12} {k:2} drones  {f.__doc__.strip()}')
        return
    names = a.names or [n for n in SCENARIOS if n != 'endurance']
    bad = [n for n in names if n not in SCENARIOS]
    if bad:
        sys.exit(f'Unknown scenario: {", ".join(bad)}. Use --list')
    results = [run(n, a.profile, a.dashboard) for n in names]
    with open('sar_test_report.json', 'w') as f:
        json.dump(results, f, indent=1)
    print('\n' + '\n'.join(f'{"PASS" if r["passed"] else "FAIL"}  {r["scenario"]}' for r in results))
    sys.exit(0 if all(r['passed'] for r in results) else 1)

"""Memory and CPU used by the simulation's own processes, plus the whole computer."""
import shutil
import subprocess
import time

import psutil

PROCESSES = {'gazebo': ('sim -r -s', 'sim server'), 'gazebo window': ('gz sim -g', 'sim gui'), 'navigation': ('navigation_node',),
             'bridge': ('parameter_bridge',), 'environment': ('environment_node',), 'fleet': ('fleet_node',),
             'mission': ('mission_node',), 'dashboard': ('dashboard_node',)}


def workload():
    """{name: (memory MB, CPU seconds)}. Memory is PSS, so shared libraries are not counted twice."""
    out = {}
    for p in psutil.process_iter(['cmdline']):
        cmd = ' '.join(p.info['cmdline'] or [])
        if 'ros2 launch' in cmd:
            continue
        for name, keys in PROCESSES.items():
            if any(k in cmd for k in keys):
                try:
                    mb, cpu = out.get(name, (0.0, 0.0))
                    t = p.cpu_times()
                    out[name] = (mb + p.memory_full_info().pss / 1e6, cpu + t.user + t.system)
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    pass
                break
    return out


def gpu_percent():
    """NVIDIA only. None when there is no such GPU, for example inside most virtual machines."""
    if not shutil.which('nvidia-smi'):
        return None
    try:
        r = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu', '--format=csv,noheader,nounits'],
                           capture_output=True, text=True, timeout=2)
        return float(r.stdout.split()[0])
    except (OSError, ValueError, IndexError, subprocess.TimeoutExpired):
        return None


class LoadMeter:
    def __init__(self):
        self.last, self.when = {}, time.time()

    def sample(self):
        now, load = time.time(), workload()
        cpu = sum(max(0.0, c - self.last.get(n, (0, c))[1]) for n, (_, c) in load.items()) / max(0.1, now - self.when)
        self.last, self.when = load, now
        m = psutil.virtual_memory()
        return {'sim_mb': round(sum(v[0] for v in load.values())), 'sim_cores': round(cpu, 2), 'cores': psutil.cpu_count(),
                'cpu': psutil.cpu_percent(), 'ram_used': round(m.used / 1e6), 'ram_total': round(m.total / 1e6), 'gpu': gpu_percent()}

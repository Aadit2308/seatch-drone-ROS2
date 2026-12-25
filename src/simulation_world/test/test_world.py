import hashlib
import math
import os

import numpy as np
import pytest
from simulation_world.terrain_map import SIZE_Z, TerrainMap, default_data_dir, home_slot
from simulation_world.weather import EnvironmentModel


def test_original_heightmap_is_unchanged():
    """Checksum of the mountains_heightmap.png made earlier in this project."""
    with open(os.path.join(default_data_dir(), 'mountains_heightmap.png'), 'rb') as f:
        assert hashlib.sha256(f.read()).hexdigest() == 'd66701fc06d7b84bca76348a99f7420da0e31cb6507552c9ce75994db456e270'


def test_launch_pads_are_flat_and_open():
    t = TerrainMap()
    for i in range(15):
        x, y = home_slot(i)
        assert abs(float(t.height(x, y))) < 0.05 and t.distance_to_obstacle(x, y, 1) > 3
    assert t.h.max() == pytest.approx(SIZE_Z)


def test_line_of_sight_is_blocked_by_mountains():
    t = TerrainMap()
    assert not t.line_of_sight((-120, 0, 5), (120, 0, 5))
    assert t.line_of_sight((-120, 0, 5), (-100, 0, 5))


def test_weather_and_zones_repeat_with_the_same_seed():
    def play(seed):
        m = EnvironmentModel(seed, 'hard')
        out = []
        for _ in range(300):
            m.step(1.0)
            out.append((m.weather, tuple(np.round(m.values, 6)), tuple(z['x'] for z in m.zones)))
        return out
    assert play(3) == play(3) != play(4)


def test_zones_never_cover_the_pads():
    for seed in range(20):
        m = EnvironmentModel(seed, 'hard')
        for _ in range(200):
            m.step(1.0)
            assert all(math.hypot(z['x'] + 120, z['y']) > z['r'] + 40 for z in m.zones)


def test_bad_settings_are_refused():
    with pytest.raises(ValueError):
        EnvironmentModel().set(weather='volcano')

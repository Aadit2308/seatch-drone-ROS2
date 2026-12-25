import numpy as np
from fleet_manager.health import battery_step, deliver, link_effects, link_quality
from simulation_world.terrain_map import TerrainMap


def test_battery_drains_only_in_flight_and_faster_at_speed():
    assert battery_step(80, 10, False, 0, 0, 600) == 80
    slow, fast = battery_step(80, 10, True, 0, 0, 600), battery_step(80, 10, True, 9, 0, 600)
    assert fast < slow < 80
    assert battery_step(0.01, 100, True, 9, 3, 600) == 0


def test_link_gets_worse_with_distance_and_weather():
    t = TerrainMap()
    near, far = link_quality(t, (-118, 0, 10), 600), link_quality(t, (140, -140, 12), 600)
    assert near > 0.9 > far
    assert link_quality(t, (140, -140, 12), 90) <= far
    assert link_effects(near)[0] < link_effects(far)[0]


def test_radio_delays_loses_and_repeats():
    rng, got, q = np.random.default_rng(1), [], [[1.0, 1, 'go']]
    deliver(q, 0.5, 0.0, rng, got.append)
    assert not got                                   # still on its way
    deliver(q, 1.0, 1.0, rng, got.append)
    assert not got and q[0][1] == 2                  # lost, will be sent again
    deliver(q, 2.5, 0.0, rng, got.append)
    assert got == ['go'] and not q

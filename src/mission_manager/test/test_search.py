import math

from mission_manager.search import CELL, SearchGrid, hex_slots, place_survivors, share_slots
from simulation_world.terrain_map import TerrainMap


def test_group_slots_keep_distance():
    s = hex_slots(15)
    assert len(s) == 15
    assert min(math.dist(a, b) for i, a in enumerate(s) for b in s[:i]) > 6.4


def test_every_drone_gets_its_own_slot():
    out = share_slots({f'd{i}': (i * 5.0, 0.0) for i in range(15)}, (100, 50))
    assert len(out) == len(set(out.values())) == 15


def test_survivors_are_repeatable_and_reachable():
    t = TerrainMap()
    a, b = place_survivors(t, 8, 5), place_survivors(t, 8, 5)
    assert a == b and len(a) == 8 and a != place_survivors(t, 8, 6)
    assert all(t.distance_to_obstacle(x, y, z + 1) >= 3 for x, y, z in a)


def test_grid_finishes_and_second_sweep_is_shifted():
    g = SearchGrid()
    first = set(g.cells)
    while not g.finished([]):
        i = g.choose((0, 0), [], set(), [])
        g.visit(*g.cells[i])
    assert g.coverage() == 1.0
    g.start_sweep()
    assert g.sweep == 2 and not first & set(g.cells)


def test_cells_in_no_fly_zones_are_avoided():
    g = SearchGrid()
    zone = [(0.0, 0.0, 15.0)]
    assert g.blocked(g.cells.index((0.0, 0.0)), zone)
    assert math.hypot(*g.cells[g.choose((0, 0), [], set(), zone)]) >= CELL - 1e-6

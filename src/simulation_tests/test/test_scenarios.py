from simulation_tests.run_scenarios import SCENARIOS


def test_scenarios_are_well_formed():
    for name, (func, drones, options) in SCENARIOS.items():
        assert callable(func) and func.__doc__, name
        assert 1 <= drones <= 15
        assert set(options) <= {'weather', 'difficulty', 'seed'}

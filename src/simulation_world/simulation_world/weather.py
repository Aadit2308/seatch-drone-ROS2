"""Weather and no-fly zones. Pure logic, no ROS, seeded so runs can be repeated."""
import math

import numpy as np

#            wind m/s, gust m/s, visibility m
WEATHER = {'clear': (1.5, 0.3, 600), 'windy': (6.5, 1.4, 500), 'rain': (4.0, 0.9, 220),
           'fog': (0.8, 0.2, 90), 'storm': (9.0, 2.2, 140)}
#                 no-fly zones, seconds between zone moves (0 = fixed)
DIFFICULTY = {'easy': (1, 0), 'normal': (3, 60), 'hard': (4, 35)}


class EnvironmentModel:
    def __init__(self, seed=1, difficulty='normal', weather='auto'):
        self.seed, self.difficulty, self.choice = seed, difficulty, weather
        self.reset()

    def reset(self):
        self.rng = np.random.default_rng([self.seed, 101])
        self.t = 0.0
        self.weather = 'clear' if self.choice == 'auto' else self.choice
        self.values = np.array(WEATHER[self.weather], float)
        self.angle = self.rng.uniform(0, 2 * math.pi)
        self.next_weather = 45.0
        self.serial = 0
        count, self.period = DIFFICULTY[self.difficulty]
        self.zones = []
        for _ in range(count):
            self.zones.append(self._new_zone())
        self.next_zone = self.period or float('inf')

    def _new_zone(self):
        """Somewhere in the hills, away from the pads and from the other zones."""
        for _ in range(500):
            x, y, r = self.rng.uniform(-85, 85), self.rng.uniform(-75, 110), self.rng.uniform(11, 18)
            if min(math.hypot(x + 120, y), math.hypot(x - 120, y), math.hypot(x, y + 120)) < 45 + r:
                continue
            if all(math.hypot(x - z['x'], y - z['y']) > r + z['r'] + 22 for z in self.zones):
                break
        self.serial += 1
        return dict(id=f'NFZ-{self.serial}', x=float(x), y=float(y), r=float(r))

    def set(self, weather='', difficulty='', seed=-1):
        if weather and weather != 'auto' and weather not in WEATHER:
            raise ValueError(f'unknown weather "{weather}"')
        if difficulty and difficulty not in DIFFICULTY:
            raise ValueError(f'unknown difficulty "{difficulty}"')
        if weather:
            self.choice = weather
            if weather != 'auto':
                self.weather = weather
        if (difficulty and difficulty != self.difficulty) or (seed >= 0 and seed != self.seed):
            self.difficulty = difficulty or self.difficulty
            self.seed = seed if seed >= 0 else self.seed
            self.reset()

    def step(self, dt):
        self.t += dt
        if self.choice == 'auto' and self.t >= self.next_weather:
            self.weather = str(self.rng.choice([w for w in WEATHER if w != self.weather]))
            self.next_weather = self.t + self.rng.uniform(40, 80)
        self.values += (np.array(WEATHER[self.weather]) - self.values) * min(1.0, dt / 6.0)
        self.angle += self.rng.normal(0, 0.05) * math.sqrt(dt)
        if self.t >= self.next_zone and self.zones:
            self.zones.pop(0)
            self.zones.append(self._new_zone())
            self.next_zone = self.t + self.period

    @property
    def wind(self):
        return self.values[0] * math.cos(self.angle), self.values[0] * math.sin(self.angle)

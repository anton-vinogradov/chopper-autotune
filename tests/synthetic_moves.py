"""Reproducible accelerometer disturbances for offline experiments."""
from math import isfinite
from random import Random


class MoveNoise:
    """One clock for the whole run, including failed attempts and retries.

    All changes are fractions of the clean vibration. Warming is a linear
    change per 100 attempted moves, a proxy for drift rather than a thermal
    model. Two consecutive attempts share one offset and have independent
    scatter. A lost capture still advances the clock and the random stream.
    """

    def __init__(self, seed, *, scatter=0, shared=0, warming=0, lost=()):
        if not all(isfinite(x) and x >= 0 for x in (scatter, shared, warming)) or scatter + shared >= 1:
            raise ValueError('Use nonnegative changes and total scatter below one')
        self.random = Random(seed)
        self.scatter = scatter
        self.shared = shared
        self.warming = warming
        self.lost = set(lost)
        self.moves = 0

    def read(self, level):
        """Return the magnitude, or None for a missed capture (numbered from 1)."""
        if self.moves % 2 == 0:
            self.offset = self.random.uniform(-self.shared, self.shared)
        drift = self.warming * self.moves / 100
        jitter = self.random.uniform(-self.scatter, self.scatter)
        self.moves += 1
        if self.moves in self.lost:
            return None
        return level * (1 + drift + self.offset + jitter)

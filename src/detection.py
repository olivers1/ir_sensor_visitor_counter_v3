"""
detection.py - detects the cat's passages through the flap from the two IR sensors.
Used by main.py (live, on the Pi) and replay.py (plays recorded data back, on any computer).

v2.0  2026-12-21  first version (replaces the mean-timestamp method in main.py v1.x)

Two layers:

  Debouncer (one per sensor)
      Turns the analog value into clean events "sensor blocked / free at time t".
      Hysteresis: blocked below `low`, free again only above `high`, so a value hovering at the limit
      does not flicker. A new state must hold for `min_ms` before it counts, and the event gets the
      time the change BEGAN (not when it was confirmed), so the times are exact.

  PassageTracker
      Follows the combined state (sensor0, sensor1) from free to free:
          (0,0) free   (1,0) only sensor 0   (1,1) both   (0,1) only sensor 1
      A passage must pass through (1,1). The direction is given by the side the cat came from (the state
      just before the first (1,1)) and the side it left on (the state just after the last (1,1)):
          came (1,0), left (0,1)  ->  EXIT   (in on the sensor 0 side, out on the sensor 1 side)
          came (0,1), left (1,0)  ->  ENTRY
          came and left on the same side  ->  PEEK: the cat looked out/in and backed. Not a passage.
      It does not matter if the cat stops in the flap or pushes back and forth in between, and blips
      before or after (the flap swinging back over a beam) do not change the result.
      The passage ends when both sensors have been free for `settle_ms` (a flap swinging after the cat
      or a cat that hesitates is part of the same passage), or after `max_ms` (something left in the
      flap must never lock the detection).
"""
from enum import Enum

FREE, ONLY0, BOTH, ONLY1 = (0, 0), (1, 0), (1, 1), (0, 1)


class MovingDirection(Enum):
    ENTRY = "ENTRY"
    EXIT = "EXIT"
    INVALID = "INVALID"


class Debouncer:
    """One sensor: hysteresis + minimum stable time. update() returns (blocked, start_time_ms) on a change."""

    def __init__(self, low=1000, high=1500, min_ms=60):
        self.low = low              # below this the beam counts as blocked
        self.high = high            # above this the beam counts as free again (high >= low)
        self.min_ms = min_ms        # a new state must hold at least this long
        self.state = None           # True = blocked, False = free, None = not known yet (just started)
        self.since = None           # when the current state began (ms)
        self._cand = None
        self._cand_since = 0

    def update(self, value, t_ms):
        raw = value < (self.high if self.state else self.low)
        if raw == self.state:
            self._cand = None
            return None
        if raw != self._cand:
            self._cand, self._cand_since = raw, t_ms
        if t_ms - self._cand_since >= self.min_ms:
            self.state, self.since, self._cand = raw, self._cand_since, None
            return raw, self.since
        return None


class Passage:
    """A finished passage. direction is None for a PEEK (not stored as an observation)."""

    def __init__(self, direction, timestamp, start, path, reason):
        self.direction = direction  # MovingDirection or None
        self.timestamp = timestamp  # ms: when both sensors became free (or when the timeout hit)
        self.start = start          # ms: when the first sensor was blocked
        self.path = path            # e.g. "10>11>01>00"
        self.reason = reason        # ok, peek, no overlap, starts or ends with both blocked, timeout

    @property
    def label(self):
        return self.direction.name if self.direction else "PEEK"

    def __repr__(self):
        return f"Passage({self.label}, {self.timestamp}, {self.path!r}, {self.reason})"


def classify(path):
    """Direction and reason from the path of states (consecutive duplicates already removed).
    The side the cat came from is the state just before the FIRST (1,1); the side it left on is the state
    just after the LAST (1,1). Blips before or after (the flap swinging, a sniff at the sensor) do not count."""
    if BOTH not in path:
        return MovingDirection.INVALID, "no overlap"
    i = path.index(BOTH)
    j = len(path) - 1 - path[::-1].index(BOTH)
    came = path[i - 1] if i > 0 else FREE
    left = path[j + 1] if j + 1 < len(path) else FREE
    if came == FREE or left == FREE:
        return MovingDirection.INVALID, "both sensors changed at the same time"
    if came == left:
        return None, "peek"
    return (MovingDirection.EXIT if came == ONLY0 else MovingDirection.ENTRY), "ok"


class PassageTracker:
    def __init__(self, settle_ms=1500, max_ms=60000):
        self.settle_ms = settle_ms
        self.max_ms = max_ms
        self.s = [False, False]
        self.path = []
        self.start = None
        self.free_since = None

    @property
    def active(self):
        return bool(self.path)

    def on_change(self, sensor, blocked, t):
        self.on_changes([(sensor, blocked)], t)

    def on_changes(self, changes, t):
        """Changes that began at the same time are applied together (one step in the path)."""
        for sensor, blocked in changes:
            self.s[sensor] = bool(blocked)
        st = (int(self.s[0]), int(self.s[1]))
        if not self.path:
            if st == FREE:
                return
            self.start = t
        if self.path and self.path[-1] == st:
            return
        self.path.append(st)
        self.free_since = t if st == FREE else None

    def poll(self, now):
        """Called on every sample. Returns a Passage when one is finished, otherwise None."""
        if not self.path:
            return None
        if self.free_since is not None and now - self.free_since >= self.settle_ms:
            return self._finish(self.free_since)
        if now - self.start > self.max_ms:
            return self._finish(now, timeout=True)
        return None

    def _finish(self, t, timeout=False):
        visited = self.path
        path = ">".join(f"{a}{b}" for a, b in visited)
        start = self.start
        self.path, self.start, self.free_since = [], None, None
        if timeout:
            return Passage(MovingDirection.INVALID, t, start, path, "timeout")
        direction, reason = classify(visited)
        return Passage(direction, t, start, path, reason)


class PassageDetector:
    """Two Debouncers + a PassageTracker. Feed one sample at a time with feed()."""

    def __init__(self, low=1000, high=1500, min_ms=60, settle_ms=1500, max_ms=60000, sensors=2):
        self.debouncers = [Debouncer(low, high, min_ms) for _ in range(sensors)]
        self.tracker = PassageTracker(settle_ms, max_ms)

    @property
    def states(self):
        """Debounced state per sensor: True = blocked, False = free, None = not known yet."""
        return [d.state for d in self.debouncers]

    @property
    def active(self):
        return self.tracker.active

    def feed(self, t_ms, values):
        """One sample (time + one value per sensor). Returns (changes, passage or None).
        changes = [(sensor, blocked, start_time_ms), ...] in the order the changes began."""
        changes = []
        for i, d in enumerate(self.debouncers):
            c = d.update(values[i], t_ms)
            if c:
                changes.append((i, c[0], c[1]))
        changes.sort(key=lambda c: c[2])
        k = 0
        while k < len(changes):                                    # changes with the same start time = one step
            same = [c for c in changes[k:] if c[2] == changes[k][2]]
            self.tracker.on_changes([(c[0], c[1]) for c in same], changes[k][2])
            k += len(same)
        return changes, self.tracker.poll(t_ms)

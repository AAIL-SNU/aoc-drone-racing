"""Pure geometric rules, independent of the dynamics library and renderer."""

from dataclasses import dataclass
from functools import singledispatch
import numpy as np

from .api import Box, Gate, Track


def gate_local(point, gate: Gate) -> np.ndarray:
    c, s = np.cos(gate.yaw_rad), np.sin(gate.yaw_rad)
    delta = np.asarray(point) - gate.center
    return np.array([c * delta[0] + s * delta[1], -s * delta[0] + c * delta[1], delta[2]])


def plane_crossing(start, end, gate: Gate, *, forward=True):
    """(fraction, gate-local hit point) of a signed crossing of the gate plane, or None."""
    a, b = gate_local(start, gate), gate_local(end, gate)
    crosses = a[0] < 0 <= b[0] if forward else a[0] > 0 >= b[0]
    if not crosses:
        return None
    alpha = -a[0] / (b[0] - a[0])
    return float(alpha), a + alpha * (b - a)


def inside_opening(hit, gate: Gate, radius: float, margin: float = 0.0) -> bool:
    return abs(hit[1]) < gate.width_m / 2 - radius + margin and abs(hit[2]) < gate.height_m / 2 - radius + margin


def crossing_fraction(start, end, gate: Gate, radius: float, *, forward=True):
    """Fraction of a signed plane crossing through the sphere-eroded opening."""
    crossing = plane_crossing(start, end, gate, forward=forward)
    if crossing is not None and inside_opening(crossing[1], gate, radius):
        return crossing[0]
    return None


def segment_box_interval(start, end, box: Box, radius: float = 0.0):
    """(enter, leave) fractions of the segment inside a radius-expanded AABB (conservative sphere sweep)."""
    a, b = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
    lo, hi = np.asarray(box.lower) - radius, np.asarray(box.upper) + radius
    enter, leave = 0.0, 1.0
    for x, d, low, high in zip(a, b - a, lo, hi):
        if abs(d) < 1e-14:
            if x < low or x > high:
                return None
        else:
            u, v = sorted(((low - x) / d, (high - x) / d))
            enter, leave = max(enter, u), min(leave, v)
            if enter > leave:
                return None
    return float(enter), float(leave)


def _box_distance(lo, hi, a, d, t: float) -> float:
    """Distance from the point a + t d to the box [lo, hi] (plain floats, three axes)."""
    total = 0.0
    for axis in range(3):
        x = a[axis] + t * d[axis]
        gap = lo[axis] - x if x < lo[axis] else x - hi[axis] if x > hi[axis] else 0.0
        total += gap * gap
    return total ** 0.5


def segment_sphere_box_interval(start, end, box: Box, radius: float):
    """(enter, leave) fractions of the segment during which a sphere of ``radius`` centred
    on it touches the box, or None. Exact, unlike segment_box_interval, which expands the
    box by ``radius`` along each axis and so also reports contacts up to radius * sqrt(2)
    from an edge and radius * sqrt(3) from a corner.

    The distance to a box is convex along a line, so the contact set is one interval:
    find the closest point, then the two crossings of ``radius`` by bisection.
    """
    coarse = segment_box_interval(start, end, box, radius)      # superset of the exact interval
    if coarse is None:
        return None
    lo_t, hi_t = coarse
    a = [float(x) for x in start]
    d = [float(y) - x for x, y in zip(a, end)]
    lo, hi = [float(x) for x in box.lower], [float(x) for x in box.upper]
    dist = lambda t: _box_distance(lo, hi, a, d, t)              # noqa: E731
    left, right = lo_t, hi_t                                    # golden-section search for the minimum
    ratio = 0.5 * (5 ** 0.5 - 1)
    for _ in range(80):
        if right - left < 1e-13:
            break
        m1, m2 = right - ratio * (right - left), left + ratio * (right - left)
        if dist(m1) <= dist(m2):
            right = m2
        else:
            left = m1
    closest = 0.5 * (left + right)
    if dist(closest) > radius:
        return None

    def crossing(outside, inside):
        for _ in range(60):
            mid = 0.5 * (outside + inside)
            if dist(mid) <= radius:
                inside = mid
            else:
                outside = mid
        return inside
    enter = lo_t if dist(lo_t) <= radius else crossing(lo_t, closest)
    leave = hi_t if dist(hi_t) <= radius else crossing(hi_t, closest)
    return float(enter), float(leave)


def segment_box_fraction(start, end, box: Box, radius: float = 0.0):
    """First contact fraction of the segment with a radius-expanded AABB, or None."""
    interval = segment_box_interval(start, end, box, radius)
    return None if interval is None else interval[0]


@singledispatch
def obstacle_fraction(obstacle, start, end, radius: float):
    """First contact fraction of the radius-swept segment with an obstacle, or None."""
    raise TypeError(f"No collision rule for obstacle type {type(obstacle).__name__}")


@obstacle_fraction.register
def _(obstacle: Box, start, end, radius: float):
    return segment_box_fraction(start, end, obstacle, radius)


def frame_boxes(gate: Gate) -> tuple[Box, ...]:
    """Four frame bars in gate-local coordinates; width/height describe the opening."""
    w, h, f = gate.width_m / 2, gate.height_m / 2, gate.frame_m
    return (
        Box((-f / 2, -w - f, -h - f), (f / 2, -w, h + f)),
        Box((-f / 2, w, -h - f), (f / 2, w + f, h + f)),
        Box((-f / 2, -w, -h - f), (f / 2, w, -h)),
        Box((-f / 2, -w, h), (f / 2, w, h + f)),
    )


@dataclass(frozen=True)
class RuleEvent:
    kind: str
    fraction: float
    gate: int | None = None
    lap: int | None = None


TERMINAL = {"collision", "out_of_bounds", "finished"}
_EPS = 1e-12


class RaceRules:
    """Gate order over several laps, and gate-frame contacts.

    A gate counts as passed only when it is the next gate in order and the drone's center
    crosses its opening forward. Crossing any other gate (out of order, or backwards) is
    ignored: after gate 3, flying through gate 5 does not count, and gate 4 is still next.

    Touching a gate frame does not stop the flight. Each new contact with a gate is one
    ``gate_collision`` event: continuous contact is one event, separating and touching
    again is a new one, and touching two bars of the same gate at once is one event.
    A contact is the collision sphere touching a bar, tested exactly. ``exact_contacts=False``
    uses the older, conservative test (bars expanded by the radius along each axis); the
    gate randomization keeps it so that every seed still draws the same track.

    Event kinds: ``gate_passed``, ``lap_completed``, ``gate_collision``, and the terminal
    ``finished``, ``collision`` (an obstacle) and ``out_of_bounds``. Every event carries
    the lap it happened in.
    """

    def __init__(self, track: Track, radius: float, laps: int = 1, *, exact_contacts: bool = True):
        self.track, self.radius, self.laps = track, radius, laps
        self._contact_interval = segment_sphere_box_interval if exact_contacts else segment_box_interval
        self.count = len(track.gates)
        self.progress = 0              # gates passed in order since the start
        self._touching = set()         # gates in contact at the end of the last segment
        self._centers, self._reach = self._gate_bounds()

    def _gate_bounds(self):
        """Centre and a bounding radius per gate, for rejecting distant gates.

        Every event a gate can produce happens within this radius of its centre:
        a frame contact is inside the radius-expanded bars, and a counted
        crossing has to land inside the opening. A segment that stays further
        away than this cannot produce either, so the exact tests can be skipped
        for it. Gate-local coordinates are a rotation and a translation, so a
        distance measured from the centre means the same in both frames.
        """
        centers, reach = [], []
        for gate in self.track.gates:
            far = 0.0
            for box in frame_boxes(gate):
                lo = np.asarray(box.lower) - self.radius
                hi = np.asarray(box.upper) + self.radius
                far = max(far, float(np.linalg.norm(np.maximum(np.abs(lo), np.abs(hi)))))
            opening = np.hypot(gate.width_m / 2, gate.height_m / 2)
            centers.append(np.asarray(gate.center, dtype=float))
            reach.append(max(far, float(opening)))
        empty = np.empty((0, 3))
        return (np.array(centers) if centers else empty,
                np.array(reach) if reach else np.empty(0))

    def _near_gates(self, start, end):
        """Indices of the gates this segment comes close enough to matter to."""
        if not self.count:
            return ()
        a, b = np.asarray(start, dtype=float), np.asarray(end, dtype=float)
        d = b - a
        length2 = float(d @ d)
        offset = self._centers - a
        # Closest approach of the segment to each centre, all gates at once.
        t = np.clip(offset @ d / length2, 0.0, 1.0) if length2 > 0.0 else np.zeros(self.count)
        gap = offset - t[:, None] * d
        return np.nonzero(np.einsum("ij,ij->i", gap, gap) <= self._reach ** 2)[0]

    @property
    def next_gate(self) -> int:
        return self.progress % self.count

    @property
    def lap(self) -> int:
        return min(self.progress // self.count, self.laps - 1)

    @property
    def finished(self) -> bool:
        return self.progress >= self.laps * self.count

    def _contacts(self, index, gate, start, end):
        """Fractions where a new contact with this gate's frame begins; updates the contact state."""
        a, b = gate_local(start, gate), gate_local(end, gate)
        intervals = sorted(interval for box in frame_boxes(gate)
                           if (interval := self._contact_interval(a, b, box, self.radius)) is not None)
        merged = []                    # bars touched at overlapping times form one contact
        for enter, leave in intervals:
            if merged and enter <= merged[-1][1] + _EPS:
                merged[-1][1] = max(merged[-1][1], leave)
            else:
                merged.append([enter, leave])
        starts = [enter for enter, _ in merged if not (enter <= _EPS and index in self._touching)]
        if merged and merged[-1][1] >= 1 - _EPS:
            self._touching.add(index)
        else:
            self._touching.discard(index)
        return starts

    def _candidates(self, start, end):
        candidates = []
        # Every gate was tested exactly against every bar on every 2 ms physics
        # step - forty segment-box intervals a step, almost all of them against
        # gates metres away. One distance test per gate rejects those, and a
        # rejected gate is by construction not being touched.
        near = self._near_gates(start, end)
        self._touching.intersection_update(near.tolist() if self.count else [])
        for index in near:
            gate = self.track.gates[index]
            index = int(index)
            candidates += [RuleEvent("gate_collision", f, index) for f in self._contacts(index, gate, start, end)]
            forward = plane_crossing(start, end, gate, forward=True)
            if forward is not None and inside_opening(forward[1], gate, 0.0):
                candidates.append(RuleEvent("forward", forward[0], index))
        for obstacle in self.track.obstacles:
            alpha = obstacle_fraction(obstacle, start, end, self.radius)
            if alpha is not None:
                candidates.append(RuleEvent("collision", alpha))
        lo = np.asarray(self.track.bounds.lower) + self.radius
        hi = np.asarray(self.track.bounds.upper) - self.radius
        a, b = np.asarray(start), np.asarray(end)
        if np.any(a <= lo) or np.any(a >= hi):
            candidates.append(RuleEvent("out_of_bounds", 0.0))
        elif np.any(b <= lo) or np.any(b >= hi):
            fractions = [(bound - a[j]) / (b[j] - a[j])
                         for j in range(3) for bound in (lo[j], hi[j])
                         if b[j] != a[j] and 0 <= (bound - a[j]) / (b[j] - a[j]) <= 1]
            candidates.append(RuleEvent("out_of_bounds", min(fractions)))
        return sorted(candidates, key=lambda e: (e.fraction, e.kind == "forward"))

    def _pass(self, fraction: float, events: list) -> None:
        lap = self.lap
        events.append(RuleEvent("gate_passed", fraction, self.next_gate, lap))
        self.progress += 1
        if self.progress % self.count == 0:
            events.append(RuleEvent("lap_completed", fraction, None, lap))
        if self.finished:
            events.append(RuleEvent("finished", fraction, None, lap))

    def inspect(self, start, end) -> list[RuleEvent]:
        """Events of one straight motion segment, in order; nothing follows a terminal event."""
        events = []
        for event in self._candidates(start, end):
            if event.kind in ("gate_collision", "collision", "out_of_bounds"):
                events.append(RuleEvent(event.kind, event.fraction, event.gate, self.lap))
            elif event.kind == "forward" and event.gate == self.next_gate and not self.finished:
                self._pass(event.fraction, events)
            if events and events[-1].kind in TERMINAL:
                break
        return events

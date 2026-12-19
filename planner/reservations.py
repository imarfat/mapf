"""Translate geometric conflicts into pairs of alternative drive dependencies."""
from itertools import product
from typing import NamedTuple

from planner.common import segment_distance
from planner.timing import CLEARANCE


class Reservation(NamedTuple):
    a: tuple
    b: tuple
    # Zero-based drives bounding continuous occupancy. None means start/forever.
    enter: int | None
    leave: int | None


def reservations(points):
    for k, point in enumerate(points):
        incoming = k - 1 if k else None
        outgoing = k if k + 1 < len(points) else None
        # Both adjacent drives include this endpoint. Between them the point
        # stays occupied, even when a delayed release extends a wait.
        yield Reservation(point, point, incoming, outgoing)
        if outgoing is not None:
            yield Reservation(point, points[k + 1], k, k)


def overlap(a, b, c, d):
    # Reject clearly separated bounding boxes before exact segment geometry.
    for axis in (0, 1):
        if (min(a[axis], b[axis]) - max(c[axis], d[axis]) >= CLEARANCE or
                min(c[axis], d[axis]) - max(a[axis], b[axis]) >= CLEARANCE):
            return False
    return segment_distance(a, b, c, d) < CLEARANCE - 1e-9


def alternatives(i, path_i, j, path_j, intersects=overlap):
    """Return one clause per distinct conflict. An empty clause is infeasible."""
    clauses = set()
    for a, b in product(reservations(path_i), reservations(path_j)):
        if not intersects(a.a, a.b, b.a, b.b):
            continue
        orders = []
        if a.leave is not None and b.enter is not None:
            orders.append(((i, a.leave), (j, b.enter)))
        if b.leave is not None and a.enter is not None:
            orders.append(((j, b.leave), (i, a.enter)))
        if not orders:
            return ((),)
        clauses.add(tuple(orders))
    return tuple(sorted(clauses, key=lambda pair: (len(pair), pair)))


def interpolate(a, b, fraction):
    return tuple(x + fraction * (y - x) for x, y in zip(a, b))


def release_fraction(a, b, c, d):
    """First clear suffix of conflicting drive AB relative to all of CD.

    A waypoint order uses its outgoing source drive and incoming target
    drive. Both contain the corresponding waypoint, so the same test
    covers the hold and protects against an arbitrarily delayed arrival.
    """
    if segment_distance(b, b, c, d) <= CLEARANCE:
        return 1.0  # endpoint occupied, adjoining holds still require ordering
    # Suffixes are nested. Keep the clear upper bracket, including at tangencies.
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = (lo + hi) / 2
        if segment_distance(interpolate(a, b, mid), b, c, d) >= CLEARANCE:
            hi = mid
        else:
            lo = mid
    return hi

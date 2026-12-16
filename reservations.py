"""Translate geometric conflicts into pairs of alternative drive dependencies."""
from itertools import product
from typing import NamedTuple

from mapf_common import segment_distance
from timing import CLEARANCE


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


def alternatives(i, path_i, j, path_j):
    """Return one clause per distinct conflict. An empty clause is infeasible."""
    clauses = set()
    for a, b in product(reservations(path_i), reservations(path_j)):
        if segment_distance(a.a, a.b, b.a, b.b) >= CLEARANCE - 1e-9:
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

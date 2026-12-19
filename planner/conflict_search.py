"""Exact conflict-driven search over finite route libraries and release orders."""
from collections import deque
from functools import lru_cache
from itertools import combinations
import math

from planner.reservations import alternatives, overlap, release_fraction
from planner.timing import drive_elapsed


def search(libraries, earliest, *, makespan_only=False):
    """Return the best (routes, legs) or None. Only locked routes can have gates."""
    if not libraries or not all(libraries):
        return None
    options = [sorted(lib, key=lambda r: (r.solo, r.length)) for lib in libraries]
    n = len(options)
    pairs = list(combinations(range(n), 2))
    checkpoints = lru_cache(maxsize=16384)(release_fraction)
    intersects = lru_cache(maxsize=65536)(overlap)

    @lru_cache(maxsize=32768)
    def orders(i, a, j, b):
        return alternatives(i, options[i][a].points, j, options[j][b].points, intersects)

    lengths = [[r.length for r in lib] for lib in options]
    shortest = [row.copy() for row in lengths]
    for row in shortest:
        for k in range(len(row)-2, -1, -1):
            row[k] = min(row[k], row[k+1])

    @lru_cache(maxsize=16384)
    def offset(a, b, c, d):
        fraction = checkpoints(a, b, c, d)
        return drive_elapsed(math.dist(a, b), fraction) if fraction < 1 else None

    def travel(r, k, t, m):
        delta = offset(*r.points[k:k+2], *t.points[m:m+2])
        return r.times[k][1] if delta is None else delta

    def propagate(indices, timelines, following, edge, deadline):
        """Push the new release through the existing acyclic graph."""
        source, target = edge
        (i, k), (j, m) = edge
        delta = travel(options[i][indices[i]], k, options[j][indices[j]], m)
        updated = timelines.copy()
        pending = deque([(target, timelines[i][k] + delta)])
        changed = []
        while pending:
            (i, k), start = pending.popleft()
            if start <= updated[i][k]:
                continue
            if (i, k) == source:
                return None  # The new edge closes a cycle.
            if updated[i] is timelines[i]:
                changed.append(i)
                updated[i] = list(timelines[i])
            times = options[i][indices[i]].times
            updated[i][k] = start
            end = start + times[k][1]
            if end > deadline:
                return None
            if k+1 < len(times):
                pending.append(((i, k+1), end + times[k+1][0]))
            else:
                updated[i][-1] = end
            for v, weight in following.get((i, k), ()):
                pending.append((v, start + weight))
        for i in changed:
            updated[i] = tuple(updated[i])
        links = following.copy()
        links[source] = following.get(source, ()) + ((target, delta),)
        return updated, links, changed

    @lru_cache(maxsize=65536)
    def check(i, a, ti, j, b, tj):
        """Cache the tightest violated clause for these two timed routes."""
        critical = None
        gates = []
        for clause in orders(i, a, j, b):
            if not clause:
                return (math.inf, math.inf), ()
            delayed = []
            for edge in clause:
                (u, k), (v, m) = edge
                src, dst, x, y = (a, b, ti, tj) if u == i else (b, a, tj, ti)
                r, t = options[u][src], options[v][dst]
                ready = x[k] + travel(r, k, t, m)
                if ready <= y[m]:
                    gates.append(edge)
                    break
                # Priority only. Existing waits may absorb some of this delay.
                delayed.append((y[-1] + (ready - y[m]), ready - y[m], edge))
            else:
                delayed.sort()
                priority = delayed[0][:2]
                if critical is None or priority > critical[0]:
                    critical = priority, tuple(d[2] for d in delayed)
        return critical or (None, tuple(gates))

    @lru_cache(maxsize=65536)
    def finish(i, a, k, ready):
        """Earliest finish if drive k cannot depart before ready."""
        times = options[i][a].times
        end = ready + times[k][1]
        for turn, drive in times[k+1:]:
            end = (end + turn) + drive
        return end

    @lru_cache(maxsize=32768)
    def constrained(i, a, ti, j, b, deadline):
        """Bound j across its suffix, given a locked neighbour i.

        If letting j go first already forces i past the incumbent makespan,
        j must wait. Ignore all other robots and any further delays to i.
        """
        lower = math.inf
        for k in range(b, len(options[j])):
            tj = starts[j][k]
            if tj[-1] >= lower or tj[-1] > deadline:
                break
            if i < j:
                clauses = orders(i, a, j, k)
            else:
                clauses = orders(j, k, i, a)
            bound = tj[-1]
            for clause in clauses:
                earliest_j = math.inf
                for (u, step), (v, m) in clause:
                    src, dst, x, y = (a, k, ti, tj) if u == i else (k, a, tj, ti)
                    r, t = options[u][src], options[v][dst]
                    ready = x[step] + travel(r, step, t, m)
                    if ready <= y[m]:
                        earliest_j = tj[-1]
                        break
                    arrival = finish(v, dst, m, ready)
                    if v == j:
                        earliest_j = min(earliest_j, arrival)
                    elif arrival <= deadline:
                        earliest_j = tj[-1]
                        break
                bound = max(bound, earliest_j)
                if bound >= lower or bound > deadline:
                    break
            lower = min(lower, bound)
        return lower

    incident = [[] for _ in range(n)]
    for pair in pairs:
        for robot in pair:
            incident[robot].append(pair)

    def refresh(indices, timelines, previous, changed):
        """Only pairs incident to a new route or changed timing can change."""
        conflicts = previous.copy()
        for u in changed:
            for i, j in incident[u]:
                if u == j and i in changed:
                    continue
                priority, choices = check(i, indices[i], timelines[i], j, indices[j], timelines[j])
                if priority is None:
                    conflicts.pop((i, j), None)
                else:
                    conflicts[i, j] = priority, choices
        return conflicts

    def inspect(indices, timelines, locked, arrivals, distance_bound, conflicts):
        critical = None
        lower = arrivals.copy()
        for (i, j), (priority, choices) in conflicts.items():
            fixed = (i in locked) + (j in locked)
            if fixed == 1 and incumbent[0] < math.inf:
                u, v = (i, j) if i in locked else (j, i)
                lower[v] = max(lower[v], constrained(u, indices[u], timelines[u],
                                                      v, indices[v], incumbent[0]))
                if lower[v] > incumbent[0]:
                    return None
            rank = (fixed == 2, len(choices) < 2, priority, -i, -j)
            if critical is None or rank > critical[0]:
                critical = rank, (i, j, choices)
        if (max(fleet_bound, max(lower)), sum(lower), distance_bound) >= incumbent:
            return None
        return critical[1]

    def timeline(moves):
        if not moves:
            return (0.,)
        return tuple(leg['start'] for leg in moves) + (moves[-1]['end'],)

    # A cursor denotes the entire remaining suffix unless locked. A route
    # change therefore needs only one new solo timeline, with no stale gates.
    initial = (0,) * n
    locked = frozenset(i for i, lib in enumerate(options) if len(lib) == 1)
    starts = [[timeline(earliest([r], ())[0]) for r in lib] for lib in options]
    first = [row[0] for row in starts]
    conflicts = refresh(initial, first, {}, range(n))
    fleet_bound = max(t[-1] for t in first)
    # A conflict-free pair already attains its solo bound. Solve the others
    # once over their full libraries, retaining only the strongest bound.
    # Two-robot searches are the base case and use the solo bound directly.
    if n > 2:
        for i, j in conflicts:
            pair = search([options[i], options[j]], earliest, makespan_only=True)
            if pair is None:
                return None
            fleet_bound = max(fleet_bound, *(timeline(legs)[-1] for legs in pair[1]))

    root = (initial, locked, {}, first, conflicts, ())
    stack = [root]
    best = None

    # Try a tight deadline to find a good incumbent early. Without a feasible
    # witness we MUST restart from the root with no deadline, even if the
    # bounded pass exhausts all its branches.
    incumbent = (fleet_bound * 1.05, math.inf, math.inf)
    remaining = 4000
    while stack or (best is None and incumbent[0] < math.inf):
        if best is None and (not stack or remaining == 0):
            stack = [root]
            incumbent = (math.inf,) * 3
        remaining -= 1
        indices, locked, following, timelines, previous, changed = stack.pop()
        arrivals = [t[-1] for t in timelines]
        times = max(arrivals), sum(arrivals)
        bound = max(fleet_bound, times[0]), times[1]
        if bound > incumbent[:2]:
            continue
        distance_bound = sum((lengths if i in locked else shortest)[i][k]
                             for i, k in enumerate(indices))
        if (*bound, distance_bound) >= incumbent:
            continue

        conflicts = refresh(indices, timelines, previous, changed)
        if not conflicts:
            value = (*times, sum(row[k] for row, k in zip(lengths, indices)))
            if value < incumbent:
                # Restore explicit gates, including orders with no waiting.
                routes = tuple(lib[k] for lib, k in zip(options, indices))
                edges = {(u, v) for u, outgoing in following.items() for v, _ in outgoing}
                for i, j in pairs:
                    _, gates = check(i, indices[i], timelines[i], j, indices[j], timelines[j])
                    edges.update(gates)
                complete = earliest(routes, edges, checkpoints)
                if complete is None or list(map(timeline, complete)) != timelines:
                    raise RuntimeError("Incremental and full schedules disagree")
                best = routes, complete
                incumbent = value
                if makespan_only:
                    if value[0] == fleet_bound:
                        return best
                    # Every node tying this makespan can now be discarded.
                    incumbent = (value[0], -math.inf, -math.inf)
            # A slower route can only tie the arrival sum through rounding.
            if distance_bound >= incumbent[2]:
                continue
            participants = [i for i in range(n) if i not in locked and
                            shortest[i][indices[i]] < lengths[i][indices[i]]]
            choices = []
        else:
            conflict = inspect(indices, timelines, locked, arrivals, distance_bound, conflicts)
            if conflict is None:
                continue
            i, j, choices = conflict
            participants = [i, j] if arrivals[i] >= arrivals[j] else [j, i]

        # Split into "change i", "keep i and change j", and "keep both".
        for i in participants:
            if i in locked:
                continue
            k = indices[i] + 1
            new_indices = indices[:i] + (k,) + indices[i+1:]
            next_locked = locked | {i} if k+1 == len(options[i]) else locked
            new_times = timelines.copy()
            new_times[i] = starts[i][k]
            stack.append((new_indices, next_locked, following, new_times, conflicts, (i,)))
            locked = locked | {i}
        for edge in reversed(choices):
            delayed = propagate(indices, timelines, following, edge, incumbent[0])
            if delayed is not None:
                updated, links, changed = delayed
                stack.append((indices, locked, links, updated, conflicts, changed))
    return best

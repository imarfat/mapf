"""Compare routing strategies in memory without replacing the saved plan."""
import argparse
import math
from itertools import pairwise, product
from statistics import median
from time import perf_counter

from mapf_common import load_config
from mapf_demo import route_libraries, schedule
from routes import ROUTING, SHORTCUTS
from simulate import simulate


def metrics(plan):
    distance = wait = 0.0
    stops = 0
    for route in plan['routes']:
        distance += sum(math.dist(a, b) for a, b in pairwise(route['points']))
        stops += max(0, len(route['legs']) - 1)
        arrival = 0.0
        for leg in route['legs']:
            wait += leg['start'] - (arrival + leg['turn'])
            arrival = leg['end']
    return distance, wait, stops


def benchmark(config, limit, runs):
    modes = list(product(ROUTING, SHORTCUTS))
    samples = {mode: [] for mode in modes}
    results = {}
    for trial in range(runs):
        # Rotate the starting configuration to spread out timing noise.
        offset = trial % len(modes)
        for mode in modes[offset:] + modes[:offset]:
            start = perf_counter()
            libraries = route_libraries(config, limit, *mode)
            plan = schedule(config, libraries)  # includes validate(config, plan)
            samples[mode].append(perf_counter() - start)
            counts = tuple(map(len, libraries))
            if mode in results and results[mode] != (plan, counts):
                raise RuntimeError(f'Inconsistent planning result for {mode}')
            results[mode] = plan, counts

    print(f'{runs} plans per mode, seed limit {limit} per strategy')
    print('| Routing | Shortcut | Predicted s | Offline s | Median plan s | Distance m | Wait s | Stops | Routes | Combinations | Min sep m |')
    print('|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|')
    for mode in modes:
        plan, counts = results[mode]
        arrivals, separation = simulate(config, plan)
        distance, wait, stops = metrics(plan)
        sizes = '/'.join(map(str, counts))
        print(f"| {mode[0]} | {mode[1]} | {plan['makespan']:.3f} | {max(arrivals):.2f} | "
              f"{median(samples[mode]):.3f} | {distance:.3f} | {wait:.3f} | {stops} | "
              f"{sizes} | {math.prod(counts):,} | {separation:.3f} |")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--candidates', type=int, default=8)
    args = parser.parse_args()
    if args.runs < 1 or args.candidates < 1:
        parser.error('Runs and seed limit must be positive')
    benchmark(load_config(), args.candidates, args.runs)

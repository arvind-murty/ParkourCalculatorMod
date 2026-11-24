"""Compares an archive_run archive with random generation at equal wall time: the random archive keeps, per cell, the
best of the seed maps plus the fresh random maps (archive_run's descriptors and fitness).

python research/learned-search/archive_compare.py ARCHIVE_DIR SEEDS_DIR RANDOM_DIR
"""
import json
import statistics
import sys
from pathlib import Path

BUCKETS = ('3-4', '5-6', '7-8', '9+')


def cell(hops):
    techniques = len({h['spec']['technique'] for h in hops})
    landings = len(hops)
    bucket = 0 if landings <= 4 else 1 if landings <= 6 else 2 if landings <= 8 else 3
    turns = min(sum(h['spec']['technique'] == 'turnaround' for h in hops), 2)
    return f"{techniques} techniques, {BUCKETS[bucket]} landings, {'2+' if turns == 2 else turns} turns"


def fitness(summary_path):
    if not summary_path.exists():
        return None
    s = json.loads(summary_path.read_text())
    return s['work']['solverCalls'] if s['termination'] == 'exhausted' and s['ticks'] is not None else None


def random_archive(*dirs):
    best, solved, maps = {}, [], 0
    for d in dirs:
        for m in sorted(p for p in Path(d).glob('seed*') if (p / 'map.json').exists()):
            hops = json.loads((m / 'map.json').read_text())['provenance']['hops']
            if not hops:
                continue
            maps += 1
            f = fitness(m / 'oracle' / 'summary.json')
            if f is None:
                continue
            solved.append(f)
            c = cell(hops)
            best[c] = max(best.get(c, f), f)
    return best, solved, maps


def main(archive_dir, seeds_dir, random_dir):
    elites = {e['cell']: e['fitness'] for e in json.loads((Path(archive_dir) / 'elites.json').read_text())}
    seeded, seed_solved, seed_maps = random_archive(seeds_dir)
    rand, rand_solved, rand_maps = random_archive(seeds_dir, random_dir)
    fresh = rand_maps - seed_maps
    print(f'seed maps: {seed_maps} ({len(seed_solved)} solved), {len(seeded)} cells, '
          f'median elite fitness {statistics.median(seeded.values())}')
    print(f'MAP-Elites: {len(elites)} cells, median elite fitness {statistics.median(elites.values())}')
    print(f'random, {fresh} fresh maps: {len(rand)} cells, median elite fitness {statistics.median(rand.values())}')
    shared = sorted(set(elites) & set(rand))
    better = sum(elites[c] > rand[c] for c in shared)
    print(f'cells in both: {len(shared)}; MAP-Elites higher in {better}, equal in '
          f'{sum(elites[c] == rand[c] for c in shared)}, lower in {sum(elites[c] < rand[c] for c in shared)}')


if __name__ == '__main__':
    main(*sys.argv[1:4])

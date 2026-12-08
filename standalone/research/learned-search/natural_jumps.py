"""Natural jumps of the moves offered along the labelled runs' arrivals (`frame_facts natural`).

python research/learned-search/natural_jumps.py collect LABEL_DIR OUT_DIR
python research/learned-search/natural_jumps.py finals LABEL_FILE
python research/learned-search/natural_jumps.py summarize LABEL_DIR OUT_DIR [contact]
python research/learned-search/natural_jumps.py sweep LABEL_DIR OUT_DIR TIGHT_DIR
python research/learned-search/natural_jumps.py loop LABEL_DIR OUT_DIR SWEEP_DIR

`collect` runs `frame_facts natural` on the report of every run unpacked in LABEL_DIR (`labels.py unpack`), with the
run's final arrivals (`finals` prints them for one label file), and writes `OUT_DIR/<set>/<run>.jsonl`: per arrival
and decision state, every move offered there with the search's screen reason and, for a jump, its natural jump toward
the frame's anchor guide point and (`contact`) toward the route's first contact guide point after the jump's landing
(for arrivals off the route, the arrival's own). `summarize ... contact` scores the second.

`summarize` reads the states of the arrivals on each run's route (`labels.used_records`). Offered jumps are the jump
moves the search's screen passes. Where the arrival jumps, it ranks the taken jump against every other offered jump
by each score on its own (fit higher being better; distance and airtime lower), counting ties as the taken jump's own
rank; the scores are weightings a model combines, so none is a gate for the others. Where the arrival runs a tick,
it compares the best fit offered there with the fit of the jump the route takes next.

`sweep` checks the route jumps' sweeps (`contact.sweep`) against the solves: (1) the tight obstacle corners of the
record's solve (TIGHT_DIR, `frame_facts tight` per run) between the previous landing and the jump's, and whether an
obstacle stop found the same corner (as its corner, or among the corners its path touches), on the side the solve
turned to (the sign of the angle from the aimed heading
to the solve's mean input over the jump); (2) clear aimed jumps that do not fit, whether a landing stop exists and
how far it lands from the solve; (3) the taken jump ranked by its best option (highest fit, smallest turn on ties)
against the other offered jumps' best options, by each score on its own, and the same with aimed options only.

`loop` checks `frame_facts loop` (OUT_DIR, one gzipped file per run: the route's states from the loop's own starts,
with momentum targets): its solves, the same ranking from its starts beside the witness starts of SWEEP_DIR, and the
fit toward the momentum target against the contact target for jumps into held strats and the sweep's low-fit jumps.
"""
import collections
import gzip
import json
import math
import subprocess
import sys
from pathlib import Path

from labels import final_records, used_records

STANDALONE = Path(__file__).resolve().parents[2]
FRAME_FACTS = STANDALONE / 'build/learned-search/frame_facts'
SCORES = ('fit', 'distance', 'airtime')


def final_ids(run):
    return [record['id'] for _, record in final_records(run)]


def finals(label_file):
    with gzip.open(label_file, 'rt') as handle:
        print(' '.join(final_ids(json.load(handle))))


def collect(label_dir, out_dir):
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        out = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if out.exists():
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        with gzip.open(path, 'rt') as handle:
            run = json.load(handle)
        done = subprocess.run([str(FRAME_FACTS), 'natural', str(STANDALONE / run['source'] / 'report.json.gz'),
                               str(out) + '.part', *final_ids(run)], capture_output=True, text=True)
        print(path.parent.name, path.name, done.returncode, (done.stderr.strip().splitlines() or [''])[-1], flush=True)
        if done.returncode == 0:
            Path(str(out) + '.part').rename(out)


def score(move, name):
    """The score, lower being better (fit is higher-better, so negated)."""
    if name == 'airtime':
        return move['airtime']
    return -move['natural']['fit'] if name == 'fit' else move['natural'][name]


def summarize(label_dir, out_dir, target='natural'):
    totals = collections.Counter()
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        facts = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if not facts.exists():
            continue
        with gzip.open(path, 'rt') as handle:
            run = json.load(handle)
        _, _, route = used_records(run)
        route_ids = {record for records in route.values() for record in records}
        totals['runs'] += 1
        by_record = collections.defaultdict(list)
        for line in facts.read_text().splitlines():
            state = json.loads(line)
            for move in state['moves']:
                if move['natural'] is not None:
                    move['natural'] = move[target]
            if state['record'] in route_ids and state['taken']:
                by_record[state['record']].append(state)
        for states in by_record.values():
            states.sort(key=lambda state: state['tick'])
            for i, state in enumerate(states):
                totals['states'] += 1
                moves = state['moves']
                taken = moves[state['taken'][0]]
                offered = [m for m in moves if m['natural'] is not None and m['screen'] is None]
                if taken['natural'] is None:
                    totals['run states'] += 1
                    later = next((s['moves'][s['taken'][0]] for s in states[i + 1:]
                                  if s['moves'][s['taken'][0]]['natural'] is not None), None)
                    if offered and later is not None:
                        totals['run states with an offered jump and a later route jump'] += 1
                        totals['  ...the later route jump fits at least as well as every jump offered now'] += (
                            later['natural']['fit'] >= max(m['natural']['fit'] for m in offered))
                    continue
                totals['jump states'] += 1
                if 'targetKind' in taken['natural']:
                    kind = taken['natural']['targetKind']
                    totals[f'taken target: {kind}'] += 1
                    if kind == 'beyond' and state['tick'] + taken['airtime'] != run['ticks']:
                        totals['taken target: beyond, not the route\'s last jump'] += 1
                fit = taken['natural']['fit']
                totals['taken fit: 1' if fit == 1 else 'taken fit: 0.9 to 1' if fit >= .9 else
                       'taken fit: 0.7 to 0.9' if fit >= .7 else 'taken fit: 0.4 to 0.7' if fit >= .4 else
                       'taken fit: below 0.4'] += 1
                others = [m for m in offered if m is not taken]
                if not others:
                    totals['jump states with no other offered jump'] += 1
                    continue
                totals['jump states with alternatives'] += 1
                for name in SCORES:
                    better = sum(score(m, name) < score(taken, name) for m in others)
                    totals[f'{name}: taken best'] += better == 0
                    totals[f'{name}: others beating taken'] += better
                totals['others offered'] += len(others)
    for key in sorted(totals):
        print(f'{key}: {totals[key]}')


def options(contact):
    """The sweep's options for a jump: the aimed one and every stop, each with its side ('aimed', 'left', 'right')."""
    sweep = contact['sweep']
    return [('aimed', sweep['aimed'])] + [(side, stop) for side in ('left', 'right') for stop in sweep[side]['stops']]


def best(contact, aimed_only=False):
    """The option of highest fit, the smallest turn on ties."""
    return min((o for _, o in options(contact)[:1 if aimed_only else None]), key=lambda o: (-o['fit'], abs(o['turn'])))


def deciles(values):
    values = sorted(values)
    return [round(values[min(len(values) - 1, len(values) * k // 10)], 3) for k in range(11)] if values else []


def rank(totals, prefix, state):
    """Counts whether the state's taken jump beats every other offered jump the screen passes, each by its best option
    (and by its aimed option only), by each score on its own."""
    taken = state['moves'][state['taken'][0]]
    others = [m for i, m in enumerate(state['moves']) if i != state['taken'][0] and m['screen'] is None
              and m.get('contact') is not None]
    if not others:
        return
    totals[f'{prefix}route jumps with other offered jumps'] += 1
    for label, aimed_only in (('best option', False), ('aimed only', True)):
        mine = best(taken['contact'], aimed_only)
        scores = {'fit': lambda m, o: -o['fit'], '|turn|': lambda m, o: abs(o['turn']),
                  'distance': lambda m, o: o['distance'], 'airtime': lambda m, o: m['airtime']}
        for name, score in scores.items():
            better = sum(score(m, best(m['contact'], aimed_only)) < score(taken, mine) for m in others)
            totals[f'{prefix}{label}: taken best by {name}'] += better == 0


def sweep(label_dir, out_dir, tight_dir):
    """Checks the sweep on the route's jumps against the solves: obstacle corners, landings, and the ranking."""
    totals = collections.Counter()
    landing_distance, landing_turn = [], []
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        facts = Path(out_dir) / path.parent.name / (path.name[:-len('.json.gz')] + '.jsonl')
        if not facts.exists():
            continue
        with gzip.open(path, 'rt') as handle:
            run = json.load(handle)
        _, _, route = used_records(run)
        route_ids = {record for records in route.values() for record in records}
        witness = {r['id']: r['witness'] for frame in run['frames'] for r in frame['records'] if r.get('witness')}
        tight = {}
        with open(Path(tight_dir) / f'{path.parent.name}_{path.name[:-len(".json.gz")]}.jsonl') as handle:
            for line in handle:
                record = json.loads(line)
                tight[record['record']] = [(p['tick'], c) for p in record['tightPoints'] if p['kind'] == 'obstacle'
                                           for c in p.get('corners') or []]
        totals['runs'] += 1
        by_record = collections.defaultdict(list)
        for line in facts.read_text().splitlines():
            state = json.loads(line)
            if state['record'] in route_ids and state['taken']:
                by_record[state['record']].append(state)
        for record, states in by_record.items():
            states.sort(key=lambda state: state['tick'])
            w = witness[record]
            previous = states[0]['tick'] - 1
            for state in states:
                taken = state['moves'][state['taken'][0]]
                if taken.get('contact') is None:
                    continue
                contact, tick, landing = taken['contact'], state['tick'], state['tick'] + taken['airtime']
                window, previous = (previous, landing), landing
                totals['route jumps'] += 1
                aimed = contact['sweep']['aimed']
                totals['aimed hits something'] += aimed['hit'] is not None
                for side, stop in options(contact)[1:]:
                    totals[f'stops: {stop["trigger"]}'] += 1
                # The side the solve turned to: the signed angle from the aimed heading to its mean input m*u.
                inputs = [(w['rawMovement'][t][0] - w['velocity'][t][0], w['rawMovement'][t][1] - w['velocity'][t][1])
                          for t in range(tick, landing)]
                mean = (sum(a[0] for a in inputs), sum(a[1] for a in inputs))
                turn = (math.atan2(mean[1], mean[0]) - aimed['heading'] + math.pi) % (2 * math.pi) - math.pi
                route_side = 'left' if turn > 0 else 'right'
                # 1. Obstacle corners the solve passes tight between the previous landing and this one.
                corners = [c for t, c in tight.get(record, []) if window[0] < t <= window[1]]
                if corners:
                    totals['1. jumps with a tight obstacle corner'] += 1
                    def at_corner(points):
                        return any(math.dist(p, c) <= 1e-6 for p in points for c in corners)
                    obstacle_stops = [(side, stop) for side, stop in options(contact)[1:] if stop['trigger'] == 'obstacle']
                    totals['1.  ...an obstacle stop whose corner is one of them'] += any(
                        stop['corner'] is not None and at_corner([stop['corner']]) for _, stop in obstacle_stops)
                    found = [(side, stop) for side, stop in obstacle_stops
                             if at_corner(([stop['corner']] if stop['corner'] is not None else []) + stop['touched'])]
                    totals['1.  ...an obstacle stop whose corner or touched corners include one'] += bool(found)
                    totals['1.  ...on the side the solve turned to'] += any(side == route_side for side, _ in found)
                    totals['1.  ...the aimed jump hits something'] += aimed['hit'] is not None
                # 2. Landings the aimed jump misses.
                if aimed['hit'] is None and aimed['fit'] < 1:
                    totals['2. clear aimed jumps with fit below 1'] += 1
                    stops = {side: stop for side, stop in options(contact)[1:] if stop['trigger'] == 'landing'}
                    totals['2.  ...a landing stop on some side'] += bool(stops)
                    stop = stops.get(route_side)
                    totals['2.  ...a landing stop on the side the solve turned to'] += stop is not None
                    if stop is not None:
                        landing_distance.append(math.dist(stop['corner'], w['positions'][landing]))
                        landing_turn.append(math.degrees(abs(stop['turn'])))
                # 3. Ranking against the other offered jumps, each by its best option, and by its aimed option.
                rank(totals, '3. ', state)
    for key in sorted(totals):
        print(f'{key}: {totals[key]}')
    print('2. landing stop to solved landing, deciles:', deciles(landing_distance))
    print('2. landing stop |turn| (degrees), deciles:', deciles(landing_turn))


def band(fit):
    return ('1' if fit == 1 else '0.9 to 1' if fit >= .9 else '0.7 to 0.9' if fit >= .7 else '0.4 to 0.7' if fit >= .4
            else 'below 0.4')


def low_fit_sets(states):
    """Two sets of the sweep's taken route jumps (record, tick), from the witness starts: the 221 (more than 3 ticks,
    the aimed option clear with fit below 1, no landing stop on either side, the best `best_fit` stop below 0.9) and
    the 143 (aimed fit below 0.4)."""
    no_landing, low = set(), set()
    for state in states:
        taken = state['moves'][state['taken'][0]]
        if taken.get('contact') is None:
            continue
        aimed, stops = taken['contact']['sweep']['aimed'], [stop for _, stop in options(taken['contact'])[1:]]
        fits = [stop['fit'] for stop in stops if stop['trigger'] == 'best_fit']
        if (taken['airtime'] > 3 and aimed['hit'] is None and aimed['fit'] < 1
                and not any(stop['trigger'] == 'landing' for stop in stops) and fits and max(fits) < .9):
            no_landing.add((state['record'], state['tick']))
        if aimed['fit'] < .4:
            low.add((state['record'], state['tick']))
    return no_landing, low


def loop(label_dir, out_dir, sweep_dir):
    """Checks `frame_facts loop` (OUT_DIR, gzipped): (1) its solves by source, their seconds and how far the record's
    witness is from each start (`shift`); (2) the taken jump's rank among the offered jumps from the loop's starts,
    beside the same states from the witness starts (SWEEP_DIR, `frame_facts natural`); (3) for the taken jumps into a
    held strat (the strat starts at their landing and holds moves), and for the sweep's 221 and 143 low-fit jumps, the
    fit toward the contact target against the fit toward the momentum target, aimed and best option."""
    totals, fits = collections.Counter(), collections.Counter()
    seconds, shift = [], {'position': [], 'velocity': []}
    cases = collections.defaultdict(list)
    sizes = collections.Counter()
    for path in sorted((Path(label_dir) / 'runs').glob('*/*.json.gz')):
        name = path.name[:-len('.json.gz')]
        facts = Path(out_dir) / path.parent.name / (name + '.jsonl.gz')
        if not facts.exists():
            continue
        with gzip.open(path, 'rt') as handle:
            run = json.load(handle)
        _, _, route = used_records(run)
        route_ids = {record for records in route.values() for record in records}
        totals['runs'] += 1
        witness_states = {}
        for line in (Path(sweep_dir) / path.parent.name / (name + '.jsonl')).read_text().splitlines():
            state = json.loads(line)
            if state['record'] in route_ids and state['taken']:
                witness_states[(state['record'], state['tick'])] = state
        no_landing, low = low_fit_sets(witness_states.values())
        sizes['the 221'] += len(no_landing)
        sizes['the 143'] += len(low)
        with gzip.open(facts, 'rt') as handle:
            for line in handle:
                state = json.loads(line)
                facts_of = state['loop']
                totals[f'1. {facts_of["source"]}: {facts_of.get("status") or "witness"}'
                       + (', no start' if state['start'] is None else '')] += 1
                if facts_of['source'] == 'solve':
                    seconds.append(facts_of['seconds'])
                for key in shift:
                    if 'shift' in facts_of:
                        shift[key].append(facts_of['shift'][key])
                if state['start'] is None or not state['taken']:
                    continue
                taken = state['moves'][state['taken'][0]]
                if taken.get('contact') is None:
                    continue
                key = (state['record'], state['tick'])
                totals['route jumps'] += 1
                if key in witness_states:
                    totals['route jumps also in the sweep'] += 1
                    rank(totals, '2. loop start, ', state)
                    rank(totals, '2. witness start, ', witness_states[key])
                momentum = taken.get('momentum')
                landing = state['tick'] + taken['airtime']
                groups = [group for group, member in (
                    ('into a held strat', momentum is not None and momentum['heldStart'] == landing and momentum['heldMoves']),
                    ('the 221', key in no_landing), ('the 143', key in low)) if member]
                for group in groups:
                    totals[f'3. {group}'] += 1
                    for label, aimed_only in (('aimed', True), ('best option', False)):
                        contact_fit = best(taken['contact'], aimed_only)['fit']
                        momentum_fit = None if momentum is None else best(momentum, aimed_only)['fit']
                        fits[(group, label, 'contact', band(contact_fit))] += 1
                        fits[(group, label, 'momentum', 'no momentum point' if momentum_fit is None else band(momentum_fit))] += 1
                        if momentum_fit is not None:
                            fits[(group, label, 'momentum against contact',
                                  'higher' if momentum_fit > contact_fit else 'equal' if momentum_fit == contact_fit else 'lower')] += 1
                    if momentum is not None:
                        contact_fit, momentum_fit = best(taken['contact'])['fit'], best(momentum)['fit']
                        cases[(group, 'momentum fits better' if momentum_fit > contact_fit else
                               'contact fits better' if contact_fit > momentum_fit else 'equal')].append(
                            (path.parent.name, name, state['tick'], taken['move'], momentum['heldMoves'],
                             round(contact_fit, 3), round(momentum_fit, 3), taken['contact']['target'], momentum['target']))
    for key in sorted(totals):
        print(f'{key}: {totals[key]}')
    print('sets from the sweep:', dict(sizes))
    print('1. solve seconds, deciles:', deciles(seconds))
    for key, values in shift.items():
        print(f'1. shift ({key}), deciles:', deciles(values))
    for key in sorted(fits):
        print('3.', ' / '.join(key) + ':', fits[key])
    for key in sorted(cases):
        print(f'== {" / ".join(key)}: {len(cases[key])}')
        for case in cases[key][:5]:
            print('  ', case)


if __name__ == '__main__':
    {'collect': collect, 'finals': finals, 'summarize': summarize, 'sweep': sweep, 'loop': loop}[sys.argv[1]](*sys.argv[2:])

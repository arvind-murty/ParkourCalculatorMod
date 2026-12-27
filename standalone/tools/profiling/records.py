"""Check a run's search records (pkc_solve --records) against its saved report.

    python -B -m tools.profiling.records RECORDS.jsonl REPORT.json.gz

Per frame it checks the record-to-counter map (docs/design/SEARCH_RECORDS.md), that every fate event's candidate
resolves to a program an event introduced (a checked candidate, a reserve, a frame root, a node solve's held
alternative, a held take-off search or a leg's queued alternative), and that each frame on the best route chose its arrival through decision nodes
the records show queued and expanded. It prints one line per frame and exits 1 on any mismatch.
"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

from tools.profiling.trace import REPORT_TOOL, frames, read_report

FRAME_START = 'frameStart'


def load(path):
    """The search events (a --debug run's debug events are left out: tools.profiling.debug reads them)."""
    events = [e for e in map(json.loads, Path(path).read_text().splitlines()) if e['event'] != 'debug']
    if not events or events[0]['event'] not in ('header', 'resume'):
        raise ValueError(f'{path}: no header')
    return events


def introduced(events):
    """Every candidate id an event introduces."""
    ids = set()
    for e in events:
        if e['event'] == 'candidate':
            ids.update(i for i in (e['candidate'], e.get('reserve')) if i)
        elif e['event'] == 'fate':
            if e['fate'] in ('dropped', 'frame_root', 'queued_alternative', 'runs_reserved', 'sibling_ranked'):
                ids.add(e['candidate'])
            for alternative in e.get('alternatives', []):
                ids.add(alternative['candidate'])
    return ids


def counters(frame_events):
    """The generation counters the records imply (the record-to-counter map)."""
    candidates = [e for e in frame_events if e['event'] == 'candidate']
    fates = Counter(e['fate'] for e in frame_events if e['event'] == 'fate')
    generation = Counter(e['fate'] for e in candidates)
    screened = generation['screened'] + fates['screened']  # a restored backward variant's screen runs at its take
    return dict(
        generated=sum(e['source'] == 'expansion' for e in candidates),
        screened=screened,
        policyRejections=generation['policy_rejected'] + fates['policy_rejected_at_take'],
        expanded=fates['expanded'],
        emitted=fates['emitted'],
        exclusions=screened + generation['policy_rejected'])


def route_frames(dfs):
    """(frame, chosen record id) of each frame on the best route, first frame first; empty without a best."""
    by_id = {f['id']: f for f in frames({'dfs': dfs})}
    chosen = [t for t in dfs['transitions'] if t['kind'] == 'incumbent']
    if not chosen:
        return []
    route, frame, candidate = [], by_id[chosen[-1]['frame']], chosen[-1]['candidate']
    while True:
        route.append((frame, candidate))
        parent = frame.get('parent')
        if not parent:
            return route[::-1]
        frame, candidate = by_id[parent['frame']], parent['candidate']


def route_problems(frame, candidate, frame_events):
    """What the records lack to explain the frame's choice of `candidate`."""
    problems = []
    fates = defaultdict(set)  # by record id (a scored arrival's score key), else candidate id
    for e in frame_events:
        if e['event'] == 'fate':
            fates[e.get('record', e['candidate'])].add(e['fate'])
    if 'choose' not in fates[candidate]:
        problems.append(f'{candidate[:12]} has no choose event')
    record = next((r for r in frame['records'] if r['id'] == candidate), None)
    if record is None:
        return problems + [f'{candidate[:12]} is no record of the frame']
    if 'emitted' not in fates[record['candidateKey']]:
        problems.append(f'{candidate[:12]} was never emitted by the frontier')
    parents = frame['generation']['continuation'].get('decisionParents', {})
    queued = {e['node'] for e in frame_events if e['event'] == 'candidate' and e['node']}
    queued |= {e['node'] for e in frame_events if e['event'] == 'fate' and e.get('node')}
    expanded = {e['candidate'] for e in frame_events if e['event'] == 'fate' and e['fate'] == 'expanded'}
    expanded_nodes = {e.get('node') for e in frame_events if e['event'] == 'fate' and e['fate'] == 'expanded'}
    roots = {e['candidate'] for e in frame_events if e['event'] == 'fate' and e['fate'] == 'frame_root'}
    node = record['program'].get('decisionNode')
    first = True
    while node and node != FRAME_START:
        if node not in queued:
            problems.append(f'node {node[:12]} is on no candidate')
        if not first and node not in expanded_nodes:
            problems.append(f'node {node[:12]} was never expanded')
        first = False
        node = parents.get(node)
    if not roots & expanded:
        problems.append('no frame root was expanded')
    return problems


def check(records_path, report_path, tool=REPORT_TOOL):
    events = load(records_path)
    dfs = read_report(report_path, tool)['result']['searchState']['dfs']
    known = introduced(events)
    by_frame = defaultdict(list)
    for e in events[1:]:
        if e['event'] != 'resume':
            by_frame[e['frame']].append(e)
    route = {frame['id']: candidate for frame, candidate in route_frames(dfs)}
    failures = 0
    for frame in sorted(frames({'dfs': dfs}), key=lambda f: f['id']):
        frame_events = by_frame.get(frame['id'], [])
        state = frame['generation'].get('continuation') or {}
        saved = dict(generated=state.get('generated', 0), screened=state.get('screened', 0),
                     policyRejections=state.get('policyRejections', 0), expanded=state.get('expanded', 0),
                     emitted=state.get('emitted', 0), exclusions=len(state.get('exclusions', [])))
        implied = counters(frame_events)
        problems = [f'{k} {implied[k]} recorded, {saved[k]} saved' for k in saved if implied[k] != saved[k]]
        unresolved = {e['candidate'] for e in frame_events if e['event'] == 'fate' and e['candidate'] not in known}
        if unresolved:
            problems.append(f'{len(unresolved)} fate ids resolve to no candidate: ' +
                            ', '.join(sorted(i[:12] for i in unresolved)[:5]))
        if frame['id'] in route:
            problems += route_problems(frame, route[frame['id']], frame_events)
        failures += bool(problems)
        print(f"frame {frame['id']}: {len(frame_events)} events, " +
              ', '.join(f'{k} {v}' for k, v in saved.items()) + ('; route' if frame['id'] in route else '') +
              (': ' + '; '.join(problems) if problems else ': ok'))
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('records', type=Path)
    parser.add_argument('report', type=Path)
    parser.add_argument('--report-tool', type=Path, default=REPORT_TOOL)
    args = parser.parse_args()
    return 1 if check(args.records, args.report, args.report_tool) else 0


if __name__ == '__main__':
    sys.exit(main())

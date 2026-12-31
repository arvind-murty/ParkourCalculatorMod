"""Solve the case files with the backward search and compare ticks, solves and instructions with the ledger in docs/PERFORMANCE.md."""

import argparse
import json
from pathlib import Path
import re
import subprocess
import tempfile

from tools.paths import STANDALONE_ROOT
from tools.profiling.run import SOLVE_TOOL

CASES, LEDGER = STANDALONE_ROOT / 'cases', STANDALONE_ROOT / 'docs/PERFORMANCE.md'
HEAD = '| Case | Anchors | Ticks | Solves | Billion instructions | Solver |'
LINE = '| --- | --- | --- | --- | --- | --- |'


def recorded(text):
    """The ledger's rows by (case, anchors), as text cells."""
    lines = text.splitlines()
    rows = {}
    for line in lines[lines.index(HEAD)+2:]:
        if not line.startswith('|'):
            break
        case, *cells = [cell.strip() for cell in line.strip('|').split('|')]
        rows[case.strip('`'), cells[0]] = cells[1:]
    return rows


def with_rows(text, new):
    """The page with these rows new in its ledger, by case, each without its anchors first."""
    lines, rows = text.splitlines(), {**recorded(text), **new}
    first = last = lines.index(HEAD)+2
    while last < len(lines) and lines[last].startswith('|'):
        last += 1
    order = sorted(rows, key=lambda key: (key[0], key[1] != 'none'))
    lines[first:last] = [f'| `{case}` | {anchors} | '+' | '.join(rows[case, anchors])+' |' for case, anchors in order]
    return '\n'.join(lines)+'\n'


def case_files():
    """Every case file, the ones with a request."""
    return [path for path in sorted(CASES.rglob('*.json')) if 'request' in json.loads(path.read_text())]


def measure(case, anchors, solver, seconds):
    """(ticks, solves, instructions) of one solve, as `pkc_solve` counts them; none when it ran out of time. macOS only: the count
    is `time -l`'s, of this process alone."""
    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        fixture = json.loads(case.read_text())
        if not anchors:
            fixture['anchorSearch'] = {**(fixture.get('anchorSearch') or {}), 'anchors': []}
        (folder/'case.json').write_text(json.dumps(fixture))
        command = [str(solver), '--search', 'backward', '--seconds', str(seconds), '--input', str(folder/'case.json'), '--output', str(folder/'report.json.gz')]
        done = subprocess.run(['/usr/bin/time', '-l', *command], capture_output=True, text=True)
    counted = re.search(r'(\d+)\s+instructions retired', done.stderr)
    if not done.stdout.strip() or not counted:
        raise SystemExit(f'{case.name}: {done.stderr.strip()[-400:]}')
    summary = json.loads(done.stdout)
    if summary['termination'] == 'deadline':
        return None
    return summary.get('ticks'), summary['work']['solverCalls'], int(counted[1])


def cells(measured, solver):
    ticks, solves, instructions = measured
    return ['no route' if ticks is None else str(ticks), f'{solves:,}', f'{instructions/1e9:.3f}', solver]


def revision():
    """The commit the solver was built from, with a + when its sources have changed since."""
    def git(*args):
        return subprocess.check_output(['git', *args], cwd=STANDALONE_ROOT, text=True).strip()
    return git('rev-parse', '--short=9', 'HEAD')+('+' if git('status', '--porcelain', '--', 'native/cpp/src', 'native/cpp/include') else '')


def main(given=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='*', type=Path, help='case files (default: all in cases/)')
    parser.add_argument('--anchors', action='store_true', help='with the anchors of the cases that have some; else without any')
    parser.add_argument('--record', action='store_true', help='write what was measured into the ledger')
    parser.add_argument('--solver', type=Path, default=SOLVE_TOOL)
    parser.add_argument('--seconds', type=float, default=600., help='stop a solve after this long; it is not recorded then (default 600)')
    args = parser.parse_args(given)
    if args.record and args.solver != SOLVE_TOOL:
        parser.error('--record is for the solver built from this checkout')
    before, measured_now, version, kind = recorded(LEDGER.read_text()), {}, revision(), 'its own' if args.anchors else 'none'
    for case in args.cases or case_files():
        case = case.resolve()
        if args.anchors and not (json.loads(case.read_text()).get('anchorSearch') or {}).get('anchors'):
            continue
        name = case.relative_to(CASES).as_posix()
        measured = measure(case, args.anchors, args.solver, args.seconds)
        if measured is None:
            print(f'{name}: not finished in {args.seconds:g} s', flush=True)
            continue
        new, old = cells(measured, version), before.get((name, kind))
        change = ''
        if old:
            change = f' ({(measured[2]/1e9/float(old[2])-1)*100:+.1f}% on {old[3]}'
            change += ''.join(f', {what} were {was}' for what, was, now in zip(('ticks', 'solves'), old, new) if was != now)+')'
        print(f'{name}: {new[0]} ticks, {new[1]} solves, {new[2]} billion instructions{change or " (not in the ledger)"}', flush=True)
        measured_now[name, kind] = new
    if args.record:  # into the page as it is by now: a run takes minutes
        LEDGER.write_text(with_rows(LEDGER.read_text(), measured_now))


if __name__ == '__main__':
    main()

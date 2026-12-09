# Unverified, potentially useful: not in the current flow and not audited; verify before profiling again (README "Legacy").
"""Native stage profile of one solve: the solve runs uninstrumented while macOS `sample` reads its stacks.

python research/learned-search/sample_profile.py run CASE OUT_DIR [SECONDS]
python research/learned-search/sample_profile.py table OUT_DIR...

`run` starts `tools.profiling.run` on CASE, samples its `pkc_solve` process every millisecond in one-second chunks
until it exits, and writes `OUT_DIR/sample-*.txt` (the raw call graphs) and `OUT_DIR/sample.json`: per thread the sample count, and per function its inclusive count (samples with the function
on the stack, counted once per sample) and self count (samples with it on top). The search code is native
(`DfsSearch::run`); an external sampler adds no timers to the process.

`table` prints, per run, the inclusive share of the functions in STAGES, measured against the samples under
`DfsSearch::run`.
"""
import collections
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

LINE = re.compile(r'^(?P<indent>[ +!:|]*)(?P<count>\d+) (?P<symbol>.+?)(?:  \(in (?P<image>[^)]+)\))?(?: \+ \d+)?'
                  r'(?:  \[0x[0-9a-f]+(?:,0x[0-9a-f]+)*\])?(?:  [^ ].*)?$')


def parse(text):
    """Per thread: its sample count and its folded stacks ({"f1;f2;...;fn": samples with fn on top})."""
    graph = text.split('Call graph:\n', 1)[1].split('\nTotal number in stack', 1)[0]
    threads = {}
    stack = []

    def close(node):
        if node['count'] > node['children']:
            stacks = threads[stack[0]['symbol'] if stack else node['symbol']]['stacks']
            path = ';'.join(n['symbol'] for n in stack[1:]) + (';' if len(stack) > 1 else '') + node['symbol']
            stacks[path] = stacks.get(path, 0) + node['count'] - node['children']

    for raw in graph.splitlines():
        match = LINE.match(raw)
        if not match:
            continue
        depth, count, symbol = len(match['indent']), int(match['count']), match['symbol'].strip()
        while stack and stack[-1]['depth'] >= depth:
            close(stack.pop())
        if stack:
            stack[-1]['children'] += count
        else:
            symbol = symbol.split()[0]
            threads.setdefault(symbol, dict(samples=0, stacks={}))['samples'] += count
        stack.append(dict(depth=depth, count=count, symbol=re.sub(r'\(.*', '', symbol), children=0))
    while stack:
        close(stack.pop())
    return threads


# A sample's purpose is the highest-priority step on its stack, so a screen inside a node solve counts as the solve.
PURPOSES = (('frameEnd', ('DfsSearch::frame_end',)), ('arrival', ('DfsSearch::score',)),
            ('node solve', ('DfsSearch::evaluate_node', 'DfsSearch::node_search')),
            ('screen', ('NodeSearch::screen', 'NodeSearch::eligible', 'DfsSearch::eligible', 'DfsSearch::screen')),
            ('enumeration', ('generate_choices', 'append_choice', 'Frontier::expand', 'faster_takeoffs')))
# Its kind is the innermost match, read from the top of the stack.
KINDS = (('worker wait', ('__psynch_cvwait', 'condition_variable')),
         ('numerical', ('solve_numerical', 'DiskProblem', 'disk_decide', 'clarabel', 'Clarabel', 'qdldl', 'QDLDL')),
         ('hashing', ('sha256', 'pkc::digest', 'canonical_json', 'float_repr')),
         ('python', ('_PyEval_EvalFrameDefault',)),
         ('checkpoint', ('CheckpointEncoder',)),
         ('memory', ('operator new', 'operator delete', 'malloc', 'free', '_platform_memmove', 'shared_ptr')))


def classify(path):
    frames = path.split(';')
    if 'pkc::DfsSearch::run' not in frames:
        return 'outside search', None
    below = frames[frames.index('pkc::DfsSearch::run') + 1:]
    purpose = next((name for name, keys in PURPOSES if any(k in f for f in below for k in keys)), 'dfs other')
    kind = next((name for f in reversed(below) for name, keys in KINDS if any(k in f for k in keys)), 'other native')
    return purpose, kind


def table(*out_dirs):
    for out_dir in out_dirs:
        threads = json.loads((Path(out_dir) / 'sample.json').read_text())
        main = max(threads.values(), key=lambda t: t['samples'])
        summary = json.loads((Path(out_dir) / 'summary.json').read_text())
        purposes, cells = collections.Counter(), collections.Counter()
        for path, count in main['stacks'].items():
            purpose, kind = classify(path)
            purposes[purpose] += count
            cells[purpose, kind] += count
        search = main['samples'] - purposes['outside search']
        print(f"== {out_dir}: search {summary['searchSeconds']:.2f} s, expanded {summary['expandedPrefixes']},"
              f" {main['samples']} samples, {search} in DfsSearch::run")
        for purpose, count in purposes.most_common():
            if purpose == 'outside search':
                continue
            kinds = ', '.join(f'{kind} {100 * n / search:.1f}' for (p, kind), n in cells.most_common() if p == purpose)
            print(f'  {purpose:12s} {100 * count / search:5.1f}%  [{kinds}]')


def alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def run(case, out_dir, seconds='600'):
    out = Path(out_dir)
    out.parent.mkdir(parents=True, exist_ok=True)
    standalone = Path(__file__).resolve().parents[2]
    solve = subprocess.Popen([sys.executable, '-B', '-m', 'tools.profiling.run', '--input', case, '--output', str(out),
                              '--seconds', seconds], cwd=standalone,
                             stdout=open(str(out) + '.log', 'w'), stderr=subprocess.STDOUT)
    pid = None
    while pid is None and solve.poll() is None:
        found = subprocess.run(['pgrep', '-P', str(solve.pid), 'pkc_solve'], capture_output=True, text=True).stdout.split()
        if found:
            pid = int(found[0])
        else:
            time.sleep(.01)
    # `sample` loses the call graph when its process exits while sampling, so it reads one-second chunks of the live
    # pkc_solve; the chunk the solve ends in is lost.
    chunks = 0
    while pid is not None and alive(pid):
        subprocess.run(['sample', str(pid), '1', '1', '-file', str(out / f'sample-{chunks:05d}.txt')],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        chunks += 1
    code = solve.wait()
    threads = {}
    for path in sorted(out.glob('sample-*.txt')):
        text = path.read_text()
        if 'Call graph:' not in text:
            continue
        for name, thread in parse(text).items():
            merged = threads.setdefault(name, dict(samples=0, stacks={}))
            merged['samples'] += thread['samples']
            for stack, count in thread['stacks'].items():
                merged['stacks'][stack] = merged['stacks'].get(stack, 0) + count
    (out / 'sample.json').write_text(json.dumps(threads))
    print(out, 'solve exit', code, 'chunks', chunks, flush=True)


if __name__ == '__main__':
    {'run': run, 'table': table}[sys.argv[1]](*sys.argv[2:])

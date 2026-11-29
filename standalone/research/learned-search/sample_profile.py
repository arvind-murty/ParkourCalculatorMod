"""Native stage profile of one solve: the solve runs uninstrumented while macOS `sample` reads its stacks.

python research/learned-search/sample_profile.py run CASE OUT_DIR [SECONDS]
python research/learned-search/sample_profile.py table OUT_DIR...

`run` starts `tools.profiling.run --profile-mode none` on CASE (run from `standalone/` with the runbook environment),
samples its process every millisecond until it exits, and writes `OUT_DIR/sample.txt` (the raw call graph) and
`OUT_DIR/sample.json`: per thread the sample count, and per function its inclusive count (samples with the function
on the stack, counted once per sample) and self count (samples with it on top). The search code is native
(`DfsSearch::run`), so Python timers cannot split it; an external sampler adds no timers to the process.

`table` prints, per run, the inclusive share of the functions in STAGES, measured against the samples under
`DfsSearch::run`.
"""
import collections
import json
import re
import signal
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
            ('enumeration', ('generate_choices', 'append_choice', 'Frontier::expand', 'minimum_runs')))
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


def run(case, out_dir, seconds='600'):
    out = Path(out_dir)
    out.parent.mkdir(parents=True, exist_ok=True)
    done, release = Path(str(out) + '.done'), Path(str(out) + '.release')
    solve = subprocess.Popen([sys.executable, '-B', __file__, 'child', case, str(out), seconds],
                             stdout=open(str(out) + '.log', 'w'), stderr=subprocess.STDOUT)
    while not out.exists() and solve.poll() is None:
        time.sleep(.01)
    sampler = subprocess.Popen(['sample', str(solve.pid), '100000', '1', '-file', str(out / 'sample.txt')],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    while not done.exists() and solve.poll() is None:
        time.sleep(.01)
    # sample writes its report when interrupted; the solve waits until then so its stacks can still be symbolized.
    sampler.send_signal(signal.SIGINT)
    sampler.wait()
    release.touch()
    code = solve.wait()
    done.unlink(missing_ok=True)
    release.unlink(missing_ok=True)
    (out / 'sample.json').write_text(json.dumps(parse((out / 'sample.txt').read_text())))
    print(out, 'solve exit', code, flush=True)


def child(case, out_dir, seconds):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    import tools.profiling.run as profiler
    sys.argv[1:] = ['--input', case, '--output', out_dir, '--seconds', seconds, '--profile-mode', 'none']
    try:
        code = profiler.main()
    finally:
        Path(out_dir + '.done').touch()
        while not Path(out_dir + '.release').exists():
            time.sleep(.01)
    raise SystemExit(code)


if __name__ == '__main__':
    {'run': run, 'child': child, 'table': table}[sys.argv[1]](*sys.argv[2:])

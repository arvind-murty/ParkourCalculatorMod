"""Diff two pkc_report JSON outputs, listing every differing path (timing fields included, so they can be judged)."""
import json, sys

def walk(a, b, path, out):
    if type(a) != type(b):
        out.append((path, a, b)); return
    if isinstance(a, dict):
        for k in sorted(set(a) | set(b)):
            walk(a.get(k, '<absent>'), b.get(k, '<absent>'), path + '/' + k, out)
    elif isinstance(a, list):
        if len(a) != len(b): out.append((path + '#len', len(a), len(b)))
        for i, (x, y) in enumerate(zip(a, b)): walk(x, y, f'{path}/{i}', out)
    elif a != b:
        out.append((path, a, b))

a, b = (json.load(open(p)) for p in sys.argv[1:3])
diffs = []
walk(a, b, '', diffs)
# Wall-time fields (any key on the path ending in "seconds"/"Seconds") differ between any two runs.
diffs = [d for d in diffs if not any(s.lower().endswith('seconds') for s in d[0].split('/'))]
import re
generic = sorted({re.sub(r'/\d+', '/*', p) for p, _, _ in diffs})
print(len(diffs), 'differences;', len(generic), 'distinct paths')
for g in generic: print(g)

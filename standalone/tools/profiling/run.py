"""Run pkc_solve on a case, record its provenance and resource use, and trace the finished solve."""

import argparse
import hashlib
import json
from pathlib import Path
import resource
import subprocess
import sys
import time

from tools.paths import REPOSITORY_ROOT, STANDALONE_ROOT
from tools.profiling.trace import REPORT_TOOL, read_report, save, write as write_trace

SOLVE_TOOL = STANDALONE_ROOT / 'build/native/cpp/pkc_solve'


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--search', choices=('forward', 'backward'), default='forward',
                        help='which search solves the case (pkc_solve --search)')
    parser.add_argument('--seconds', type=float, default=300.)
    parser.add_argument('--max-solver-calls', type=int)
    parser.add_argument('--durable', action='store_true', help='save progress while solving (pkc_solve --save-progress)')
    parser.add_argument('--resume', type=Path)
    parser.add_argument('--records', action='store_true',
                        help='write the search records to records.jsonl (pkc_solve --records)')
    parser.add_argument('--debug', action='store_true',
                        help='add the debug events to the records (pkc_solve --debug; read them with tools.profiling.debug)')
    parser.add_argument('--solve-tool', type=Path, default=SOLVE_TOOL)
    parser.add_argument('--report-tool', type=Path, default=REPORT_TOOL)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    fixture = json.loads(args.input.read_text())
    fixture['settings']['seconds'] = args.seconds
    case = args.output / 'case.json'
    case.write_text(json.dumps(fixture))
    report_path = args.output / 'report.json.gz'
    command = [str(args.solve_tool), '--input', str(case), '--output', str(report_path)]
    if args.search != 'forward':
        command += ['--search', args.search]
    if args.max_solver_calls is not None:
        command += ['--max-solver-calls', str(args.max_solver_calls)]
    if args.durable:
        command.append('--save-progress')
    if args.resume is not None:
        command += ['--resume', str(args.resume)]
    if args.records or args.debug:
        command += ['--records', str(args.output / 'records.jsonl')]
    if args.debug:
        command.append('--debug')
    provenance = dict(
        sourceRevision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPOSITORY_ROOT, text=True).strip(),
        fixture=fixture, command=command, toolArguments=sys.argv, solveToolSHA256=sha256(args.solve_tool))
    save(args.output / 'provenance.json', provenance)
    started, before = time.monotonic(), resource.getrusage(resource.RUSAGE_CHILDREN)
    completed = subprocess.run(command, capture_output=True, text=True)
    after = resource.getrusage(resource.RUSAGE_CHILDREN)
    (args.output / 'solve.log').write_text(completed.stdout + completed.stderr)
    save(args.output / 'profile.json', dict(
        exitCode=completed.returncode, wallSeconds=time.monotonic() - started,
        cpuSeconds=(after.ru_utime - before.ru_utime) + (after.ru_stime - before.ru_stime),
        maxRssBytes=after.ru_maxrss * (1 if sys.platform == 'darwin' else 1024)))
    if completed.returncode not in (0, 130):
        print(completed.stderr, file=sys.stderr)
        return completed.returncode
    report = dict(read_report(report_path, args.report_tool), provenance=provenance)
    result = report['result']
    best = result['best']
    stop = write_trace(args.output, report, [])
    summary = dict(
        search=args.search,
        ticks=best['plan']['ticks'] if best else None,
        objective=best['candidate']['objective'] if best else None,
        searchSeconds=result['elapsedSeconds'], work=result['work'], termination=result['termination'], stop=stop,
        validation=report.get('validation'), cancelled=completed.returncode == 130)
    if args.search == 'backward':
        summary['backwardSearch'] = {k: v for k, v in result['backwardSearch'].items() if k not in ('route', 'openRoutes', 'byFace')}
    else:
        dfs = result['searchState']['dfs']
        reserves = dfs.get('finishReserves', [])
        summary.update(
            firstFullSolutionSeconds=dfs.get('firstFullSolutionSeconds'), expandedPrefixes=result['expandedPrefixes'],
            finishReserves=len(reserves), finishRestorations=sum(bool(v.get('restored')) for v in reserves),
            unresolvedBranches=result.get('anchorSearch', {}).get('unresolvedBranches', 0),
            interactionMetrics=result.get('interactionGate', {}).get('metrics', {}),
            relaxationChecks=result.get('interactionGate', {}).get('relaxation', {}),
            transferTimeBounds=dfs.get('transferTimeBounds', {}), resume=result.get('resume'), durable=args.durable)
    save(args.output / 'summary.json', summary)
    print(json.dumps({k: v for k, v in summary.items() if k != 'validation'}), flush=True)
    return completed.returncode


if __name__ == '__main__':
    raise SystemExit(main())

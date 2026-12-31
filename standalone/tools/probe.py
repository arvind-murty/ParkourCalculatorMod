"""Run an experiment in C++ against the solver as it is and with changed copies of its sources, leaving the tree alone."""
import argparse
import difflib
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time

from tools.paths import STANDALONE_ROOT

NATIVE = STANDALONE_ROOT / 'native/cpp'
BUILD = STANDALONE_ROOT / 'build/native/cpp'
PROBES = STANDALONE_ROOT / 'build/probes'
COVERAGE = ['-fprofile-instr-generate', '-fcoverage-mapping']
SHOWN = 40  # lines of a program's output; the rest stays in its file


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source(path):
    """A solver source as given (`src/...`, relative to native/cpp), checked."""
    if not path.startswith('src/') or not path.endswith('.cpp') or not (NATIVE / path).is_file():
        raise SystemExit(f'{path}: name a .cpp file of the solver relative to {NATIVE}, such as src/search/repair.cpp; '
                         'a header is compiled into the whole library, so a changed one needs a worktree of its own')
    return path


def start(args):
    folder = PROBES / args.name
    if folder.exists():
        raise SystemExit(f'{folder} exists: take another name')
    changes = [source(path) for path in args.change]
    folder.mkdir(parents=True)
    for path in changes:
        copy = folder / 'changed' / path
        copy.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(NATIVE / path, copy)
        print(f'edit   {copy}')
    (folder / 'probe.json').write_text(json.dumps({path: digest(NATIVE / path) for path in changes}, indent=2) + '\n')
    print(f'write  {folder / "probe.cpp"}')


def execute(command, cwd=None):
    result = subprocess.run([str(part) for part in command], cwd=cwd, capture_output=True, text=True)
    if result.returncode:
        errors = [line for line in (result.stdout + result.stderr).splitlines() if 'error' in line.lower() or 'Undefined' in line]
        raise SystemExit('\n'.join(errors[:SHOWN]) or (result.stdout + result.stderr)[-4000:])
    return result.stdout


def changed_sources(folder):
    """The probe's copies, each really changed and still a copy of what the tree has."""
    copies = json.loads((folder / 'probe.json').read_text())
    difference = []
    for path, original in copies.items():
        if digest(NATIVE / path) != original:
            raise SystemExit(f'{path} has changed in the tree since this probe copied it: start a new probe')
        lines = [(file / path).read_text().splitlines(keepends=True) for file in (NATIVE, folder / 'changed')]
        if lines[0] == lines[1]:
            raise SystemExit(f'{folder / "changed" / path} is not changed yet')
        difference += difflib.unified_diff(*lines, f'a/{path}', f'b/{path}')
    (folder / 'changes.diff').write_text(''.join(difference))
    return list(copies)


class Compiler:
    """Compiles and links the way CMake does the test binary, whose flags and libraries it takes over."""

    def __init__(self):
        target = BUILD / 'tests/CMakeFiles/pkc_tests.dir'
        if not (target / 'link.txt').is_file():
            raise SystemExit(f'no build tree at {BUILD}: python -m tools.native_cpp build')
        flags = dict(line.split(' = ', 1) for line in (target / 'flags.make').read_text().splitlines() if ' = ' in line)
        self.flags = [flag for key in ('CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS') for flag in shlex.split(flags.get(key, ''))]
        link = shlex.split((target / 'link.txt').read_text())
        self.compiler, rest = link[0], [part for part in link[1:] if not part.endswith('.o')]
        output = rest.index('-o')
        self.link_flags, self.libraries = rest[:output], rest[output + 2:]

    def compile(self, file, into, original=None, extra=()):
        # A copy finds what its original includes relative to itself.
        beside = ['-iquote', str(original.parent)] if original else []
        output = into / (re.sub(r'\W', '_', str(original.relative_to(NATIVE)) if original else file.stem) + '.o')
        execute([self.compiler, *self.flags, *beside, *extra, '-c', file, '-o', output], BUILD / 'tests')
        return output

    def link(self, objects, program, extra=()):
        # An object ahead of the libraries takes the place of the library's own.
        execute([self.compiler, *self.link_flags, *extra, *objects, '-o', program, *self.libraries], BUILD / 'tests')


def run_program(program, arguments, seconds, output, **environment):
    """The program's exit code, or None out of time. The solver's worker processes end with it."""
    began = time.monotonic()
    with output.open('w') as out:
        process = subprocess.Popen([program, *arguments], stdout=out, stderr=subprocess.STDOUT, start_new_session=True,
                                   env={**os.environ, **environment})
        try:
            code = process.wait(seconds)
        except subprocess.TimeoutExpired:
            code = None
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                pass
            process.wait()
    lines = output.read_text(errors='replace').splitlines()
    lines = [line for line in lines if not re.match(r'\[( RUN     |       OK|[-=]{9}).\]|$', line)]  # GoogleTest's of what passes
    unfinished = f'stopped after {seconds} s, unfinished, which proves nothing: take fewer or smaller courses'
    verdict = unfinished if code is None else f'exit {code}'
    print(f'\n== {program.parent.name}: {verdict}, {time.monotonic() - began:.1f} s, {len(lines)} lines in {output}')
    if len(lines) > SHOWN:
        print(f'(the last {SHOWN})')
    print('\n'.join(line[:240] for line in lines[-SHOWN:]))
    return code


def reached(program, folder, original, first, last):
    """How often each line, and each side of each condition, of `original` ran."""
    profile = folder / 'reach.profdata'
    raw = [str(p) for p in folder.glob('reach-*.profraw')]
    if not raw:
        raise SystemExit('nothing counted: the program was stopped before its end')
    execute(['xcrun', 'llvm-profdata', 'merge', '-sparse', *raw, '-o', profile])
    shown = execute(['xcrun', 'llvm-cov', 'show', program, f'-instr-profile={profile}', '-sources', original,
                     '--show-branches=count', '--show-instantiations=false'])
    print(f'\n== reached in {original}:{first}-{last} (line | times | code)')
    for line in shown.splitlines():
        number = re.match(r'\s*(\d+)\|', line) or re.match(r'\s*\|\s*Branch \((\d+):', line)
        if number and first <= int(number[1]) <= last:
            print(line[:200])


def run(args):
    folder = PROBES / args.name
    if not (folder / 'probe.json').is_file():
        raise SystemExit(f'no probe {folder}: python -m tools.probe start {args.name}')
    own = sorted(folder.glob('*.cpp')) + [NATIVE / test for test in args.test]
    if not own:
        raise SystemExit(f'nothing to run: write {folder / "probe.cpp"} (a GoogleTest file, or with a main of its own)')
    changed = changed_sources(folder)
    compiler = Compiler()
    # The library as the tree stands now, so that no result is an older solver's.
    execute(['cmake', '--build', BUILD, '-j', '3', '--target', 'pkc_core', 'pkc_test_support', 'pkc_numerics_worker'])
    commit = execute(['git', 'rev-parse', '--short', 'HEAD'], STANDALONE_ROOT).strip()
    edited = ' with uncommitted changes' if execute(['git', 'status', '--porcelain', '--', NATIVE], STANDALONE_ROOT) else ''
    print(f'solver {commit}{edited}' + (f'; changed: {", ".join(changed)} ({folder / "changes.diff"})' if changed else ''))

    objects = folder / 'objects'
    shutil.rmtree(objects, ignore_errors=True)
    variants = {'as-is': []} | ({'changed': changed} if changed else {})
    for part in ('.', *variants):  # where the solver and the tests' helpers look for the worker
        (folder / part).mkdir(exist_ok=True)
        if part != 'changed' or changed:
            worker = folder / part / 'pkc_numerics_worker'
            worker.unlink(missing_ok=True)
            worker.symlink_to(BUILD / 'pkc_numerics_worker')
    objects.mkdir()
    probes = [compiler.compile(file, objects) for file in own]
    codes = {}
    for variant, copies in variants.items():
        parts = [compiler.compile(folder / 'changed' / path, objects, NATIVE / path) for path in copies]
        extra, environment = [], {}
        if args.reach and variant == 'as-is':
            path, _, lines = args.reach.partition(':')
            original = NATIVE / source(path)
            for old in folder.glob('reach*'):
                old.unlink()
            parts.append(compiler.compile(original, objects, original, COVERAGE))
            extra, environment = COVERAGE[:1], dict(LLVM_PROFILE_FILE=str(folder / 'reach-%p.profraw'))
        program = folder / variant / 'program'
        compiler.link([*probes, *parts], program, extra)
        codes[variant] = run_program(program, args.arguments, args.seconds, folder / f'{variant}.txt', **environment)
        if extra:
            first, _, last = lines.partition('-')
            reached(program, folder, original, int(first or 1), int(last or first or 10**9))
    return codes


def main(given):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    p = commands.add_parser('start', help='make the folder of a new probe, build/probes/NAME')
    p.add_argument('name')
    p.add_argument('--change', action='append', default=[], metavar='src/FILE.cpp', help='copy this solver source to change it there')
    p.set_defaults(run=start)
    p = commands.add_parser('run', help='build and run it: the solver as it is, then with the changed copies')
    p.add_argument('name')
    p.add_argument('--test', action='append', default=[], metavar='tests/FILE_test.cpp', help='run these existing tests as well')
    p.add_argument('--reach', metavar='src/FILE.cpp:FIRST-LAST', help='show how often these lines and each side of their conditions ran')
    p.add_argument('--seconds', type=float, default=30, help='stop each of the two programs after this long (default 30)')
    p.epilog = "What follows -- are the program's own arguments, such as --gtest_filter=NAME."
    p.set_defaults(run=run)
    split = given.index('--') if '--' in given else len(given)
    args = parser.parse_args(given[:split])
    args.arguments = given[split + 1:]
    args.run(args)


if __name__ == '__main__':
    main(sys.argv[1:])

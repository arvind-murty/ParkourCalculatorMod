"""Build the native C++ core (release, sanitize or address variant) and record its provenance."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

from tools.paths import STANDALONE_ROOT

SOURCE = STANDALONE_ROOT / 'native/cpp'
BUILDS = dict(release=STANDALONE_ROOT / 'build/native/cpp', sanitize=STANDALONE_ROOT / 'build/native/cpp-sanitize',
              address=STANDALONE_ROOT / 'build/native/cpp-address')
# AddressSanitizer, for ctest: its Python module loads only with the runtime inserted (RUNBOOK).
ADDRESS = ['-DCMAKE_BUILD_TYPE=Debug', '-DCMAKE_CXX_FLAGS=-fsanitize=address -fno-omit-frame-pointer',
           '-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address', '-DCMAKE_SHARED_LINKER_FLAGS=-fsanitize=address']


def save(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def build(args):
    directory = BUILDS[args.variant]
    configure = ['cmake', '-S', str(SOURCE), '-B', str(directory), f'-DPython_EXECUTABLE={sys.executable}',
                 f'-DPKC_SANITIZE={"ON" if args.variant == "sanitize" else "OFF"}'] + (ADDRESS if args.variant == 'address' else [])
    log = []
    for command in (configure, ['cmake', '--build', str(directory), '-j', str(os.cpu_count() or 4)]):
        result = subprocess.run(command, capture_output=True, text=True)
        log.append(dict(command=command, exitCode=result.returncode, output=result.stdout + result.stderr))
        if result.returncode:
            print(result.stdout + result.stderr, file=sys.stderr)
            raise SystemExit(f'native build failed: {" ".join(command)}')
    binary = next(directory.glob('_pkc_native*.so'))
    sources = sorted(p for p in SOURCE.rglob('*') if p.is_file())
    record = dict(variant=args.variant, python=sys.version, binary=str(binary),
                  binarySHA256=hashlib.sha256(binary.read_bytes()).hexdigest(),
                  compiler=subprocess.check_output(['c++', '--version'], text=True),
                  sourceSHA256={str(p.relative_to(SOURCE)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
                  commands=log)
    if args.output:
        save(args.output / 'build.json', record)
    print(json.dumps({k: record[k] for k in ('variant', 'binary', 'binarySHA256')}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    p = commands.add_parser('build')
    p.add_argument('--variant', choices=sorted(BUILDS), default='release')
    p.add_argument('--output', type=Path, help='directory for build.json provenance')
    args = parser.parse_args()
    build(args)


if __name__ == '__main__':
    main()

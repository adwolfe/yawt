#!/usr/bin/env python3
"""Run multi-run TrackingManager repeatability & baseline-comparison tests.

Usage:
  # Built-in synthetic multi-worm repeatability suite (no external files):
  python3 scripts/test_tracking_repeatability.py build

  # Replay an existing PROC_* folder read-only and check run-to-run repeatability:
  python3 scripts/test_tracking_repeatability.py build --run /path/to/PROC_... --runs 5

  # Save a compact baseline snapshot on one branch and compare on another:
  python3 scripts/test_tracking_repeatability.py build --run /path/to/PROC_... --runs 1 --save-baseline /tmp/base.json
  python3 scripts/test_tracking_repeatability.py build --run /path/to/PROC_... --runs 3 --compare /tmp/base.json
"""
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
build = Path(sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else root / 'build').resolve()
extra_args = sys.argv[2:] if len(sys.argv) > 1 and not sys.argv[1].startswith('-') else sys.argv[1:]

subprocess.run(['cmake', '--build', str(build), '-j', '4'], check=True)
commands = json.loads((build / 'compile_commands.json').read_text())
entry = next(c for c in commands if Path(c['file']).name == 'main.cpp')
compile_args = shlex.split(entry['command'])
link_args = shlex.split((build / 'CMakeFiles/yawt.dir/link.txt').read_text())

with tempfile.TemporaryDirectory(prefix='yawt-repeatability-test-') as temp:
    obj = str(Path(temp) / 'regression.o')
    binary = str(Path(temp) / 'regression')
    support = str(Path(temp) / 'application_main.o')
    support_args = list(compile_args)
    support_args[support_args.index('-o') + 1] = support
    subprocess.run([*support_args, '-Dmain=yawt_application_main'],
                   cwd=entry['directory'], check=True)
    compile_args[compile_args.index('-o') + 1] = obj
    compile_args[compile_args.index('-c') + 1] = str(root / 'tests/tracking_repeatability_regression.cpp')
    subprocess.run(compile_args, cwd=entry['directory'], check=True)
    link_args = [obj if a.endswith('/main.cpp.o') else a for a in link_args]
    link_args.append(support)
    link_args[link_args.index('-o') + 1] = binary
    subprocess.run(link_args, cwd=build, check=True)
    environment = dict(os.environ, QT_QPA_PLATFORM="offscreen", YAWT_REPO_ROOT=str(root))
    timeout_s = 600 if '--run' in extra_args else 120
    subprocess.run([binary, *extra_args], check=True, env=environment, timeout=timeout_s)

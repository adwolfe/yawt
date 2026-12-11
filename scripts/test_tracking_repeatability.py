#!/usr/bin/env python3
"""Run TrackingManager repeatability & baseline-comparison regressions via CMake/CTest.

Usage: python3 scripts/test_tracking_repeatability.py [build-dir] [extra test args...]
Or run the full suite via CTest: ctest --test-dir build --output-on-failure -j4
"""
import os
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
has_build_arg = len(sys.argv) > 1 and not sys.argv[1].startswith('-')
build = Path(sys.argv[1] if has_build_arg else root / 'build').resolve()
extra_args = sys.argv[2:] if has_build_arg else sys.argv[1:]

target = 'tracking_repeatability_regression'
subprocess.run(['cmake', '--build', str(build), '--target', target, '-j', '4'], check=True)

candidates = [
    build / target,
    build / f'{target}.exe',
    build / 'Release' / f'{target}.exe',
    build / 'Debug' / f'{target}.exe',
]
binary = next((p for p in candidates if p.is_file()), None)
if binary is None:
    sys.exit(f'Could not find built test binary {target} in {build}')

env = dict(os.environ, QT_QPA_PLATFORM='offscreen', YAWT_REPO_ROOT=str(root))
timeout_s = 600 if '--run' in extra_args else 180
subprocess.run([str(binary), *extra_args], check=True, env=env, timeout=timeout_s)

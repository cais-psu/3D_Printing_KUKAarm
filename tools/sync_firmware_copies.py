#!/usr/bin/env python3
"""Check or refresh the top-level copies of the canonical Arduino sketches."""
import argparse
from pathlib import Path
import shutil

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--write', action='store_true')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
for role in ('bed', 'extruder'):
    name = role + '_node.ino'
    canonical = root / 'kmriiwa_thermal_demo/firmware' / (role + '_node') / name
    copy = root / name
    if args.write:
        shutil.copy2(canonical, copy)
    if copy.read_bytes() != canonical.read_bytes():
        raise SystemExit('Stale top-level copy: ' + name)
    print('Identical canonical and top-level sketch:', name)

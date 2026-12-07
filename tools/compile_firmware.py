#!/usr/bin/env python3
"""Compile both Mega sketches; this utility has no upload or serial operation."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cli', default='arduino-cli')
parser.add_argument('--config', type=Path)
parser.add_argument('--compiler-path', help='Optional AVR compiler directory, ending in /')
parser.add_argument('--output', type=Path)
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
output = (args.output or root / 'artifacts').resolve()
output.mkdir(parents=True, exist_ok=True)
package = root / 'kmriiwa_thermal_demo'
sources = {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
           for path in sorted((package / 'firmware').rglob('*'))
           if path.is_file() and path.suffix in ('.ino', '.h', '.cpp', '.properties')}
result = {'fqbn': 'arduino:avr:mega:cpu=atmega2560', 'sources': sources, 'builds': {}}
for role in ('bed', 'extruder'):
    sketch = package / 'firmware' / (role + '_node')
    target = output / role
    target.mkdir(exist_ok=True)
    command = [args.cli]
    if args.config:
        command += ['--config-file', str(args.config.resolve())]
    command += ['compile', '--fqbn', result['fqbn'], '--warnings', 'all',
                '--libraries', str(package / 'firmware/libraries'),
                '--build-path', str(output / 'build' / role),
                '--output-dir', str(target)]
    if args.compiler_path:
        command += ['--build-property', 'compiler.path=' + args.compiler_path]
    command.append(str(sketch))
    process = subprocess.run(command, capture_output=True, text=True)
    log = process.stdout + process.stderr
    (target / 'compile.log').write_text(log)
    entry = {'command': command, 'returncode': process.returncode,
             'artifacts': {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                           for path in target.glob('*.hex')}}
    for key, pattern in [('flash_bytes', r'Sketch uses ([0-9]+) bytes'),
                         ('ram_bytes', r'Global variables use ([0-9]+) bytes')]:
        match = re.search(pattern, log)
        if match:
            entry[key] = int(match[1])
    result['builds'][role] = entry
    (output / 'compile_manifest.json').write_text(json.dumps(result, indent=2) + '\n')
    print(log, end='')
    if process.returncode:
        raise SystemExit(process.returncode)
print('Both sketches compiled. No firmware was uploaded.')

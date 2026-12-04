#!/usr/bin/env python3
"""Post-approval STATUS-only network acceptance check. STATUS renews the bed lease."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from pathlib import Path
import socket
import sys
import time

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / 'kmriiwa_thermal_demo/src'))
from kmriiwa_thermal_demo.protocol import parse_status

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--duration', type=float, default=600)
parser.add_argument('--interval', type=float, default=0.5)
parser.add_argument('--timeout', type=float, default=0.5)
parser.add_argument('--output', type=Path, default=Path('network_status.csv'))
args = parser.parse_args()
if not (0 < args.duration <= 86400 and args.interval >= 0.1 and args.timeout > 0):
    parser.error('Use a positive duration/timeout and interval >= 0.1 seconds.')

def query(item):
    role, host = item
    started = time.monotonic()
    raw = ''
    try:
        deadline = started + args.timeout
        with socket.create_connection((host, 8888), timeout=args.timeout) as client:
            client.sendall(b'STATUS\n')
            data = bytearray()
            while b'\n' not in data:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('Complete STATUS reply missed the request deadline')
                client.settimeout(remaining)
                chunk = client.recv(min(256, 512 - len(data)))
                if not chunk:
                    raise RuntimeError('Connection closed before reply newline')
                data.extend(chunk)
                if len(data) >= 512 and b'\n' not in data:
                    raise RuntimeError('Reply exceeds limit')
            raw = data.decode('ascii').splitlines()[0]
            parse_status(raw, role)
            if time.monotonic() > deadline:
                raise TimeoutError('Complete STATUS reply missed the request deadline')
        error = ''
    except Exception as exception:
        error = type(exception).__name__ + ': ' + str(exception)
    return role, round(time.monotonic() - started, 6), raw, error

started = time.monotonic()
deadline = started
count = errors = 0
with args.output.open('w', newline='') as log, ThreadPoolExecutor(max_workers=2) as pool:
    writer = csv.writer(log)
    writer.writerow(['elapsed_s', 'board', 'latency_s', 'reply', 'error'])
    while time.monotonic() - started < args.duration:
        for role, latency, reply, error in pool.map(query, [('bed', '192.168.1.11'), ('nozzle', '192.168.1.10')]):
            writer.writerow([round(time.monotonic() - started, 3), role, latency, reply, error])
            count += 1
            errors += bool(error)
            if error:
                print(role, error, flush=True)
        log.flush()
        deadline += args.interval
        if deadline > time.monotonic():
            time.sleep(deadline - time.monotonic())
print(f'{count} STATUS requests; {errors} errors. Log: {args.output}')
raise SystemExit(bool(errors))

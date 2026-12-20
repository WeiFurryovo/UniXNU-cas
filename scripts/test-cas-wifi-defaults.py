#!/usr/bin/env python3
"""Check the daily Wi-Fi profile and, optionally, its command line in a packed boot.img."""
import argparse
import mmap
from pathlib import Path
import tomllib

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('image', nargs='?', type=Path)
options = parser.parse_args()
board = Path(__file__).resolve().parents[1] / 'board.toml'
args = tomllib.loads(board.read_text())['payload']['kernel_args']
line = ' '.join(args).encode()
if len(line) >= 1000:
    raise SystemExit(f'cas: {len(line)} bytes, keep the command line below 1000')

# Without the explicit filter override, DHCP and router pings still work but DNS does not.
for flag in ('cas-wifi=7', 'cas-wifi-join=1', 'cas-wifi-net=1', 'cas-wifi-net-filter=0'):
    name = flag.split('=')[0]
    if [arg for arg in args if arg.split('=')[0] == name] != [flag]:
        raise SystemExit(f'cas: expected exactly one {flag} in the daily profile')
if any(arg.split('=')[0] == 'cas-wifi-net-names' and arg != 'cas-wifi-net-names=0' for arg in args):
    raise SystemExit('cas: DNS/TLS name logging must stay off in the daily profile')

if options.image:
    with options.image.open('rb') as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as image:
        if image.find(b'\nargs = "' + line + b'"\n') < 0:
            raise SystemExit('cas: packed command line does not match board.toml')
print(f'cas Wi-Fi defaults: normal traffic, no name logging, {len(line)}-byte command line')

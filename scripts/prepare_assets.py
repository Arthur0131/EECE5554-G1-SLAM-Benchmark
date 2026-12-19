"""Restore version-matched external inputs next to the course source."""
import argparse
import hashlib
import json
from pathlib import Path

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--fpm', type=Path, required=True, help='Pinned upstream FPM checkout')
parser.add_argument('--rotary', type=Path, required=True, help='Licensed Example_Rotary.usda file')
parser.add_argument('--textures', type=Path, help="Samson distribution's textures directory")
args = parser.parse_args()
inputs = json.loads((root / 'external_inputs.json').read_text())
sources = {'fpm': args.fpm, 'rotary': args.rotary, 'textures': args.textures}
links = []
for item in inputs:
    parent = sources[item['source']]
    if parent is None:
        parser.error('Missing --' + item['source'])
    source = (parent / item['relative']).resolve()
    target = root / item['target']
    if not source.is_file():
        parser.error(f'Missing asset: {source}')
    with source.open('rb') as stream:
        if hashlib.file_digest(stream, 'sha256').hexdigest() != item['sha256']:
            parser.error(f'Asset checksum mismatch: {source}')
    if target.is_symlink() or target.exists():
        if target.resolve() != source:
            parser.error(f'Existing destination points elsewhere: {target}')
    else:
        links.append((target, source))
for target, source in links:
    target.parent.mkdir(parents=True, exist_ok=True)
    target.symlink_to(source)
for name in ('sim62_runs', 'sim62_logs'):
    (root / 'simulation/fpm_navigation' / name).mkdir(exist_ok=True)
print(f"Checked {len(inputs)} external inputs.")

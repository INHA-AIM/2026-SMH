"""Resolve session names before mounting a single read-only bag."""
import csv
from pathlib import Path
import sys


ROUTES = {
    'bag_20260711_144948': 'out', 'bag_20260711_150234': 'in',
    'bag_20260715_211840': 'out', 'bag_20260715_212049': 'in',
    'bag_20260715_230145': 'out', 'bag_20260715_230316': 'in',
}


def resolve_bag(name, root):
    if not name:
        raise ValueError('Empty session name')
    if Path(name).is_dir():
        return Path(name).resolve()
    root = root.resolve(strict=True)
    with (root / 'sessions.csv').open(encoding='utf-8-sig') as stream:
        folders = [row['folder'] for row in csv.DictReader(stream)
                   if name in (row['course'], row['folder'])]
    if len(folders) != 1:
        raise ValueError(f'Unknown or ambiguous session {name!r} in {root}')
    bag = (root / folders[0]).resolve(strict=True)
    if bag.parent != root or not bag.is_dir():
        raise ValueError(f'Invalid session path {bag}')
    return bag


if __name__ == '__main__':
    try:
        print(resolve_bag(sys.argv[1], Path(sys.argv[2])))
    except (ValueError, OSError, KeyError) as exc:
        sys.exit(str(exc))

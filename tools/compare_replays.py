"""Compare multiple offline run directories on one identical camera time axis."""
import argparse
import csv
import json
from pathlib import Path


def time_axis(directory):
    with (directory/'predicted.csv').open(newline='') as stream:
        return [(int(row['frame']), int(row['stamp_ns'])) for row in csv.DictReader(stream)]


def compare(directories):
    baseline = None
    results = []
    for directory in directories:
        data = json.loads((directory/'summary.json').read_text())
        axis = time_axis(directory)
        if not axis or len(axis) != data['frames']:
            raise ValueError(f'Incomplete frame list in {directory}')
        key = (data['session'], data['route'], data['stride'], axis)
        if baseline is None:
            baseline = key
        elif key != baseline:
            raise ValueError(f'Different bag, route, sampling or timestamps in {directory}')
        results.append(data)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', nargs='+', type=Path)
    args = parser.parse_args()
    try:
        results = compare(args.directories)
    except (OSError, KeyError, ValueError) as exc:
        parser.error(str(exc))
    print('tracker  frames  lost  stop  flip   sat    dy(m)  dsteer    p50    p95  run')
    for d, row in zip(args.directories, results):
        p50, p95 = row['step_ms_p50_p95']
        dy, ds = row['mean_abs_target_y_delta_m'], row['mean_abs_steer_delta']
        print(f"{row['tracker']:<8} {row['frames']:6} {row['lost']:5} {row['stops']:5} "
              f"{row['flips']:5} {row['saturated']:5} {str(dy):>8} {str(ds):>8} "
              f"{p50:6.1f} {p95:6.1f}  {d.name}")


if __name__ == '__main__':
    main()

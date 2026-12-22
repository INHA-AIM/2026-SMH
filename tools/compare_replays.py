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


def split_metrics(directory, data):
    """Use reviewed frame ranges for scoring only. Never seed or restart the planner."""
    from replay_metrics import summarize

    labels = Path(__file__).resolve().parents[1]/'docs/entry-windows.csv'
    with labels.open(newline='') as stream:
        match = next((row for row in csv.DictReader(stream)
                      if row['session'] == data['session'] and row['route'] == data['route']), None)
    if not match or data['stride'] != 1:
        raise ValueError('Split comparison requires a labelled course bag at stride 1')
    first, split, aligned, last = (int(match[k]) for k in ('first', 'split', 'aligned', 'last'))
    with (directory/'predicted.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if [int(row['frame']) for row in rows[:last+1]] != list(range(last+1)):
        raise ValueError(f'Incomplete split window in {directory}')
    for row in rows[first:last+1]:
        for key in ('stamp_ns', 'frame'):
            row[key] = int(row[key])
        for key in ('steering', 'target_y_m', 'step_ms'):
            row[key] = float(row[key])
        row['fork'] = int(row['fork'])

    def onset(state):
        return next((int(row['frame']) for row in rows[:last+1] if row['state'] == state), None)

    sample = rows[first:last+1]
    result = summarize(sample, data['trim'])
    turning = rows[split:aligned]
    result.update(entry=onset('in_entry'), circle=onset('roundabout_circle'),
                  yellow_turn=sum(r['path'] == 'yellow_centerline' for r in turning),
                  turn_frames=len(turning))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--split', action='store_true', help='score only the reviewed first junction')
    parser.add_argument('directories', nargs='+', type=Path)
    args = parser.parse_args()
    try:
        results = compare(args.directories)
        if args.split:
            settings = {(r['require_green'], r['stop_on_red'], r['stop_on_aruco']) for r in results}
            if len(settings) != 1:
                raise ValueError('Compare runs with the same stop policy')
            for directory, data in zip(args.directories, results):
                data.update(split_metrics(directory, data))
    except (OSError, KeyError, ValueError) as exc:
        parser.error(str(exc))
    if args.split:
        print('entry / circle first frame and yellow path frames during split')
        for d, r in zip(args.directories, results):
            print(f"{r['entry']} / {r['circle']}    {r['yellow_turn']}/{r['turn_frames']}    {d.name}")
    print('tracker  frames  lost  stop  flip   sat    dy(m)  dsteer    p50    p95  run')
    for d, row in zip(args.directories, results):
        p50, p95 = row['step_ms_p50_p95']
        dy, ds = row['mean_abs_target_y_delta_m'], row['mean_abs_steer_delta']
        print(f"{row['tracker']:<8} {row['frames']:6} {row['lost']:5} {row['stops']:5} "
              f"{row['flips']:5} {row['saturated']:5} {str(dy):>8} {str(ds):>8} "
              f"{p50:6.1f} {p95:6.1f}  {d.name}")


if __name__ == '__main__':
    main()

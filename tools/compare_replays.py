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


def _window(directory, data, name):
    """Use reviewed frame ranges for scoring only. Never seed or restart the planner."""
    labels = Path(__file__).resolve().parents[1]/'docs'/f'{name}-windows.csv'
    with labels.open(newline='') as stream:
        match = next((row for row in csv.DictReader(stream)
                      if row['session'] == data['session'] and row['route'] == data['route']), None)
    if not match or data['stride'] != 1:
        raise ValueError(f'{name} comparison requires a labelled course bag at stride 1')
    bounds = {k: int(v) for k, v in match.items() if k not in ('session', 'route')}
    first, last = bounds['first'], bounds['last']
    with (directory/'predicted.csv').open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    if [int(row['frame']) for row in rows[:last+1]] != list(range(last+1)):
        raise ValueError(f'Incomplete {name} window in {directory}')
    for row in rows[first:last+1]:
        for key in ('stamp_ns', 'frame'):
            row[key] = int(row[key])
        for key in ('steering', 'target_y_m', 'step_ms'):
            row[key] = float(row[key])
        row['fork'] = int(row['fork'])
    return rows, bounds


def split_metrics(directory, data):
    from replay_metrics import summarize

    rows, bounds = _window(directory, data, 'entry')
    first, split, aligned, last = (bounds[k] for k in ('first', 'split', 'aligned', 'last'))

    def onset(state):
        return next((int(row['frame']) for row in rows[:last+1] if row['state'] == state), None)

    sample = rows[first:last+1]
    result = summarize(sample, data['trim'])
    turning = rows[split:aligned]
    result.update(entry=onset('in_entry'), circle=onset('roundabout_circle'),
                  yellow_turn=sum(r['path'] == 'yellow_centerline' for r in turning),
                  turn_frames=len(turning))
    return result


def roundabout_metrics(directory, data):
    """Check the actual state transitions in addition to two ordered marker events."""
    from replay_metrics import summarize

    rows, bounds = _window(directory, data, 'roundabout')
    end = bounds['last'] + 1
    sample = rows[bounds['first']:end]
    result = summarize(sample, data['trim'])
    events = None
    matched = None
    if 'pass_event' in rows[0]:
        # Include the approach so a spurious early count cannot be hidden.
        events = [i for i, row in enumerate(rows[:end]) if int(row['pass_event'])]
        matched = len(events) == 2 and all(
            bounds[key+'_first'] <= i <= bounds[key+'_last']
            and int(rows[i]['passes']) == n and rows[i]['state'] == state
            for n, (i, key, state) in enumerate(zip(
                events, ('keep', 'exit'), ('roundabout_circle', 'roundabout_exit')), 1)
        )
    result.update(pass_frames=events, matched_passes=matched,
                  arc_frames=sum(int(r.get('ring_rows', 0)) > 0 for r in sample),
                  exit_frame=next((i for i, row in enumerate(rows[:end])
                                   if row['state'] == 'roundabout_exit'), None))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    region = parser.add_mutually_exclusive_group()
    region.add_argument('--split', action='store_true', help='score the reviewed first junction')
    region.add_argument('--roundabout', action='store_true', help='score the IN lap and exit')
    parser.add_argument('directories', nargs='+', type=Path)
    args = parser.parse_args()
    try:
        results = compare(args.directories)
        if args.split or args.roundabout:
            settings = {(r['require_green'], r['stop_on_red'], r['stop_on_aruco']) for r in results}
            if len(settings) != 1:
                raise ValueError('Compare runs with the same stop policy')
            for directory, data in zip(args.directories, results):
                metric = split_metrics if args.split else roundabout_metrics
                data.update(metric(directory, data))
    except (OSError, KeyError, ValueError) as exc:
        parser.error(str(exc))
    if args.split:
        print('entry / circle first frame and yellow path frames during split')
        for d, r in zip(args.directories, results):
            print(f"{r['entry']} / {r['circle']}    {r['yellow_turn']}/{r['turn_frames']}    {d.name}")
    if args.roundabout:
        print('marker frames / keep then exit in reviewed windows / first exit frame / arc frames')
        for d, r in zip(args.directories, results):
            print(f"{r['pass_frames']} / {r['matched_passes']} / {r['exit_frame']} / "
                  f"{r['arc_frames']}    {d.name}")
    print('tracker  frames  lost  stop  flip   sat    dy(m)  dsteer    p50    p95  run')
    for d, row in zip(args.directories, results):
        p50, p95 = row['step_ms_p50_p95']
        dy, ds = row['mean_abs_target_y_delta_m'], row['mean_abs_steer_delta']
        print(f"{row['tracker']:<8} {row['frames']:6} {row['lost']:5} {row['stops']:5} "
              f"{row['flips']:5} {row['saturated']:5} {str(dy):>8} {str(ds):>8} "
              f"{p50:6.1f} {p95:6.1f}  {d.name}")


if __name__ == '__main__':
    main()

"""Compare multiple offline run directories on one identical camera time axis."""
import argparse
import csv
import json
from itertools import islice
from pathlib import Path


def time_axis(directory, data):
    with (directory/'predicted.csv').open(newline='') as stream:
        reader = csv.DictReader(stream)
        if ('p95_abs_steer_delta' not in data and
                {'path', 'steering'} <= set(reader.fieldnames or ())):
            from replay_metrics import steer_delta_p95, tracking_pairs

            # Compute the missing statistic without rewriting archived summaries.
            reader = list(reader)
            data['p95_abs_steer_delta'] = steer_delta_p95(tracking_pairs(reader))
        return [(int(row['frame']), int(row['stamp_ns'])) for row in reader]


def compare(directories):
    baseline = None
    results = []
    for directory in directories:
        data = json.loads((directory/'summary.json').read_text())
        axis = time_axis(directory, data)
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
    if not match:
        raise ValueError(f'{name} comparison requires a labelled course bag')
    stride, offset = data['stride'], data.get('stride_offset', 0)
    if not 0 <= offset < stride or (name in ('entry', 'return') and stride != 1):
        raise ValueError(f'Unsupported stride or offset for {name} comparison')
    bounds = {k: int(v) for k, v in match.items() if k not in ('session', 'route')}
    first, last = bounds['first'], bounds['last']
    expected = range(offset, last+1, stride)
    with (directory/'predicted.csv').open(newline='') as stream:
        rows = list(islice(csv.DictReader(stream), len(expected)))
    if (not expected or expected[-1] < first or
            [int(row['frame']) for row in rows] != list(expected)):
        raise ValueError(f'Incomplete {name} window or incorrect stride in {directory}')
    for row in rows:
        for key in ('stamp_ns', 'frame'):
            row[key] = int(row[key])
        if row['frame'] < first:
            continue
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
    sample = [row for row in rows if row['frame'] >= bounds['first']]
    result = summarize(sample, data['trim'])
    exit_frame = next((r['frame'] for r in rows if r['state'] == 'roundabout_exit'), None)
    events = None
    matched = None
    if 'pass_event' in rows[0]:
        # Include the approach so a spurious early count cannot be hidden.
        observed = [r for r in rows if int(r['pass_event'])]
        events = [r['frame'] for r in observed]
        matched = len(events) == 2 and events[1] == exit_frame and all(
            bounds[key+'_first'] <= row['frame'] <= bounds[key+'_last']
            and int(row['passes']) == n and row['state'] == state
            for n, (row, key, state) in enumerate(zip(
                observed, ('keep', 'exit'), ('roundabout_circle', 'roundabout_exit')), 1)
        )
    result.update(pass_frames=events, matched_passes=matched,
                  arc_frames=sum(int(r.get('ring_rows', 0)) > 0 for r in sample),
                  exit_frame=exit_frame)
    return result


def return_metrics(directory, data):
    """Score the fixed suffix even if a candidate never switched back to white."""
    from replay_metrics import summarize

    rows, bounds = _window(directory, data, 'return')
    suffix = rows[bounds['first']:]
    result = summarize(suffix, data['trim'])
    result['white_resume'] = next((r['frame'] for r in suffix if
                                   r['state'] == 'normal' and r['path'] == 'white_centerline'), None)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    region = parser.add_mutually_exclusive_group()
    region.add_argument('--return-road', action='store_true', help='score the full IN suffix after the ring')
    region.add_argument('--split', action='store_true', help='score the reviewed first junction')
    region.add_argument('--roundabout', action='store_true', help='score the IN lap and exit')
    parser.add_argument('directories', nargs='+', type=Path)
    args = parser.parse_args()
    try:
        results = compare(args.directories)
        if args.split or args.roundabout or args.return_road:
            settings = {(r['require_green'], r['stop_on_red'], r['stop_on_aruco']) for r in results}
            if len(settings) != 1:
                raise ValueError('Compare runs with the same stop policy')
            for directory, data in zip(args.directories, results):
                metric = return_metrics if args.return_road else (
                    split_metrics if args.split else roundabout_metrics)
                data.update(metric(directory, data))
    except (OSError, KeyError, ValueError) as exc:
        parser.error(str(exc))
    if args.return_road:
        for d, r in zip(args.directories, results):
            print(f"white resume {r['white_resume']} in {d.name}")
    if args.split:
        print('entry / circle first frame and yellow path frames during split')
        for d, r in zip(args.directories, results):
            print(f"{r['entry']} / {r['circle']}    {r['yellow_turn']}/{r['turn_frames']}    {d.name}")
    if args.roundabout:
        print('marker frames / keep then exit in reviewed windows / first exit frame / arc frames')
        for d, r in zip(args.directories, results):
            print(f"{r['pass_frames']} / {r['matched_passes']} / {r['exit_frame']} / "
                  f"{r['arc_frames']}    {d.name}")
    print('tracker  frames  lost  stop  flip   sat    dy(m)  dsteer  ds_p95  ms_p50  ms_p95  run')
    for d, row in zip(args.directories, results):
        p50, p95 = row['step_ms_p50_p95']
        dy, ds = row['mean_abs_target_y_delta_m'], row['mean_abs_steer_delta']
        print(f"{row['tracker']:<8} {row['frames']:6} {row['lost']:5} {row['stops']:5} "
              f"{row['flips']:5} {row['saturated']:5} {str(dy):>8} {str(ds):>8} "
              f"{str(row.get('p95_abs_steer_delta')):>8} {p50:7.1f} {p95:7.1f}  {d.name}")


if __name__ == '__main__':
    main()

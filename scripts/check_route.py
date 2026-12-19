"""Check geometric entry against the configured final waypoint and the genuine 10 s hold."""
import csv
import json
import math
import sys
from pathlib import Path

def check(run_dir, route_file):
    meta = json.loads((run_dir / 'run.json').read_text())
    route = json.loads(route_file.read_text())
    goal = route['segments'][-1]['end_xy']
    with (run_dir / 'tracking.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert meta['status'] == 'ROUTE_AND_HOLD_COMPLETED_REQUIRES_REVIEW', meta['status']
    assert len(rows) == meta['steps'] and all(r['done'] == 'False' for r in rows)
    segments = list(dict.fromkeys(r['segment'] for r in rows if r['segment']))
    assert segments == [s['id'] for s in route['segments']] == list('ABCDEFGH')
    i = next(i for i,r in enumerate(rows) if r['phase'] == 'complete')
    before, arrived, end = rows[i-1], rows[i], rows[-1]
    xy = lambda r: [float(r[k]) for k in ('x','y')]
    distance = lambda r: math.dist(xy(r), goal)
    assert before['segment']=='H' and distance(before) > .15 >= distance(arrived)
    hold = float(end['time_s']) - float(arrived['time_s'])
    assert hold >= 10 - 1e-6 and all(r['phase']=='complete' and all(float(r[k]) == 0 for k in ('vx','vy','wz')) for r in rows[i:])
    assert float(end['progress_m']) == meta['last_route_state']['progress_m'] == 50.
    return dict(passed=True, native_status=meta['status'], segments=segments, final_waypoint_m=goal,
                first_entry_s=float(arrived['time_s']), first_entry_xy_m=xy(arrived), first_entry_distance_m=distance(arrived),
                previous_distance_m=distance(before), hold_s=hold, final_time_s=float(end['time_s']), final_xy_m=xy(end),
                final_distance_m=distance(end), progress_m=50., resets=0, policy_steps=len(rows), source=str(run_dir))

if __name__ == '__main__':
    print(json.dumps(check(Path(sys.argv[1]), Path(sys.argv[2])), indent=2))

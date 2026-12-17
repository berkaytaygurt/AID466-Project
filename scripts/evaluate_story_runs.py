#!/usr/bin/env python3
"""System evaluation on the story scene: N repeated runs per target distance.

Each run starts its own simulation (no video recording, normal speed), measures the
robot-person gap from time-matched odometry, and writes one CSV per run. Distances are
interleaved (0.6, 1.2, 2.0, 0.6, ...) so that a machine that slows down over time does
not affect only one condition.

Run with no simulation open:
    ./aid466 evaluate-story --reps 10
Outputs: ~/ros2_ws/results/story_runs/  (runs/*.csv, summary.json, summary.csv, plots)

Gap definition (same as hospital_follower.py and verify_hospital_tracking.py):
    gap = horizontal centre distance - 0.70 m (robot front reference) - 0.225 m (person)
Pedestrian clearance is measured from /pedestrians/odom as
    centre distance - 0.70 m - 0.225 m (same body references as the gap).
The bed and IV stand are not published on a ROS topic, so they are not measured here.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry

ROBOT_FRONT = 0.70
PERSON_RADIUS = 0.225

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--reps', type=int, default=10, help='runs per distance (default 10)')
parser.add_argument('--gaps', type=float, nargs='+', default=[0.6, 1.2, 2.0])
parser.add_argument('--world', default='hospital_story.world')
parser.add_argument('--v-max', type=float, default=2.0, help='same as the survey videos (2.0)')
parser.add_argument('--timeout', type=float, default=180, help='wall-clock seconds per run')
parser.add_argument('--stop-after', type=float, default=6.0,
                    help='end the run when the person has stood still this long (sim s); '
                         'must be longer than the 3.2 s stop for the nurse with the bed')
parser.add_argument('--settle', type=float, default=0.05,
                    help='metrics start once |gap error| < settle after the person starts walking')
parser.add_argument('--tolerance', type=float, default=0.10, help='pass band (proposal: RMSE <= 0.10 m)')
parser.add_argument('--out', default=str(Path.home() / 'ros2_ws/results/story_runs'))
args = parser.parse_args()

out = Path(args.out)
(out / 'runs').mkdir(parents=True, exist_ok=True)
world = args.world if args.world.startswith('/') else \
    str(Path.home() / 'ros2_ws/src/following_study/worlds' / args.world)
order = [g for _ in range(args.reps) for g in args.gaps]


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def one_run(index, target):
    tag = f'run_{index:02d}_gap_{target:.1f}'
    log = (out / 'runs' / f'{tag}.log').open('w')
    process = subprocess.Popen(
        ['ros2', 'launch', 'following_study', 'simulation.launch.py', 'gui:=false',
         f'world:={world}', f'target_gap:={target}', f'v_max:={args.v_max}'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = Node('story_run_evaluation', parameter_overrides=[Parameter('use_sim_time', value=True)])
    latest, peds = {}, {}
    node.create_subscription(Odometry, '/person/odom', lambda m: latest.__setitem__('person', m), 10)
    node.create_subscription(Odometry, '/robot/odom', lambda m: latest.__setitem__('robot', m), 10)
    node.create_subscription(Odometry, '/pedestrians/odom', lambda m: peds.__setitem__(m.child_frame_id, m), 20)
    rows, last, walk_start, still_since, finished = [], -1.0, None, None, False
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.05)
            now = node.get_clock().now().nanoseconds * 1e-9
            if 'person' not in latest or 'robot' not in latest or now - last < .10:
                continue
            p, r = latest['person'], latest['robot']
            # Only compare person and robot poses taken at (almost) the same sim time.
            if abs(stamp(p) - stamp(r)) > .025 or now - max(stamp(p), stamp(r)) > .10:
                continue
            last = now
            pp, rp = p.pose.pose.position, r.pose.pose.position
            gap = math.hypot(pp.x - rp.x, pp.y - rp.y) - ROBOT_FRONT - PERSON_RADIUS
            speed = math.hypot(p.twist.twist.linear.x, p.twist.twist.linear.y)
            clear = [math.hypot(m.pose.pose.position.x - rp.x, m.pose.pose.position.y - rp.y)
                     - ROBOT_FRONT - PERSON_RADIUS for m in peds.values()]
            rows.append([now, pp.x, pp.y, speed, rp.x, rp.y, r.twist.twist.linear.x,
                         gap, gap - target, min(clear) if clear else float('nan')])
            if walk_start is None and speed > .1:
                walk_start = now
            if walk_start is not None and speed < .05:
                still_since = still_since or now
                if now - still_since > args.stop_after:
                    finished = True
                    break
            else:
                still_since = None
    finally:
        try:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=15)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        log.close()
        node.destroy_node()
        rclpy.shutdown()
    header = ['sim_time', 'person_x', 'person_y', 'person_speed', 'robot_x', 'robot_y',
              'robot_speed', 'gap', 'gap_error', 'min_pedestrian_clearance']
    with (out / 'runs' / f'{tag}.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
    result = {'run': index, 'target_gap': target, 'finished': finished, 'samples': len(rows)}
    if rows and walk_start is not None:
        a = np.array(rows)
        after = a[a[:, 0] >= walk_start]
        settled = np.flatnonzero(np.abs(after[:, 8]) < args.settle)
        if settled.size:
            m = after[settled[0]:]
            m = m[m[:, 0] <= (still_since or m[-1, 0])]  # drop the final standing period
            e = m[:, 8]
            result.update(
                t_start=float(m[0, 0] - walk_start), duration=float(m[-1, 0] - m[0, 0]),
                rmse=float(np.sqrt(np.mean(e ** 2))), mean_error=float(np.mean(e)),
                max_abs_error=float(np.max(np.abs(e))),
                within_tolerance=bool(np.all(np.abs(e) <= args.tolerance)),
                min_pedestrian_clearance=float(np.nanmin(a[:, 9])) if np.isfinite(a[:, 9]).any() else None)
    result['passed'] = bool(finished and result.get('within_tolerance', False))
    return result, rows, walk_start


results, traces = [], {g: [] for g in args.gaps}
for i, g in enumerate(order, 1):
    print(f'[{i}/{len(order)}] gap {g:.1f} m ...', flush=True)
    res, rows, walk_start = one_run(i, g)
    results.append(res)
    if rows and walk_start is not None:
        a = np.array(rows)
        traces[g].append((a[:, 0] - walk_start, a[:, 8]))
    print('   ', json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in res.items()}), flush=True)
    time.sleep(3)

summary = {'world': args.world, 'v_max': args.v_max, 'reps': args.reps, 'order': order,
           'tolerance_m': args.tolerance, 'conditions': {}}
for g in args.gaps:
    rs = [r for r in results if r['target_gap'] == g and 'rmse' in r]
    if not rs:
        continue
    rm = np.array([r['rmse'] for r in rs])
    clear = [r['min_pedestrian_clearance'] for r in rs if r.get('min_pedestrian_clearance') is not None]
    summary['conditions'][f'{g:.1f}'] = {
        'runs': len(rs), 'passed': sum(r['passed'] for r in rs),
        'rmse_mean': float(rm.mean()), 'rmse_sd': float(rm.std(ddof=1)) if len(rm) > 1 else 0.0,
        'rmse_min': float(rm.min()), 'rmse_max': float(rm.max()),
        'mean_error': float(np.mean([r['mean_error'] for r in rs])),
        'max_abs_error': float(max(r['max_abs_error'] for r in rs)),
        'min_pedestrian_clearance': float(min(clear)) if clear else None}
(out / 'summary.json').write_text(json.dumps({'summary': summary, 'runs': results}, indent=2) + '\n')
with (out / 'summary.csv').open('w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['target_gap', 'runs', 'passed', 'rmse_mean_cm', 'rmse_sd_cm', 'mean_error_cm',
                'max_abs_error_cm', 'min_pedestrian_clearance_m'])
    for g, c in summary['conditions'].items():
        w.writerow([g, c['runs'], c['passed'], round(100 * c['rmse_mean'], 2), round(100 * c['rmse_sd'], 2),
                    round(100 * c['mean_error'], 2), round(100 * c['max_abs_error'], 2),
                    None if c['min_pedestrian_clearance'] is None else round(c['min_pedestrian_clearance'], 3)])

try:  # Error-over-time plot: mean across runs and min-max band, per distance.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(len(args.gaps), 1, figsize=(9, 2.4 * len(args.gaps)), sharex=True)
    axes = np.atleast_1d(axes)
    for ax, g in zip(axes, args.gaps):
        if not traces[g]:
            continue
        end = min(t[-1] for t, _ in traces[g])
        grid = np.arange(0, end, .1)
        E = np.array([np.interp(grid, t, e) for t, e in traces[g]]) * 100
        ax.fill_between(grid, E.min(0), E.max(0), alpha=.3, lw=0)
        ax.plot(grid, E.mean(0), lw=1.2)
        for y in (-100 * args.tolerance, 100 * args.tolerance):
            ax.axhline(y, ls='--', lw=.8, color='grey')
        ax.axhline(0, lw=.5, color='black')
        ax.set_ylabel(f'{g:.1f} m\nerror (cm)')
        ax.set_ylim(-12, 12)
    axes[-1].set_xlabel('time since the person started walking (s)')
    fig.suptitle(f'Gap error over {args.reps} runs per distance (mean, min-max band)')
    fig.tight_layout()
    fig.savefig(out / 'gap_error_runs.png', dpi=150)
except Exception as exc:  # plotting is optional
    print('plot skipped:', exc)

print(json.dumps(summary, indent=2))
raise SystemExit(0 if all(r['passed'] for r in results) else 1)

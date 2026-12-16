#!/usr/bin/env python3
"""Audit of every run's bag for problems the metrics do not show (doc/input4.md).

Per run, from the bag (rosbag2 + rclpy deserialization inside the iwalk_dwal image, the same
reader evaluation.py uses) and from file times:
  humans    /human_states: number of agents in every message (do humans vanish/appear?),
            the agent names, gaps in the stream, and FREEZES = intervals in which every agent
            that moves in this run keeps exactly the same position between messages
            (the HuNav plugin did not update them, e.g. a failed compute_agents call).
            Positions of every agent at the start of the evaluation window (window_start_sim_s
            of analysis_v3/metrics.json): check_run_validity.py compares them per agent
            between the methods of a group (exact, instead of the nearest-human proxy).
  timing    real-time factor RTF = simulated span of the bag / wall time between
            recorder_command.json and recording_result.json (recorder start/stop included,
            so slightly low), and the rate, in SIMULATED time, of /dwal_planner/sampled_paths
            and /dwal_planner/clusters_far in the evaluation window. The DWAL generator's main
            loop is an rclcpp::Rate (wall clock in Humble), so if RTF differs between the runs
            of a pair, so does the number of planning cycles per simulated second.
  logs      from the run's own sim log (only if the rec log of its tag recorded this run):
            lines with compute_agents, 'Failed to call service', [ERROR] per node.

Writes rosbags/results/audit/runs/<run>.json (one per run, kept: a second call only audits
new runs; --force redoes all) and rosbags/results/audit/audit_runs.csv.

  python3 ~/crowd_aware_ws/scripts/audit_runs.py              # every run of every step manifest
  python3 ~/crowd_aware_ws/scripts/audit_runs.py compare tune  # some steps
Then: python3 ~/crowd_aware_ws/scripts/check_run_validity.py  (reads the audit files)
"""
import argparse
import csv
import json
import math
import os
import re
import sqlite3
import subprocess
import sys
from collections import Counter
from pathlib import Path

CONTAINER_PACKAGE = '/opt/dwal_ws/src/crowd_aware_simulation'
FREEZE_FLAG_S = 0.5      # a freeze this long is flagged (normal: <= 0.1 s, one repeated message)
GAP_FLAG_S = 0.5         # a gap in /human_states this long is flagged (20 Hz stream)
MOVING_PATH_M = 0.5      # an agent "moves in this run" if its path is longer than this


# ----------------------------------------------------------------- pure analysis (testable)
def analyse_humans(messages, start=None):
    """messages: [(t_sim, [(name, x, y), ...])] in time order."""
    out = {'messages': len(messages)}
    if not messages:
        out.update(count_min=0, count_max=0, names=[], max_gap_s=None)
        return out
    counts = [len(a) for _, a in messages]
    out['count_min'], out['count_max'] = min(counts), max(counts)
    changes = [(round(t, 2), len(a)) for (t0, a0), (t, a) in zip(messages, messages[1:]) if len(a) != len(a0)]
    out['count_changes'] = changes[:20]
    out['n_count_changes'] = len(changes)
    names = [tuple(sorted(n for n, _, _ in a)) for _, a in messages]
    out['names'] = sorted({n for ns in names for n in ns})
    out['names_constant'] = len(set(names)) == 1
    times = [t for t, _ in messages]
    gaps = [b - a for a, b in zip(times, times[1:])]
    out['max_gap_s'] = max(gaps) if gaps else 0.0
    out['gaps_over_flag'] = [(round(times[i], 2), round(g, 2)) for i, g in enumerate(gaps) if g > GAP_FLAG_S][:20]
    out['first_t'], out['last_t'] = times[0], times[-1]
    out['rate_hz'] = (len(times) - 1) / (times[-1] - times[0]) if times[-1] > times[0] else None
    # per-agent path length
    path, last = Counter(), {}
    for _, agents in messages:
        for n, x, y in agents:
            if n in last:
                path[n] += math.hypot(x - last[n][0], y - last[n][1])
            last[n] = (x, y)
    moving = sorted(n for n in out['names'] if path[n] > MOVING_PATH_M)
    out['agent_path_m'] = {n: round(path[n], 2) for n in out['names']}
    out['moving_agents'] = moving
    # freezes: every moving agent present in both messages at exactly the same position
    longest = total = 0.0
    episodes, current, begin = [], 0.0, None
    for (t0, a0), (t1, a1) in zip(messages, messages[1:]):
        p0 = {n: (x, y) for n, x, y in a0}
        p1 = {n: (x, y) for n, x, y in a1}
        frozen = bool(moving) and all(n in p0 and n in p1 and p0[n] == p1[n] for n in moving)
        if frozen:
            if current == 0.0:
                begin = t0
            current += t1 - t0
        elif current:
            episodes.append((round(begin, 2), round(current, 2)))
            current = 0.0
    if current:
        episodes.append((round(begin, 2), round(current, 2)))
    for _, d in episodes:
        longest, total = max(longest, d), total + d
    out['freeze_longest_s'] = round(longest, 3)
    out['freeze_total_s'] = round(total, 3)
    out['freezes_over_flag'] = [e for e in episodes if e[1] >= FREEZE_FLAG_S][:20]
    # positions at the start of the evaluation window
    if start is not None:
        before = [(t, a) for t, a in messages if t <= start + 1e-6]
        if before and start - before[-1][0] <= 0.25:
            out['start_t'] = before[-1][0]
            out['positions_at_start'] = {n: [round(x, 4), round(y, 4)] for n, x, y in before[-1][1]}
        else:
            out['positions_at_start'] = None
    return out


def topic_times(db3, names):
    """{topic: sorted simulated receive times [s]} straight from the SQLite file (no decoding)."""
    out = {}
    with sqlite3.connect(Path(db3).resolve().as_uri() + '?mode=ro', uri=True) as db:
        ids = {name: i for i, name in db.execute('SELECT id,name FROM topics')}
        for name in names:
            if name in ids:
                out[name] = [t * 1e-9 for (t,) in db.execute(
                    'SELECT timestamp FROM messages WHERE topic_id=? ORDER BY timestamp', (ids[name],))]
        out['_span'] = [v * 1e-9 if v is not None else None for v in
                        db.execute('SELECT min(timestamp),max(timestamp) FROM messages').fetchone()]
    return out


def rate_in(times, start, duration):
    if start is None or not duration:
        return None
    n = sum(1 for t in times if start <= t < start + duration)
    return n / duration


# ----------------------------------------------------------------- inside the image
def audit_run(run_dir):
    sys.path.insert(0, f'{CONTAINER_PACKAGE}/scripts')
    from dwal_bag import events, locate
    run_dir = Path(run_dir)
    bag, cfg = locate(run_dir)
    topics = cfg.get('topics', {})
    human = topics.get('human_states', '/human_states')
    sampled = topics.get('sampled_paths', '/dwal_planner/sampled_paths')
    clusters = topics.get('clusters_far', '/dwal_planner/clusters_far')
    try:
        metrics = json.loads((run_dir / 'analysis_v3' / 'metrics.json').read_text())
    except (OSError, ValueError):
        metrics = {}
    start, duration = metrics.get('window_start_sim_s'), metrics.get('duration_observed_s')
    messages = []
    for t, _, msg in events(run_dir, {human}):
        messages.append((t, [(a.name, float(a.position.position.x), float(a.position.position.y))
                             for a in msg.agents]))
    result = {'run': run_dir.name, 'window_start_sim_s': start, 'window_duration_s': duration,
              'humans': analyse_humans(messages, start)}
    db3 = sorted(bag.glob('*.db3'))
    if db3:
        times = topic_times(db3[0], [sampled, clusters])
        span = times.pop('_span')
        result['bag_sim_span_s'] = (span[1] - span[0]) if None not in span else None
        result['bag_sim_start_s'], result['bag_sim_end_s'] = span
        result['sampled_paths_hz_window'] = rate_in(times.get(sampled, []), start, duration)
        result['clusters_far_hz_window'] = rate_in(times.get(clusters, []), start, duration)
    try:
        wall = (run_dir / 'recording_result.json').stat().st_mtime - (run_dir / 'recorder_command.json').stat().st_mtime
        result['wall_span_s'] = wall
        result['rtf'] = result['bag_sim_span_s'] / wall if wall > 0 and result.get('bag_sim_span_s') else None
    except (OSError, KeyError):
        result['wall_span_s'] = result['rtf'] = None
    return result


def inside(todo, out_dir):
    out_dir = Path(out_dir) / 'runs'
    out_dir.mkdir(parents=True, exist_ok=True)
    for line in Path(todo).read_text().splitlines():
        run = line.strip()
        if not run:
            continue
        try:
            result = audit_run(Path('/rosbags') / run)
        except Exception as error:  # one broken run must not stop the audit
            result = {'run': run, 'error': f'{type(error).__name__}: {error}'}
        tmp = out_dir / f'{run}.json.tmp'
        tmp.write_text(json.dumps(result, indent=1))
        tmp.replace(out_dir / f'{run}.json')
        print(run, 'error' if 'error' in result else 'ok', flush=True)


# ----------------------------------------------------------------- host side
RECORDING = re.compile(r'Recording /rosbags/(\S+?);')


def own_sim_logs(logs):
    index = {}
    for rec in logs.glob('rec_*.log'):
        try:
            for run in RECORDING.findall(rec.read_text(errors='replace')):
                sim = rec.with_name('sim_' + rec.name[4:])
                if sim.is_file():
                    index[run] = sim
        except OSError:
            pass
    return index


def log_summary(sim):
    text = sim.read_text(errors='replace')
    errors = Counter(m.group(1) for m in re.finditer(r'\[ERROR\] \[[\d.]+\] \[([^\]]+)\]', text))
    return {'log': sim.name,
            'compute_agents_lines': sum('compute_agents' in l for l in text.splitlines()),
            'failed_service_lines': text.count('Failed to call service'),
            'errors_by_node': dict(errors.most_common(10))}


def main():
    ws = Path.home() / 'crowd_aware_ws'
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('steps', nargs='*')
    ap.add_argument('--root', type=Path, default=ws / 'rosbags')
    ap.add_argument('--image', default='iwalk_dwal:latest')
    ap.add_argument('--force', action='store_true', help='audit again runs that already have a result')
    ap.add_argument('--inside', metavar='TODO', help=argparse.SUPPRESS)
    ap.add_argument('--out', default='/out', help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.inside:
        inside(a.inside, a.out)
        return
    steps_dir = a.root / 'results' / 'steps'
    names = a.steps or sorted(p.stem for p in steps_dir.glob('*.txt'))
    runs = []
    for step in names:
        for f in (steps_dir / f'{step}.txt', steps_dir / f'{step}_rerun.txt'):
            if f.is_file():
                runs += [(step, x.strip()) for x in f.read_text().splitlines() if x.strip()]
    audit = a.root / 'results' / 'audit'
    (audit / 'runs').mkdir(parents=True, exist_ok=True)
    unique = list(dict.fromkeys(r for _, r in runs))
    todo = [r for r in unique if a.force or not (audit / 'runs' / f'{r}.json').is_file()]
    todo = [r for r in todo if (a.root / r / 'bag').is_dir()]
    print(f'{len(unique)} runs, {len(todo)} to audit (about 2-5 s each)', flush=True)
    if todo:
        (audit / 'todo.txt').write_text('\n'.join(todo) + '\n')
        scripts = ws / 'scripts'
        package = ws / 'src' / 'crowd_aware_simulation' / 'scripts'
        cmd = ['docker', 'run', '--rm', '-v', f'{a.root}:/rosbags:ro', '-v', f'{audit}:/out',
               '-v', f'{scripts / "audit_runs.py"}:/audit/audit_runs.py:ro',
               '-v', f'{package}:{CONTAINER_PACKAGE}/scripts:ro', a.image,
               'bash', '/dwal_entrypoint.sh', 'bash', '-c',
               f'python3 /audit/audit_runs.py --inside /out/todo.txt --out /out; '
               f'chown -R {os.getuid()}:{os.getgid()} /out']
        subprocess.run(cmd, check=False)
    logs = own_sim_logs(a.root / 'results' / 'experiment_logs')
    rows = []
    for step, run in runs:
        f = audit / 'runs' / f'{run}.json'
        if not f.is_file():
            rows.append({'step': step, 'run': run, 'error': 'not audited (no bag?)'})
            continue
        x = json.loads(f.read_text())
        if run in logs and 'log' not in x:
            x.update(log_summary(logs[run]))
            f.write_text(json.dumps(x, indent=1))
        h = x.get('humans', {})
        rows.append({'step': step, 'run': run, 'error': x.get('error', ''),
                     'count_min': h.get('count_min'), 'count_max': h.get('count_max'),
                     'names_constant': h.get('names_constant'), 'max_gap_s': h.get('max_gap_s'),
                     'freeze_longest_s': h.get('freeze_longest_s'), 'freeze_total_s': h.get('freeze_total_s'),
                     'moving_agents': len(h.get('moving_agents', []) or []),
                     'positions_at_start': 'yes' if h.get('positions_at_start') else 'no',
                     'rtf': x.get('rtf'), 'sampled_paths_hz': x.get('sampled_paths_hz_window'),
                     'clusters_far_hz': x.get('clusters_far_hz_window'),
                     'compute_agents_lines': x.get('compute_agents_lines'),
                     'failed_service_lines': x.get('failed_service_lines'),
                     'errors_by_node': json.dumps(x.get('errors_by_node')) if 'errors_by_node' in x else ''})
    with (audit / 'audit_runs.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]) if rows else ['run'])
        w.writeheader()
        w.writerows(rows)
    # summary per step
    for step in names:
        r = [x for x in rows if x['step'] == step]
        if not r:
            continue
        ok = [x for x in r if not x['error']]
        def count(pred):
            return sum(1 for x in ok if pred(x))
        rtf = sorted(x['rtf'] for x in ok if x['rtf'])
        hz = sorted(x['sampled_paths_hz'] for x in ok if x['sampled_paths_hz'])
        print(f'\n== {step}: {len(r)} runs, {len(r) - len(ok)} not audited/error')
        print(f'   no humans (count_max 0)            {count(lambda x: x["count_max"] == 0)}')
        print(f'   humans vanish/appear (count varies) {count(lambda x: x["count_min"] != x["count_max"])}')
        print(f'   agent names change                  {count(lambda x: x["names_constant"] is False)}')
        print(f'   gap in /human_states > {GAP_FLAG_S} s        {count(lambda x: (x["max_gap_s"] or 0) > GAP_FLAG_S)}')
        print(f'   freeze >= {FREEZE_FLAG_S} s (all moving agents) {count(lambda x: (x["freeze_longest_s"] or 0) >= FREEZE_FLAG_S)}')
        print(f'   compute_agents lines in own log     {count(lambda x: (x["compute_agents_lines"] or 0) > 0)}'
              f' (runs with own log: {count(lambda x: x["compute_agents_lines"] is not None)})')
        if rtf:
            print(f'   RTF min / median / max              {rtf[0]:.3f} / {rtf[len(rtf)//2]:.3f} / {rtf[-1]:.3f}')
        if hz:
            print(f'   sampled_paths [Hz, sim] min/med/max {hz[0]:.2f} / {hz[len(hz)//2]:.2f} / {hz[-1]:.2f}')
    print(f'\n-> {audit}/audit_runs.csv, {audit}/runs/<run>.json')


if __name__ == '__main__':
    main()

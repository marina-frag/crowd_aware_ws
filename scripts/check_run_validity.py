#!/usr/bin/env python3
"""Which runs (and which pairs/groups) are valid, and which must be run again.

Reads only what is on disk, no ROS:
  rosbags/<run>/analysis_v3/additional_timeline.csv   (bag-derived, written by evaluation.py)
  rosbags/<run>/analysis_v3/metrics.json               (complete_window, new validity fields)
  rosbags/<run>/*_parameters.yaml                      (ros2 param dump of the running nodes)
  rosbags/results/experiment_logs/{rec,sim}_<tag>.log  (only when the rec log names this run)
  rosbags/results/steps/<step>.txt                     (the runs of each protocol step)

A RUN is invalid if
  no_humans          the bag has no HuNav agent in the evaluation window (the plugin's
                     get_agents call failed; every scenario has at least one human)
  incomplete_window  the evaluation window is shorter than requested (metrics.json)
  not_evaluated      no analysis_v3 (run metrics_summary.py --evaluate first)
  get_agents_failed / agents_received_X_of_N   from its own sim log (when the log is its own)
  reference_late     new runs only: reference did not start at autonomous_start_sim_s
A GROUP (the same condition and seed, one run per method/value) is invalid if
  a run in it is invalid, or a method is missing, or
  humans_misaligned  the runs started at different simulator times (spread > --start-tol) AND
                     the nearest-human distance at the reference start differs by more than
                     --human-tol between them, i.e. the humans were at different places when
                     the robot started. Static humans give the same distance whatever the
                     start, so those groups stay valid.
Parameter dumps that are not YAML parameters are warnings only: the dump verifies that a node
loaded its parameters; offline metrics use the requested run/*.yaml, so the run is unchanged.

Writes rosbags/results/validity/<step>_runs.csv, <step>_groups.csv, <step>_valid.txt (manifest
for metrics_summary.py --step <step>_valid: newest valid run of each method in valid groups)
and <step>_rerun.txt (groups to run again, with the run_experiments.sh command).

  python3 ~/crowd_aware_ws/scripts/check_run_validity.py              # all steps
  python3 ~/crowd_aware_ws/scripts/check_run_validity.py compare tune  # some steps
"""
import argparse
import csv
import json
import math
import re
from collections import defaultdict
from pathlib import Path

NAME = re.compile(r'^(?P<scenario>.+?)_(?P<density>sparse|medium|dense)_(?P<path>.+?)_'
                  r'(?P<method>fixed|dynamic_no_split\S*?|dynamic_split\S*?)_(?P<sem>off|on)_'
                  r'seed(?P<seed>\d+)_(?P<stamp>\d{8}T\d+Z)$')
RECORDING = re.compile(r'Recording /rosbags/(\S+?);')
AUDIT_GAP_S = 0.5     # /human_states gap (20 Hz stream) that invalidates a run
AUDIT_FREEZE_S = 0.5  # all moving humans motionless this long = HuNav did not update them


def parse(run):
    m = NAME.match(run)
    return m.groupdict() if m else None


def timeline(run_dir):
    path = run_dir / 'analysis_v3' / 'additional_timeline.csv'
    if not path.is_file():
        return None
    rows = list(csv.DictReader(path.open()))
    if not rows:
        return {'start': None, 'humans': False, 'human0': None}
    distances = [r['human_center_distance_m'] for r in rows]
    first = next((float(d) for d in distances[:20] if d), None)  # first ~2 s
    return {'start': float(rows[0]['time_s']), 'humans': any(distances), 'human0': first}


def metrics(run_dir):
    try:
        return json.loads((run_dir / 'analysis_v3' / 'metrics.json').read_text())
    except (OSError, ValueError):
        return None


def param_dumps(run_dir):
    bad = []
    files = sorted(run_dir.glob('*_parameters.yaml'))
    for f in files:
        try:
            text = f.read_text(errors='replace')
        except OSError as error:
            bad.append(f'{f.name}: {error}')
            continue
        if 'ros__parameters' not in text:
            bad.append(f'{f.name}: {text.strip()[:60]}')
    return len(files), bad


def log_index(logs):
    """run name -> its sim log, only if the rec log of that tag recorded this run (logs are
    overwritten when a tag runs again, e.g. jump and tune share tags)."""
    index = {}
    for rec in logs.glob('rec_*.log'):
        try:
            text = rec.read_text(errors='replace')
        except OSError:
            continue
        for run in RECORDING.findall(text):
            sim = rec.with_name('sim_' + rec.name[4:])
            if sim.is_file():
                index[run] = sim
    return index


def log_reasons(sim):
    text = sim.read_text(errors='replace')
    reasons = []
    if 'Failed to call service get_agents' in text:
        reasons.append('get_agents_failed')
    sent = re.search(r'Sending (\d+) agents to agent_manager', text)
    received = re.search(r'hunav_agent_manager\]: Agents received: (\d+)', text)
    if sent and (not received or received.group(1) != sent.group(1)):
        reasons.append(f'agents_received_{received.group(1) if received else "none"}_of_{sent.group(1)}')
    late = re.search(r'Reference start: sim t=[\d.]+ s \(target [\d.]+ s, late ([\d.]+) s\)', text)
    return reasons, (float(late.group(1)) if late else None)


def check_run(root, run, logs, timeline_only=False):
    d = root / run
    info = {'run': run, 'reasons': [], 'warnings': [], 'start': None, 'human0': None, 'humans': None}
    if not d.is_dir():
        info['reasons'].append('missing_directory')
        return info
    t, m = timeline(d), metrics(d)
    if t is None or (m is None and not timeline_only):
        info['reasons'].append('not_evaluated')
    if t is not None:
        info.update(start=t['start'], human0=t['human0'], humans=t['humans'])
        if not t['humans']:
            info['reasons'].append('no_humans')
    if m is not None:
        if m.get('complete_window') is False:
            info['reasons'].append(f"incomplete_window_{m.get('duration_observed_s', 0):.1f}s")
        if m.get('reference_start_valid') is False:
            info['reasons'].append(f"reference_late_{m.get('reference_start_offset_s', 0):.2f}s")
        if 'human_agents_observed' in m and not m['human_agents_observed'] and 'no_humans' not in info['reasons']:
            info['reasons'].append('no_humans')
    if run in logs:
        reasons, late = log_reasons(logs[run])
        info['reasons'] += [r for r in reasons if r not in info['reasons']]
        info['log'] = logs[run].name
    else:
        info['log'] = ''
    n, bad = param_dumps(d)
    if n == 0:
        info['warnings'].append('no_parameter_dumps')
    info['warnings'] += bad
    # bag audit (scripts/audit_runs.py): humans in every message, freezes, gaps, start positions
    info['positions'] = info['rtf'] = info['plan_hz'] = None
    audit_file = root / 'results' / 'audit' / 'runs' / f'{run}.json'
    if audit_file.is_file():
        a = json.loads(audit_file.read_text())
        if 'error' in a:
            info['reasons'].append('audit_error')
        else:
            h = a.get('humans', {})
            if h.get('count_max') == 0 and 'no_humans' not in info['reasons']:
                info['reasons'].append('no_humans')
            elif h.get('count_min') != h.get('count_max'):
                info['reasons'].append(f"humans_vanish_{h.get('count_min')}_to_{h.get('count_max')}")
            if h.get('names_constant') is False:
                info['reasons'].append('humans_names_change')
            if (h.get('max_gap_s') or 0) > AUDIT_GAP_S:
                info['reasons'].append(f"humans_gap_{h['max_gap_s']:.1f}s")
            if (h.get('freeze_longest_s') or 0) >= AUDIT_FREEZE_S:
                info['reasons'].append(f"humans_freeze_{h['freeze_longest_s']:.1f}s")
            info['positions'] = h.get('positions_at_start')
            info['rtf'], info['plan_hz'] = a.get('rtf'), a.get('sampled_paths_hz_window')
    else:
        info['warnings'].append('not_audited')
    return info


def condition_arg(p):
    return f"{p['scenario']}:{p['density']}:{p['path']}"


def rerun_command(step, p, methods):
    seed = p['seed']
    if step.startswith('tune'):
        return f'TUNE_CONDITIONS="{condition_arg(p)}" STEP_NAME={step}_rerun bash scripts/run_experiments.sh tune {seed}'
    if step.startswith('jump'):
        return (f'SCENARIOS={p["scenario"]} DENSITIES={p["density"]} PATHS={p["path"]} '
                f'STEP_NAME={step}_rerun bash scripts/run_experiments.sh jump {seed}')
    cond = f"{p['scenario']}:{p['path']}"
    env, names = {}, []
    for m in methods:  # run-name method -> run_experiments.sh METHODS entry (+ its variable)
        x = re.match(r'dynamic_split_(tracking|upstream)(?:_j([\d.]+)|_cp([\d.]+)|_db([\d.]+))?$', m)
        if m == 'fixed':
            names.append('fixed')
        elif x and x.group(3):
            names.append('changepoint'); env['BETA'] = x.group(3)
        elif x and x.group(4):
            names.append('dbscan'); env['EPS'] = x.group(4)
        elif x:
            names.append(x.group(1))
            if x.group(2):
                env['JUMP'] = x.group(2)
        else:
            names.append(f'<{m}?>')
    env.setdefault('JUMP', '0.3')  # required by compare; unused by fixed/dbscan/changepoint
    variables = ' '.join(f'{k}={v}' for k, v in sorted(env.items()))
    return (f'CONDITIONS="{cond}" METHODS="{" ".join(names)}" {variables} STEP_NAME={step}_rerun '
            f'bash scripts/run_experiments.sh compare {seed}')


def check_step(root, step, manifest_files, logs, start_tol, human_tol, out, timeline_only=False,
               label=None, method_filter=None, rate_tol=0.03):
    label = label or step
    runs = []
    for f in manifest_files:
        runs += [x.strip() for x in f.read_text().splitlines() if x.strip()]
    runs = list(dict.fromkeys(runs))
    if method_filter:
        runs = [r for r in runs if parse(r) is None or re.search(method_filter, parse(r)['method'])]
    results = {r: check_run(root, r, logs, timeline_only) for r in runs}
    groups = defaultdict(lambda: defaultdict(list))  # (cond, seed) -> method -> [runs]
    unparsed = []
    for r in runs:
        p = parse(r)
        if p is None:
            unparsed.append(r)
            continue
        if method_filter and not re.search(method_filter, p['method']):
            continue
        groups[(p['scenario'], p['density'], p['path'], p['seed'])][p['method']].append(r)
    all_methods = sorted({m for g in groups.values() for m in g})
    group_rows, valid_manifest, rerun = [], [], []
    for key in sorted(groups, key=lambda k: (k[0], k[1], k[2], int(k[3]))):
        g = groups[key]
        reasons = []
        chosen = {}
        for method in all_methods:
            candidates = sorted(g.get(method, []), key=lambda r: parse(r)['stamp'])
            valid = [r for r in candidates if not results[r]['reasons']]
            if not candidates:
                reasons.append(f'missing_{method}')
            elif not valid:
                reasons.append(f'{method}:' + '+'.join(results[candidates[-1]]['reasons']))
            else:
                chosen[method] = valid[-1]  # newest valid run of this method
        starts = [results[r]['start'] for r in chosen.values() if results[r]['start'] is not None]
        humans = [results[r]['human0'] for r in chosen.values() if results[r]['human0'] is not None]
        spread = max(starts) - min(starts) if len(starts) > 1 else 0.0
        hspread = max(humans) - min(humans) if len(humans) > 1 else 0.0
        positions = [results[r]['positions'] for r in chosen.values()]
        exact = None  # largest distance of the same agent at the window start between methods
        if len(chosen) == len(all_methods) and len(chosen) > 1 and all(positions):
            if len({tuple(sorted(x)) for x in positions}) > 1:
                reasons.append('humans_differ_between_methods')
            else:
                exact = max(math.hypot(a[n][0] - b[n][0], a[n][1] - b[n][1])
                            for a in positions for b in positions for n in a)
                if exact > human_tol:
                    reasons.append(f'humans_misaligned_{exact:.2f}m_start_spread_{spread:.1f}s')
        elif len(chosen) == len(all_methods) and spread > start_tol and (len(humans) < len(chosen) or hspread > human_tol):
            # no audit: nearest-human distance at the start as a proxy
            reasons.append(f'humans_misaligned_start_spread_{spread:.1f}s_human_spread_{hspread:.2f}m')
        rates = [results[r]['plan_hz'] for r in chosen.values() if results[r]['plan_hz']]
        rate_spread = (max(rates) - min(rates)) / min(rates) if len(rates) > 1 else None
        if rate_spread is not None and rate_spread > rate_tol:
            reasons.append(f'planning_rate_mismatch_{100 * rate_spread:.1f}pct')
        rtfs = [results[r]['rtf'] for r in chosen.values() if results[r]['rtf']]
        p = parse(next(iter(next(iter(g.values())))))
        group_rows.append({'scenario': key[0], 'density': key[1], 'path': key[2], 'seed': key[3],
                           'valid': not reasons, 'start_spread_s': round(spread, 2),
                           'human_spread_m': round(hspread, 2),
                           'human_position_spread_m': None if exact is None else round(exact, 3),
                           'planning_rate_spread_pct': None if rate_spread is None else round(100 * rate_spread, 2),
                           'rtf_min': round(min(rtfs), 3) if rtfs else None, 'rtf_max': round(max(rtfs), 3) if rtfs else None,
                           'reasons': '; '.join(reasons),
                           'runs': ' '.join(chosen.get(m, '-') for m in all_methods)})
        if reasons:
            rerun.append(f"# {key[0]} {key[1]} {key[2]} seed {key[3]}: {'; '.join(reasons)}\n"
                         + rerun_command(step, p, all_methods))
        else:
            valid_manifest += [chosen[m] for m in all_methods]
    out.mkdir(parents=True, exist_ok=True)
    with (out / f'{label}_runs.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['run', 'valid', 'reasons', 'warnings', 'reference_start_sim_s', 'human_distance_at_start_m', 'own_sim_log'])
        for r in runs:
            x = results[r]
            w.writerow([r, not x['reasons'], '+'.join(x['reasons']), ' | '.join(x['warnings']),
                        x['start'], x['human0'], x.get('log', '')])
    with (out / f'{label}_groups.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(group_rows[0]) if group_rows else ['scenario'])
        w.writeheader()
        w.writerows(group_rows)
    (out / f'{label}_valid.txt').write_text(''.join(r + '\n' for r in valid_manifest))
    (out / f'{label}_rerun.txt').write_text('\n'.join(rerun) + ('\n' if rerun else ''))
    # summary
    reason_count = defaultdict(int)
    for x in results.values():
        for r in x['reasons']:
            reason_count[re.sub(r'_[\d._to]+(s|m|pct)?$', '', r)] += 1
    param_warn = lambda x: [w_ for w_ in x['warnings'] if w_ != 'not_audited']
    warn = sum(bool(param_warn(x)) for x in results.values())
    warn_kinds = defaultdict(int)
    for x in results.values():
        for w_ in param_warn(x):
            warn_kinds[w_.split(':')[0]] += 1
    n_invalid = sum(bool(x['reasons']) for x in results.values())
    n_bad_groups = sum(not g['valid'] for g in group_rows)
    print(f'\n== {label}: {len(runs)} runs, {n_invalid} invalid; {len(group_rows)} groups '
          f'({" vs ".join(all_methods)}), {n_bad_groups} invalid')
    for k, v in sorted(reason_count.items(), key=lambda kv: -kv[1]):
        print(f'   run  {k:28s} {v}')
    for kind in ('humans_misaligned', 'humans_differ', 'planning_rate_mismatch'):
        print(f'   group {kind:28s} {sum(kind in g["reasons"] for g in group_rows)}')
    print(f'   runs not audited (audit_runs.py)  {sum("not_audited" in x["warnings"] for x in results.values())}')
    print(f'   runs with parameter-dump warnings {warn}  ' + ', '.join(f'{k}: {v}' for k, v in sorted(warn_kinds.items())))
    if len(all_methods) == 1:
        print(f'   only one method in {label}: pair it with its partner step, e.g. "{step}+compare --methods ..."')
    if unparsed:
        print(f'   unparsed run names (not grouped): {len(unparsed)}')
    print(f'   -> {out}/{label}_groups.csv, {label}_rerun.txt, {label}_valid.txt')


def main():
    ws = Path.home() / 'crowd_aware_ws'
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('steps', nargs='*', help='step manifests (default: every rosbags/results/steps/*.txt)')
    ap.add_argument('--root', type=Path, default=ws / 'rosbags')
    ap.add_argument('--start-tol', type=float, default=0.5, help='allowed reference start spread in a group [s]')
    ap.add_argument('--human-tol', type=float, default=0.05, help='allowed nearest-human distance spread at start [m]')
    ap.add_argument('--timeline-only', action='store_true',
                    help='do not require metrics.json (partial copies); complete_window is then not checked')
    ap.add_argument('--out', type=Path, help='output directory (default rosbags/results/validity)')
    ap.add_argument('--rate-tol', type=float, default=0.03,
                    help='allowed relative spread of DWAL planning cycles per simulated second in a group')
    ap.add_argument('--methods', help='regex: group only the methods that match (e.g. "db0.15|tracking_j0.3")')
    a = ap.parse_args()
    steps_dir = a.root / 'results' / 'steps'
    names = a.steps or sorted(p.stem for p in steps_dir.glob('*.txt')
                              if not p.stem.endswith(('_valid', '_rerun')))
    logs = log_index(a.root / 'results' / 'experiment_logs')
    out = a.out or a.root / 'results' / 'validity'
    for spec in names:
        parts = spec.split('+')  # 'compare_db+compare': one grouping over both manifests
        files = []
        for part in parts:
            files.append(steps_dir / f'{part}.txt')
            rerun = steps_dir / f'{part}_rerun.txt'
            if rerun.is_file():
                files.append(rerun)  # reruns join their step; the newest valid run of a method wins
        missing = [f for f in files if not f.is_file()]
        if missing:
            print(f'no manifest {missing[0]}')
            continue
        check_step(a.root, parts[0], files, logs, a.start_tol, a.human_tol, out, a.timeline_only,
                   label=spec.replace('+', '__'), method_filter=a.methods, rate_tol=a.rate_tol)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Readable summary of run metrics (crowd_aware_ws simulation and scand_ws runs).

Runs on the host with plain python3 (no ROS, no build). A run is a directory with
evaluation.json and bag/; its metrics are in analysis_v3/metrics.json, written by
crowd_aware evaluation.py. With --evaluate, missing or outdated metrics are computed
in the iwalk_dwal image using the host's evaluation code (src/.../scripts and config/
are mounted), so changes to evaluation.py or to this script need no build.

Usage:
  # Summary of all runs in crowd_aware_ws/rosbags
  python3 ~/crowd_aware_ws/scripts/metrics_summary.py
  # Also scand_ws runs; compute metrics that are missing/outdated first
  python3 ~/crowd_aware_ws/scripts/metrics_summary.py ~/crowd_aware_ws/rosbags ~/scand_ws/results --evaluate
  # Recompute everything (e.g. after changing evaluation.py) and save the tables
  python3 ~/crowd_aware_ws/scripts/metrics_summary.py --evaluate --force --markdown summary.md --csv summary.csv
  # Only the runs of one protocol step (listed by run_experiments.sh in rosbags/results/steps/)
  python3 ~/crowd_aware_ws/scripts/metrics_summary.py --step jump --evaluate --markdown summary_jump.md
  # Only the path deviation of autonomous runs (fast: reads odometry only; plot per run
  # in <run>/analysis_v3/path_deviation.png)
  python3 ~/crowd_aware_ws/scripts/metrics_summary.py --metrics path_deviation --evaluate

Statistics (section "Στατιστική"): runs paired by scenario, seed and semantics; for each
pair of variants the paired differences get a Wilcoxon signed-rank test (exact p),
the matched-pairs rank-biserial correlation (effect size) and a bootstrap 95% CI of
the median difference. SCAND runs are not paired (one recording per run).
"""
import argparse
import csv
import json
import math
import os
import random
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PACKAGE = REPO/'src'/'crowd_aware_simulation'
CONTAINER_PACKAGE = '/opt/dwal_ws/src/crowd_aware_simulation'
LAMBDAS = (1.0, 1.0, 1.0)  # Loss(tau) weights: under_split, over_split, cluster_instability (--lambdas)
SCHEMA = 10  # evaluation.py metrics.json schema_version this summary expects (10: completeness before min_span, decision Ο)
CODES = [('clustered', 'cluster'), ('invalid_or_filtered', '-1'), ('braking_rejected', '-2'),
         ('outside_slice', '-3'), ('min_span_rejected', '-4')]


def find_runs(roots):
    """(runs, no_bag, incomplete): directories with evaluation.json and a finished bag/,
    those without bag/ (e.g. scand_ws results from before runs were recorded) and those
    whose bag was never closed (excluded)."""
    runs, no_bag, incomplete = set(), set(), set()
    for root in roots:
        root = root.expanduser().resolve()
        if not root.is_dir(): raise SystemExit(f'not a directory: {root}')
        for meta in root.rglob('evaluation.json'):
            d = meta.parent
            if not (d/'bag').is_dir(): no_bag.add(d)
            # evaluation.json is written when a run starts, metadata.yaml only when the bag
            # is closed: without it the run was cut off (crash, Ctrl-C, still recording)
            elif not (d/'bag'/'metadata.yaml').is_file(): incomplete.add(d)
            else: runs.add(d)
    return sorted(runs), sorted(no_bag), sorted(incomplete)


STEPS = REPO/'rosbags'/'results'/'steps'


def select_step(runs, step):
    """Runs of one protocol step: the run directories run_experiments.sh listed in
    rosbags/results/steps/<step>.txt; for scand, the SCAND runs (they are not listed)."""
    if step == 'scand':
        return [r for r in runs if str(read_json(r/'evaluation.json').get('scenario', '')).startswith('scand:')]
    listed = STEPS/f'{step}.txt'
    if not listed.is_file(): raise SystemExit(f'no step list {listed} (written by run_experiments.sh {step})')
    names = {line.strip() for line in listed.read_text().splitlines() if line.strip()}
    return [r for r in runs if r.name in names]


def metrics_path(run):
    return run/'analysis_v3'/'metrics.json'


def load(run):
    try: return json.loads(metrics_path(run).read_text())
    except (OSError, ValueError): return None


def evaluate(run, image, metrics='all'):
    """Run evaluation.py in the image as root (run directories are root-owned), then
    give analysis_v3 back to the host user."""
    script = (f'python3 {CONTAINER_PACKAGE}/scripts/evaluation.py evaluate /run --metrics {metrics} >/dev/null && '
              f'chown -R {os.getuid()}:{os.getgid()} /run/analysis_v3')
    cmd = ['docker', 'run', '--rm', '-v', f'{run}:/run',
           '-v', f'{PACKAGE/"scripts"}:{CONTAINER_PACKAGE}/scripts:ro',
           '-v', f'{PACKAGE/"config"}:{CONTAINER_PACKAGE}/config:ro',
           image, 'bash', '/dwal_entrypoint.sh', 'bash', '-c', script]
    print(f'evaluating {run.name} ...', flush=True)
    done = subprocess.run(cmd, capture_output=True, text=True)
    if done.returncode != 0:
        print(f'  FAILED: {(done.stderr or done.stdout).strip().splitlines()[-1:]}')


OBSTACLE_VERSION = 2  # evaluation.py OBSTACLE_DISTANCE_VERSION: clear scans count as range_max


def obstacle_version(data):
    return (data or {}).get('additional_metrics', {}).get('obstacle_distance_version', 1)


def patch_obstacles(runs, image):
    """evaluation.py obstacle in one container for all runs (each run mounted at /runs/<i>)."""
    if not runs: print('obstacle distance: every run is already on version 2', flush=True); return
    print(f'obstacle distance: rewriting {len(runs)} runs ...', flush=True)
    for start in range(0, len(runs), 200):  # keep the docker command line short
        chunk = runs[start:start+200]
        mounts = [arg for i, run in enumerate(chunk) for arg in ('-v', f'{run}:/runs/{i}')]
        paths = ' '.join(f'/runs/{i}' for i in range(len(chunk)))
        script = (f'python3 {CONTAINER_PACKAGE}/scripts/evaluation.py obstacle {paths}; code=$?; '
                  f'for d in {paths}; do chown -R {os.getuid()}:{os.getgid()} $d/analysis_v3; done; exit $code')
        cmd = ['docker', 'run', '--rm', *mounts,
               '-v', f'{PACKAGE/"scripts"}:{CONTAINER_PACKAGE}/scripts:ro',
               '-v', f'{PACKAGE/"config"}:{CONTAINER_PACKAGE}/config:ro',
               image, 'bash', '/dwal_entrypoint.sh', 'bash', '-c', script]
        done = subprocess.run(cmd, text=True)
        if done.returncode != 0: print(f'  obstacle patch reported failures (exit {done.returncode}); see FAILED lines')


def num(value, digits=2, scale=1.0):
    return 'n/a' if value is None else f'{value*scale:.{digits}f}'


def pair(a, b, digits=2):
    return 'n/a' if a is None and b is None else f'{num(a, digits)} / {num(b, digits)}'


def with_share(value, fraction, unit, digits=1):
    if value is None: return 'n/a'
    return f'{value:.{digits}f} {unit}' + (f' ({fraction*100:.0f}%)' if fraction is not None else '')


def read_json(path):
    try: return json.loads(path.read_text())
    except (OSError, ValueError): return {}


def rows_for(run, data):
    c = data.get('condition', {})
    x = data.get('additional_metrics', {})
    s = x.get('smoothness', {})
    requested = data.get('requested_motion_s')
    standstill = data.get('standstill_while_requested_s')
    label = {
        'run': run.name, 'scenario': c.get('scenario'), 'controller': c.get('controller'),
        'variant': c.get('variant'), 'semantics': c.get('semantics'), 'seed': c.get('seed'),
        # runs from before the density/path options used the medium layout on the line
        'density': c.get('density') or (None if str(c.get('scenario', '')).startswith('scand:') else 'medium'),
        'path_shape': c.get('path_shape') or (None if str(c.get('scenario', '')).startswith('scand:') else 'line'),
        'window_s': data.get('duration_observed_s'), 'motion_source': data.get('motion_source', '/odom'),
        'all_metrics_available': x.get('all_metrics_available'),
        'agents_sha256': read_json(run/'evaluation.json').get('agents_sha256'),
        'recorder_returncode': read_json(run/'recording_result.json').get('returncode')}
    values = {
        'collisions': data.get('collision_episodes'),
        'obstacle_collisions': data.get('obstacle_collision_episodes'),
        'human_collisions': data.get('human_collision_episodes'),
        'standstill_s': standstill, 'requested_motion_s': requested,
        'zone_time_s': x.get('personal_zone_time_s'), 'zone_time_fraction': x.get('personal_zone_fraction'),
        'zone_path_m': x.get('personal_zone_path_m'), 'zone_path_fraction': x.get('personal_zone_path_fraction'),
        'path_length_m': x.get('path_length_m'),
        'human_min_m': x.get('minimum_human_center_distance_m'), 'human_mean_m': x.get('mean_human_center_distance_m'),
        # footprint-to-human-surface clearance (evaluation.py human_clearance); None for runs not yet updated
        'hfp_min_m': x.get('minimum_human_footprint_clearance_m'), 'hfp_mean_m': x.get('mean_human_footprint_clearance_m'),
        'hfp_zone_s': x.get('personal_zone_footprint_time_s'),
        'obstacle_min_m': x.get('minimum_obstacle_distance_m'), 'obstacle_mean_m': x.get('mean_obstacle_distance_m'),
        'obstacle_version': obstacle_version(data), 'scan_clear_fraction': x.get('scan_clear_fraction')}
    if values['obstacle_version'] < OBSTACLE_VERSION:  # old definition: never mix the two
        values['obstacle_min_m'] = values['obstacle_mean_m'] = None
    values.update(deviation_values(data.get('path_deviation')))
    proposed, intervention = x.get('proposed_path') or {}, x.get('intervention') or {}
    for key in ('shared_clearance_min_m', 'shared_clearance_mean_m', 'human_clearance_min_m',
                'human_clearance_mean_m', 'shared_length_mean_m', 'shared_length_min_m'):
        values[f'proposed_{key}'] = proposed.get(key)
    for key in ('curvature_difference_mean_1pm', 'curvature_difference_max_1pm', 'speed_ratio_mean'):
        values[f'intervention_{key}'] = intervention.get(key)
    for quantity, unit in (('linear_acceleration', 'mps2'), ('angular_acceleration', 'radps2'),
                           ('linear_jerk', 'mps3'), ('angular_jerk', 'radps3')):
        for stat in ('mean', 'max', 'min'):
            values[f'{quantity}_{stat}_abs'] = s.get(f'{quantity}_{stat}_abs_{unit}')
    off = data.get('offline') or {}
    chain = off.get('command_chain') or {}
    for key, v in (chain.get('mean_speed_mps') or {}).items(): values[f'chain_{key}_mps'] = v
    for key, v in (chain.get('drops') or {}).items(): values[f'drop_{key}_mps'] = v.get('mean_drop_mps')
    lat = off.get('latency') or {}
    values['latency_mean_s'], values['latency_p95_sum_s'] = lat.get('total_mean_s'), lat.get('total_p95_sum_s')
    cost = off.get('cost_factor') or {}
    for group, v in (cost.get('by_group') or {}).items():
        values[f'cost_{group}_share_s_min'], values[f'cost_{group}_mean'] = v.get('share_at_s_min'), v.get('mean_factor')
    values['cost_applied'] = cost.get('applied')
    for group, v in (off.get('clustering') or {}).items():
        if not isinstance(v, dict): continue
        for key in ('mixed_cluster_fraction', 'clusters_per_frame_mean', 'mixed_clusters_per_frame', 'choice_violation_fraction', 'pass_oversplit_fraction', 'oversplit_run_fraction', 'completeness_violation_fraction', 'completeness_class_cut_fraction', 'flicker_per_min', 'count_changes_per_min',
                    'stability_ari_mean', 'replica_agreement_fraction'):
            values[f'cl_{group}_{key}'] = v.get(key)
        for src in ('recorded', 'replay_upstream', 'replay_tracking'):
            ids = v.get(f'ids_{src}') or {}
            for key in ('id_switches_per_min', 'fragmentations_per_min', 'crossings_per_min',
                        'duplicate_id_frames', 'unsupported_inheritance_per_min'):
                values[f'id_{group}_{src}_{key}'] = ids.get(key)
    label['correspondence'] = (off.get('settings') or {}).get('correspondence')
    replay_settings = (off.get('settings') or {}).get('replay') or {}
    label['split_method'] = c.get('split_method') or ('jump' if label['variant'] == 'dynamic_split' else None)
    label['beta'] = c.get('beta')
    label['eps'] = c.get('eps')
    label['jump'] = c.get('jump') if c.get('jump') is not None else (
        replay_settings.get('jump') if label['variant'] == 'dynamic_split' and label['split_method'] == 'jump' else None)
    intent = off.get('intent') or {}
    for scope in ('all_frames', 'iwalk_feasible_frames'):
        for key, v in (intent.get(scope) or {}).items(): values[f'intent_{scope}_{key}'] = v
    values['intent_exception_fraction'] = intent.get('iwalk_exception_fraction')
    values['intent_false_stop'] = (intent.get('false_stop') or {}).get('fraction')
    values['safety_not_computed'] = bool(data.get('safety_metrics'))
    diagnostics = x.get('dwal_diagnostics', {})
    for topic, d in sorted(diagnostics.items()):
        group = topic.rsplit('/', 1)[-1].replace('clusters_', '').replace('_diagnostics', '')
        shares = d.get('mean_path_fraction') or {}
        for key, _ in CODES: values[f'dwal_{group}_{key}'] = shares.get(key)
        values[f'dwal_{group}_no_cluster'] = d.get('no_cluster_message_fraction')
        values[f'dwal_{group}_messages'] = d.get('messages')
    return {**label, **values}


PD_KEYS = ('cross_track_mean_m', 'cross_track_rms_m', 'cross_track_p95_m', 'cross_track_max_m',
           'ade_m', 'fde_m', 'progress_fraction', 'goal_reached', 'time_to_goal_s')


def deviation_values(pd):
    pd = pd or {}
    return {f'pd_{k}': (pd.get(k) if pd.get('available') else None) for k in PD_KEYS}


def deviation_table(rows, table):
    rows = [(i, r) for i, r in rows if r.get('pd_cross_track_mean_m') is not None]
    if not rows: return
    table('Απόκλιση από την επιθυμητή διαδρομή (autonomous)',
          ['Run', 'Σενάριο / πυκνότητα / διαδρομή', 'Cross-track mean / p95 / max [m]', 'ADE / FDE [m]',
           'Πρόοδος', 'Στόχος (χρόνος)'],
          [[f'R{i}', f"{r['scenario']} / {r.get('density')} / {r.get('path_shape')}",
            f"{num(r['pd_cross_track_mean_m'], 3)} / {num(r['pd_cross_track_p95_m'], 3)} / {num(r['pd_cross_track_max_m'], 3)}",
            pair(r['pd_ade_m'], r['pd_fde_m'], 3), num(r['pd_progress_fraction'], 0, 100) + '%',
            ('ναι' + (f" ({r['pd_time_to_goal_s']:.1f} s)" if r['pd_time_to_goal_s'] is not None else '')) if r['pd_goal_reached'] else 'όχι']
           for i, r in rows])


def deviation_only(runs, a):
    """--metrics path_deviation: table from <run>/analysis_v3/path_deviation.json."""
    out, rows = ['# Απόκλιση διαδρομής\n'], []
    def table(title, header, cells):
        out.append(f'\n## {title}\n'); out.append('| ' + ' | '.join(header) + ' |'); out.append('|' + '---|'*len(header))
        for cell in cells: out.append('| ' + ' | '.join(str(v) for v in cell) + ' |')
    for run in runs:
        f = run/'analysis_v3'/'path_deviation.json'
        if a.evaluate and (a.force or not f.exists()): evaluate(run, a.image, 'path_deviation')
        try: data = json.loads(f.read_text())
        except (OSError, ValueError): continue
        c = data.get('condition', {})
        if not (data.get('path_deviation') or {}).get('available'): continue
        rows.append({'run': run.name, 'scenario': c.get('scenario'), 'variant': c.get('variant'), 'seed': c.get('seed'),
                     'density': c.get('density') or 'medium', 'path_shape': c.get('path_shape') or 'line',
                     **deviation_values(data['path_deviation'])})
    for i, r in enumerate(rows, 1):
        out.append(f"- **R{i}** `{r['run']}`: {r['variant']}, seed {r['seed']} — γράφημα: `{r['run']}/analysis_v3/path_deviation.png`")
    deviation_table(list(enumerate(rows, 1)), table)
    if not rows: out.append('Κανένα autonomous run με επιθυμητή διαδρομή (τρέξε με --evaluate).')
    out.append('\nCross-track = απόσταση της εκτελεσμένης τροχιάς (ανά 5 cm διαδρομής) από την επιθυμητή. '
               'ADE/FDE = μέση / τελική απόσταση σε ίσο μήκος τόξου (ίδιος ορισμός με το ADE/FDE του SCAND).')
    return '\n'.join(out) + '\n', rows


STEP = None  # protocol step of this summary (--step)
VIOLATION_MAX = 0.25  # definition filter (input3.md decisions K, Λ): per scenario x density cell


def jump_selection(rows, table, out, lambdas=(1.0, 1.0, 1.0)):
    """Loss(tau) = l_under*homogeneity_violation + l_over*completeness_violation + l_switch*cluster_instability
    over the dynamic_split + tracking runs, each term divided by its largest value over the tau values
    (so all three are in [0, 1] and the weights compare like with like). Homogeneity / completeness in the
    sense of Rosenberg & Hirschberg (2007), on the motion choices of decision K (input3.md, decision Ξ)."""
    terms = (('under_split', 'cl_far_choice_violation_fraction'), ('over_split', 'cl_far_completeness_violation_fraction'),
             ('cluster_instability', 'id_far_recorded_id_switches_per_min'))
    by_tau = {}
    for r in rows:
        if r.get('variant') == 'dynamic_split' and r.get('correspondence') == 'tracking' and r.get('jump') is not None:
            by_tau.setdefault(float(r['jump']), []).append(r)
    if len(by_tau) < 2: return
    means = {tau: [mean_of([r.get(key) for r in rs]) for _, key in terms] for tau, rs in by_tau.items()}
    peaks = [max((m[k] for m in means.values() if m[k] is not None), default=None) for k in range(len(terms))]
    loss = {}
    for tau, m in means.items():
        if any(v is None for v in m): loss[tau] = None; continue
        loss[tau] = sum(l * (v / p if p else 0.0) for l, v, p in zip(lambdas, m, peaks))
    # admissible tau: every run collision-free and reaching the goal (step-1 criterion)
    ok_run = lambda r: r.get('collisions') == 0 and r.get('pd_goal_reached') is True
    # definition filter: in every scenario x density cell, mean choice violation <= VIOLATION_MAX
    def worst_cell(rs):
        cells = {}
        for r in rs: cells.setdefault((r['scenario'], r['density']), []).append(r.get('cl_far_choice_violation_fraction'))
        values = {c: mean_of(v) for c, v in cells.items()}
        if any(v is None for v in values.values()) or not values: return None, None
        cell = max(values, key=values.get)
        return values[cell], '/'.join(cell)
    worst = {tau: worst_cell(rs) for tau, rs in by_tau.items()}
    safe = {tau: all(ok_run(r) for r in rs) for tau, rs in by_tau.items()}
    defined = {tau: worst[tau][0] is not None and worst[tau][0] <= VIOLATION_MAX for tau in by_tau}
    admissible = {tau: safe[tau] and defined[tau] for tau in by_tau}
    candidates = [t for t in loss if loss[t] is not None and admissible[t]]
    best = None
    if candidates:
        low = min(loss[t] for t in candidates)
        best = min((t for t in candidates if loss[t] - low < 0.02), key=lambda t: means[t][2])  # tie: smaller S
    table('Επιλογή jump (dynamic_split + tracking)',
          ['τ [m]', 'Runs', 'Ασφάλεια (0 συγκρ., στόχος)', f'Ορισμός (χειρότερο κελί ≤ {VIOLATION_MAX:g})',
           'Αποδεκτό', 'homogeneity: παραβίαση (under)', 'completeness: παραβίαση (over)',
           'ID switches / min (S)', 'Loss(τ)', 'mixed (παλιό, ενημερωτικά)', 'oversplit_run (παλιό, ενημερωτικά)'],
          [[f'{tau:g}' + (' ✔' if tau == best else ''), len(by_tau[tau]),
            f"{'ναι' if safe[tau] else 'όχι'} ({sum(ok_run(r) for r in by_tau[tau])}/{len(by_tau[tau])})",
            f"{'ναι' if defined[tau] else 'όχι'} ({num(worst[tau][0], 3)}, {worst[tau][1]})",
            'ναι' if admissible[tau] else 'όχι',
            num(means[tau][0], 3), num(means[tau][1], 3), num(means[tau][2], 2), num(loss[tau], 3),
            num(mean_of([r.get('cl_far_mixed_cluster_fraction') for r in by_tau[tau]]), 3),
            num(mean_of([r.get('cl_far_oversplit_run_fraction') for r in by_tau[tau]]), 3)] for tau in sorted(by_tau)])
    out.append(f'\nLoss(τ) = {lambdas[0]:g}·under/max + {lambdas[1]:g}·over/max + {lambdas[2]:g}·switches/max '
               '(μέσοι όροι όλων των runs με αυτό το τ· κάθε όρος διαιρείται με τη μέγιστη τιμή του στα τ). '
               'under = παραβίαση homogeneity = choice_violation_fraction (clusters με διαδρομές σε ≥ 2 επιλογές '
               'κίνησης: brake ή pass k)· over = παραβίαση completeness = completeness_violation_fraction (από τα '
               'γειτονικά ζεύγη διαδρομών της ίδιας επιλογής που περνούν το φίλτρο του clustering, όσα χωρίζονται σε '
               'διαφορετικά clusters πριν το min_cluster_span· input3.md, αποφάσεις Ξ, Ο)· switches = ID switches των δημοσιευμένων clusters. Αποδεκτά τ: όλα '
               f'τα runs χωρίς σύγκρουση και με στόχο, και μέση παραβίαση ορισμού ≤ {VIOLATION_MAX:g} σε κάθε κελί '
               '(σενάριο × πυκνότητα· input3.md, αποφάσεις Κ, Λ). Αν κανένα τ δεν είναι αποδεκτό, δεν επιλέγεται τ. '
               '✔ = ελάχιστο Loss· ισοπαλία (διαφορά < 0.02) → μικρότερο S.')


# Step 3.1: Loss denominators frozen at the step-2 peaks (180 runs, summary_jump.csv), so the
# Loss of a value does not depend on which other values are in the table.
LOSS_PEAKS = (0.3945635871078676, 0.027523743105298558, 0.8333333333333334)
TUNE_REFERENCE = ('τ', 0.3)


def tuning_selection(rows, table, out, lambdas=(1.0, 1.0, 1.0)):
    """Step 3.1. A value is admissible if it has the same runs as τ = 0.3, no collision in any
    run, and at least as many goals as τ = 0.3. The admissible value with the smallest Loss
    wins (difference < 0.02: smaller S). No homogeneity filter."""
    keys = ('cl_far_choice_violation_fraction', 'cl_far_completeness_violation_fraction',
            'id_far_recorded_id_switches_per_min')
    groups = {}
    for r in rows:
        if r.get('variant') != 'dynamic_split' or r.get('correspondence') != 'tracking': continue
        if r.get('split_method') == 'change_point' and r.get('beta') is not None: value = ('β', float(r['beta']))
        elif r.get('split_method') == 'dbscan' and r.get('eps') is not None: value = ('ε', float(r['eps']))
        elif r.get('jump') is not None: value = ('τ', float(r['jump']))
        else: continue
        groups.setdefault(value, {})[(r['scenario'], r.get('density'), r.get('path_shape'), r.get('seed'))] = r
    if TUNE_REFERENCE not in groups:
        out.append('\n## Επιλογή τιμής (βήμα 3.1)\n\nΔεν υπάρχουν runs με τ = 0.3, άρα δεν γίνεται επιλογή.')
        return
    reference = groups[TUNE_REFERENCE]
    ref_goals = sum(r.get('pd_goal_reached') is True for r in reference.values())
    info = {}
    for value, runs in groups.items():
        means = [mean_of([r.get(k) for r in runs.values()]) for k in keys]
        loss = None if any(m is None for m in means) else sum(
            l * m / p for l, m, p in zip(lambdas, means, LOSS_PEAKS))
        goals = sum(r.get('pd_goal_reached') is True for r in runs.values())
        collisions = sum(r.get('collisions') != 0 for r in runs.values())
        same_runs = set(runs) == set(reference)
        info[value] = dict(means=means, loss=loss, goals=goals, collisions=collisions, same_runs=same_runs,
                           admissible=same_runs and collisions == 0 and goals >= ref_goals and loss is not None,
                           mixed=mean_of([r.get('cl_far_mixed_clusters_per_frame') for r in runs.values()]), n=len(runs))
    candidates = [v for v, x in info.items() if x['admissible']]
    best = None
    if candidates:
        low = min(info[v]['loss'] for v in candidates)
        tied = [v for v in candidates if info[v]['loss'] - low < 0.02]
        smallest_s = min(info[v]['means'][2] for v in tied)
        tied = [v for v in tied if abs(info[v]['means'][2] - smallest_s) < 1e-9]
        # Double tie (Loss and S): keep the already locked τ = 0.3, otherwise the smallest Loss.
        best = TUNE_REFERENCE if TUNE_REFERENCE in tied else min(tied, key=lambda v: (info[v]['loss'], v))
    table('Επιλογή τιμής (βήμα 3.1)',
          ['Τιμή', 'Runs', 'Ίδια runs με τ = 0.3', 'Runs με σύγκρουση', f'Στόχοι (τ = 0.3: {ref_goals})', 'Αποδεκτή',
           'U', 'O', 'S', 'Loss', 'Ανάμεικτα clusters / frame (ενημερωτικά)'],
          [[f'{v[0]} = {v[1]:g}' + (' ✔' if v == best else ''), x['n'], 'ναι' if x['same_runs'] else 'όχι',
            x['collisions'], x['goals'], 'ναι' if x['admissible'] else 'όχι', num(x['means'][0], 3), num(x['means'][1], 3),
            num(x['means'][2], 2), num(x['loss'], 3), num(x['mixed'], 3)] for v, x in sorted(info.items())])
    out.append(f'\nΦίλτρο: ίδια runs με τ = 0.3, 0 συγκρούσεις, στόχοι ≥ {ref_goals}. Μετά μόνο Loss = '
               f'{lambdas[0]:g}·U/{LOSS_PEAKS[0]:.3f} + {lambdas[1]:g}·O/{LOSS_PEAKS[1]:.3f} + '
               f'{lambdas[2]:g}·S/{LOSS_PEAKS[2]:.3f} (παρονομαστές παγωμένοι στο βήμα 2). '
               '✔ = ελάχιστο Loss· ισοπαλία (διαφορά < 0.02) → μικρότερο S· ίδιο και το S → μένει το τ = 0.3. '
               'Η απόσταση από εμπόδια αναφέρεται δίπλα στον νικητή και δεν είναι φίλτρο (απόφαση Ω).')


def mean_of(values):
    values = [v for v in values if v is not None]
    return sum(values) / len(values) if values else None


def markdown(rows):
    out = []
    def table(title, header, cells):
        out.append(f'\n## {title}\n')
        out.append('| ' + ' | '.join(header) + ' |')
        out.append('|' + '---|'*len(header))
        for cell in cells: out.append('| ' + ' | '.join(str(v) for v in cell) + ' |')
    out.append('# Μετρικές runs\n')
    for i, r in enumerate(rows, 1):
        seed = '' if str(r['scenario']).startswith('scand:') else f'seed {r["seed"]}, '  # no seed for a recording
        corr = ', αντιστοίχιση tracking' if r.get('correspondence') == 'tracking' else ''
        out.append(f'- **R{i}** `{r["run"]}`: {r["scenario"]}, {r["controller"]} ({r["variant"]}{corr}), '
                   f'semantics {r["semantics"]}, {seed}κίνηση από `{r["motion_source"]}`'
                   + ('' if r['all_metrics_available'] else ' (κάποιες μετρικές n/a)'))
    na = lambda r, text: '— ‡' if r.get('safety_not_computed') else text
    table('Ασφάλεια και ανταπόκριση',
          ['Run', 'Παράθυρο', 'Συγκρούσεις (σύνολο)', 'Εμπόδιο / HC', 'Ακινησία ενώ ζητείται κίνηση'],
          [[f'R{i}', num(r['window_s'], 1)+' s', na(r, num(r['collisions'], 0)),
            na(r, pair(r['obstacle_collisions'], r['human_collisions'], 0)),
            with_share(r['standstill_s'], r['standstill_s']/r['requested_motion_s']
                       if r['standstill_s'] is not None and r['requested_motion_s'] else None, 's')]
           for i, r in enumerate(rows, 1)])
    deviation_table(list(enumerate(rows, 1)), table)
    if STEP in ('tune', 'tune_test'): tuning_selection(rows, table, out, LAMBDAS)
    else: jump_selection(rows, table, out, LAMBDAS)
    scand = lambda r: str(r['scenario']).startswith('scand:')
    mark = lambda r: ' †' if scand(r) else ''
    table('Άνθρωποι και εμπόδια',
          ['Run', 'Χρόνος σε προσωπική ζώνη', 'Path σε προσωπική ζώνη', 'Συνολικό path',
           'Απόσταση κέντρο–κέντρο ανθρώπου min / mean [m]', 'Κενό footprint–ανθρώπου min / mean [m]',
           'Χρόνος με κενό < 0.5 m', 'Απόσταση από εμπόδιο min / mean [m]'],
          [[f'R{i}', na(r, with_share(r['zone_time_s'], r['zone_time_fraction'], 's')),
            na(r, with_share(r['zone_path_m'], r['zone_path_fraction'], 'm', 2)), num(r['path_length_m'])+' m'+mark(r),
            na(r, pair(r['human_min_m'], r['human_mean_m'])), na(r, pair(r['hfp_min_m'], r['hfp_mean_m'])),
            na(r, num(r['hfp_zone_s'], 1)+' s' if r['hfp_zone_s'] is not None else 'n/a'),
            na(r, pair(r['obstacle_min_m'], r['obstacle_mean_m']))]
           for i, r in enumerate(rows, 1)])
    out.append('\nΚέντρο–κέντρο: αρχή odometry έως κέντρο agent (η μύτη του iWalk είναι front_extent μπροστά από αυτήν, experiment.yaml). '
               'Κενό footprint–ανθρώπου: από το κουτί του footprint έως την επιφάνεια του agent (κέντρο μείον ακτίνα).')
    if any(scand(r) for r in rows):
        out.append('\n‡ SCAND: οι μετρικές ασφάλειας δεν υπολογίζονται. Η θέση του ρομπότ είναι η ηχογράφηση του '
                   'Jackal (έως ~2 m/s), ενώ η κατάσταση που βλέπει ο controller είναι σε κλίμακα iWalk (0.3 m/s): '
                   'φρενάρισμα και αποστάσεις δεν περιγράφουν εφικτή κίνηση του iWalk, και φυσικές επαφές δεν '
                   'υπάρχουν. Στο SCAND έχουν νόημα μόνο οι μετρικές clustering, αντιστοίχισης και επιλογής.\n'
                   '† Το συνολικό path είναι της ηχογράφησης, ίδιο για κάθε controller.')
    table('Προτεινόμενη διαδρομή και παρέμβαση',
          ['Run', 'Απόσταση πρότασης από εμπόδιο min / mean [m]', 'Απόσταση τόξου εντολής χρήστη min / mean [m]',
           'Μήκος πρότασης mean / min [m]', 'Διαφορά καμπυλότητας mean / max [1/m]', 'Λόγος ταχύτητας (επιλογή/εντολή)'],
          [[f'R{i}', na(r, pair(r['proposed_shared_clearance_min_m'], r['proposed_shared_clearance_mean_m'])),
            na(r, pair(r['proposed_human_clearance_min_m'], r['proposed_human_clearance_mean_m'])),
            pair(r['proposed_shared_length_mean_m'], r['proposed_shared_length_min_m']),
            pair(r['intervention_curvature_difference_mean_1pm'], r['intervention_curvature_difference_max_1pm']),
            num(r['intervention_speed_ratio_mean'])] for i, r in enumerate(rows, 1)])
    stats = lambda r, q, d=3: ' / '.join(num(r[f'{q}_{s}_abs'], d) for s in ('mean', 'max', 'min'))
    table('Ομαλότητα κίνησης (|τιμή|: mean / max / min)',
          ['Run', 'Γραμμική επιτ. [m/s²]', 'Γωνιακή επιτ. [rad/s²]', 'Γραμμικό jerk [m/s³]', 'Γωνιακό jerk [rad/s³]'],
          [[f'R{i}', stats(r, 'linear_acceleration'), stats(r, 'angular_acceleration'),
            stats(r, 'linear_jerk'), stats(r, 'angular_jerk')] for i, r in enumerate(rows, 1)])
    cells = []
    for i, r in enumerate(rows, 1):
        for group in sorted({k.split('_')[1] for k in r if k.startswith('dwal_') and k.endswith('_messages')}):
            cells.append([f'R{i}', group, r[f'dwal_{group}_messages'],
                          *(num(r[f'dwal_{group}_{key}'], 0, 100)+'%' if r[f'dwal_{group}_{key}'] is not None else 'n/a'
                            for key, _ in CODES),
                          num(r[f'dwal_{group}_no_cluster'], 0, 100)+'%' if r[f'dwal_{group}_no_cluster'] is not None else 'n/a'])
    table('Κωδικοί διάγνωσης DWAL (μέσο ποσοστό διαδρομών ανά μήνυμα)',
          ['Run', 'Ομάδα', 'Μηνύματα', 'Σε cluster', '-1 άκυρη/φιλτρ.', '-2 φρενάρισμα', '-3 εκτός slice',
           '-4 min span', 'Μηνύματα χωρίς cluster'], cells)
    out.append('\nΣτον fixed DWAL (upstream) ο κωδικός -4 περιλαμβάνει και τα ελεύθερα paths που πετά το clustering '
               'όταν το κενό δεικτών είναι 3-5 (σφάλμα B1), όχι μόνο όσα απορρίπτει το min span.')
    extended(rows, table, out)
    return '\n'.join(out) + '\n'


def extended(rows, table, out):
    """Tables of the offline metrics (schema 6)."""
    pct = lambda v: 'n/a' if v is None else f'{v*100:.0f}%'
    stages = ('reference', 'selected', 'smoothed', 'safe', 'final')
    table('Αλυσίδα εντολών: μέση ταχύτητα ανά στάδιο [m/s]',
          ['Run', *stages, 'Paths με συντελεστή κόστους στο s_min', 'Καθυστέρηση mean / Σp95 [s]'],
          [[f'R{i}', *(num(r.get(f'chain_{k}_mps'), 3) for k in stages),
            ' / '.join(f'{g} {pct(r.get(f"cost_{g}_share_s_min"))}' for g in ('near', 'far')
                       if r.get(f'cost_{g}_share_s_min') is not None) or ('όχι (dynamic)' if r.get('cost_applied') is False else 'n/a'),
            pair(r.get('latency_mean_s'), r.get('latency_p95_sum_s'))] for i, r in enumerate(rows, 1)])
    out.append('\nΤο «safe» (collision monitor) δεν ξαναδημοσιεύει μηδενικές εντολές, οπότε ο μέσος όρος του '
               'αφορά μόνο τις στιγμές που δημοσιεύει. Στον dynamic πριν από τις 2026-11-04 εφαρμοζόταν ακόμα '
               'ο συντελεστής κόστους.')
    out.append('\nΗ καθυστέρηση είναι η ηλικία της πληροφορίας από scan έως /cmd_vel (χρόνοι λήψης στο bag, '
               'βήμα 0.1 s του /clock): μέτρο για τον χρόνο αντίδρασης T του μοντέλου πέδησης.')
    cells = []
    for i, r in enumerate(rows, 1):
        for g in ('near', 'far'):
            if r.get(f'cl_{g}_choice_violation_fraction') is None and r.get(f'cl_{g}_flicker_per_min') is None: continue
            cells.append([f'R{i}', g, pct(r.get(f'cl_{g}_choice_violation_fraction')), pct(r.get(f'cl_{g}_completeness_violation_fraction')),
                          pair(r.get(f'cl_{g}_flicker_per_min'), r.get(f'cl_{g}_count_changes_per_min'), 1),
                          num(r.get(f'cl_{g}_stability_ari_mean')), pct(r.get(f'cl_{g}_replica_agreement_fraction'))])
    if cells:
        table('Clustering (ground truth: επιλογές κίνησης, απόφαση Κ)', ['Run', 'Ομάδα', 'Underclustering (παραβίαση homogeneity)', 'Overclustering (παραβίαση completeness)', 'Flicker / αλλαγές πλήθους [ανά λεπτό]',
                                                'Σταθερότητα (ARI)', 'Συμφωνία αντιγράφου'], cells)
    cells = []
    for i, r in enumerate(rows, 1):
        for g in ('near', 'far'):
            for src, name in (('recorded', 'όπως δημοσιεύτηκαν'), ('replay_upstream', 'replay upstream'), ('replay_tracking', 'replay tracking')):
                if r.get(f'id_{g}_{src}_id_switches_per_min') is None: continue
                k = lambda key: r.get(f'id_{g}_{src}_{key}')
                cells.append([f'R{i}', g, name + (f' ({r.get("correspondence")})' if src == 'recorded' and r.get('correspondence') else ''),
                              num(k('id_switches_per_min'), 1), num(k('fragmentations_per_min'), 1), num(k('crossings_per_min'), 1),
                              num(k('duplicate_id_frames'), 0), num(k('unsupported_inheritance_per_min'), 1)])
    if cells:
        table('Συνέπεια IDs (ανά λεπτό)', ['Run', 'Ομάδα', 'IDs', 'ID switches', 'Fragmentations', 'Crossings',
                                          'Frames με διπλό ID', 'Αστήρικτη κληρονομιά'], cells)
        out.append('\nΤα «replay» εφαρμόζουν offline και τους δύο τρόπους αντιστοίχισης στα ίδια clusters του bag, '
                   'οπότε συγκρίνονται με την ίδια είσοδο.')
    cells = []
    for i, r in enumerate(rows, 1):
        f = lambda key: r.get(f'intent_iwalk_feasible_frames_{key}')
        if f('frames') is None: continue
        cells.append([f'R{i}', num(f('frames'), 0), pct(f('phi_true_inside_any_cluster_fraction')),
                      ' / '.join(num(f(k), 2) for k in ('phi_error_mean_rad', 'baseline_phi_user_error_mean_rad',
                                                        'baseline_reference_curvature_phi_error_mean_rad')),
                      ' / '.join(num(f(k), 2) for k in ('ade_mean_m', 'baseline_ade_mean_m', 'fde_mean_m', 'baseline_fde_mean_m')),
                      pct(r.get('intent_exception_fraction')), pct(r.get('intent_false_stop'))])
    if cells:
        table('Επιλογή έναντι του οδηγού (SCAND, frames εφικτά για iWalk)',
              ['Run', 'Frames', 'φ_true μέσα σε cluster',
               '|Δφ| επιλογή / φ_user / κ_ref [rad]', 'ADE επιλογή / baseline, FDE επιλογή / baseline [m]',
               'Εξαιρέσεις iWalk', 'Ψευδή stops'], cells)
        out.append('\nBaseline «μόνο χρήστης»: τόξο με την τωρινή καμπυλότητα ω/v της εντολής. Εξαίρεση: η πραγματική '
                   'διαδρομή του Jackal δεν χωρά το footprint του iWalk (αναφέρεται χωριστά, δεν μπαίνει στον πίνακα).')
    statistics(rows, table, out)


STAT_METRICS = [('standstill_s', 'Ακινησία [s]'), ('collisions', 'Συγκρούσεις'), ('zone_time_s', 'Προσωπική ζώνη [s]'),
                ('human_min_m', 'Min απόσταση ανθρώπου, κέντρο–κέντρο [m]'),
                ('hfp_min_m', 'Min κενό footprint–ανθρώπου [m]'), ('obstacle_min_m', 'Min απόσταση εμποδίου [m]'),
                ('linear_jerk_mean_abs', 'Γραμμικό jerk [m/s³]'), ('chain_final_mps', 'Μέση ταχύτητα [m/s]'),
                # clustering quality, descriptive only (decision Π: not a primary test)
                ('cl_far_choice_violation_fraction', 'Underclustering (homogeneity, far)'),
                ('cl_far_completeness_violation_fraction', 'Overclustering (completeness, far)'),
                ('id_far_recorded_id_switches_per_min', 'ID switches / min (όπως δημοσιεύτηκαν, far)')]
# Scenarios with standing people placed beside the robot path (dense_static: y = ±1.0 m, robot on y = 0).
# Every controller spends ~100% of the run in the personal zone at ~1.0 m, so the human metrics there
# describe the layout, not the controller; they are left out of the paired statistics.
LAYOUT_BOUND_HUMAN_SCENARIOS = {'dense_static'}
LAYOUT_BOUND_HUMAN_METRICS = {'zone_time_s', 'human_min_m', 'hfp_min_m'}


def clean_diffs(diffs):
    """Paired differences rounded to 1e-9, so float noise counts as a tie: e.g. a standstill of
    0.0999999 s vs 0.1 s gives -1.8e-15, not a negative difference (it made a CI upper bound
    print as -0.000 instead of 0). +0.0 turns -0.0 into 0.0."""
    return [round(x, 9) + 0.0 for x in diffs]


def wilcoxon(diffs):
    """Wilcoxon signed-rank (zero differences dropped, average ranks for ties): W+, exact two-sided p,
    matched-pairs rank-biserial correlation."""
    d = [x for x in clean_diffs(diffs) if x != 0]
    n = len(d)
    if n == 0: return None, None, None
    order = sorted(range(n), key=lambda i: abs(d[i]))
    ranks = [0.0]*n
    i = 0
    while i < n:
        j = i
        while j+1 < n and abs(d[order[j+1]]) == abs(d[order[i]]): j += 1
        for k in range(i, j+1): ranks[order[k]] = (i+j)/2 + 1
        i = j+1
    w_plus = sum(r for r, x in zip(ranks, d) if x > 0)
    total = n*(n+1)/2
    # exact null distribution over 2^n sign assignments (ranks doubled to stay integer)
    dist = {0: 1}
    for r in ranks:
        new = {}
        for s, c in dist.items():
            for v in (s, s + int(round(2*r))):
                new[v] = new.get(v, 0) + c
        dist = new
    w2, count = int(round(2*w_plus)), 2**n
    lower = sum(c for s, c in dist.items() if s <= w2)/count
    upper = sum(c for s, c in dist.items() if s >= w2)/count
    return w_plus, min(1.0, 2*min(lower, upper)), (2*w_plus - total)/total


def _betacf(a, b, x):
    """Continued fraction of the regularized incomplete beta (Numerical Recipes 6.4)."""
    tiny = 1e-300
    qab, qap, qam = a + b, a + 1.0, a - 1.0
    c, d = 1.0, 1.0 - qab*x/qap
    d = 1.0/(d if abs(d) > tiny else tiny)
    h = d
    for m in range(1, 300):
        m2 = 2*m
        delta = 1.0
        for aa in (m*(b - m)*x/((qam + m2)*(a + m2)), -(a + m)*(qab + m)*x/((a + m2)*(qap + m2))):
            d = 1.0 + aa*d
            d = 1.0/(d if abs(d) > tiny else tiny)
            c = 1.0 + aa/c
            c = c if abs(c) > tiny else tiny
            delta = d*c
            h *= delta
        if abs(delta - 1.0) < 1e-14: break
    return h


def _betai(a, b, x):
    """Regularized incomplete beta I_x(a, b)."""
    if x <= 0.0: return 0.0
    if x >= 1.0: return 1.0
    lbt = math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a*math.log(x) + b*math.log(1.0 - x)
    if x < (a + 1.0)/(a + b + 2.0): return math.exp(lbt)*_betacf(a, b, x)/a
    return 1.0 - math.exp(lbt)*_betacf(b, a, 1.0 - x)/b


def t_two_sided_p(t, df):
    """Two-sided p of Student's t with df degrees of freedom."""
    return _betai(df/2.0, 0.5, df/(df + t*t))


def t_quantile(prob, df):
    """Upper quantile q with P(T > q) = prob, by bisection."""
    lo, hi = 0.0, 1e3
    for _ in range(200):
        mid = (lo + hi)/2
        if t_two_sided_p(mid, df)/2 > prob: lo = mid
        else: hi = mid
    return (lo + hi)/2


def paired_t(diffs):
    """Paired t-test on the differences, robustness check next to Wilcoxon (step 6):
    mean, t, two-sided p, Student 95% CI of the mean, Cohen's d_z = mean / sd."""
    d = clean_diffs(diffs)
    n = len(d)
    if n < 2: return None
    m = sum(d)/n
    sd = math.sqrt(sum((x - m)**2 for x in d)/(n - 1))
    if sd == 0: return dict(n=n, mean=m, t=None, p=None, lo=m, hi=m, dz=None)
    se = sd/math.sqrt(n)
    t = m/se
    q = t_quantile(0.025, n - 1)
    return dict(n=n, mean=m, t=t, p=t_two_sided_p(t, n - 1), lo=m - q*se, hi=m + q*se, dz=m/sd)


def bootstrap_median(diffs, rounds=10000, seed=0):
    diffs = clean_diffs(diffs)
    rng = random.Random(seed)
    med = lambda v: sorted(v)[len(v)//2] if len(v) % 2 else sum(sorted(v)[len(v)//2-1:len(v)//2+1])/2
    samples = sorted(med([rng.choice(diffs) for _ in diffs]) for _ in range(rounds))
    return med(diffs), samples[int(0.025*rounds)], samples[int(0.975*rounds)-1]


def bootstrap_mean(diffs, rounds=10000, seed=0):
    diffs = clean_diffs(diffs)
    rng = random.Random(seed)
    samples = sorted(sum(rng.choice(diffs) for _ in diffs) / len(diffs) for _ in range(rounds))
    return sum(diffs) / len(diffs), samples[int(0.025*rounds)], samples[int(0.975*rounds)-1]


def holm(pvalues):
    """Holm-Bonferroni adjusted p-values (None stays None), in the input order."""
    order = sorted((i for i, p in enumerate(pvalues) if p is not None), key=lambda i: pvalues[i])
    adjusted, running = [None] * len(pvalues), 0.0
    for k, i in enumerate(order):
        running = max(running, min(1.0, (len(order) - k) * pvalues[i]))
        adjusted[i] = running
    return adjusted


def primary_hypotheses(rows, groups, table, out, scenario=None):
    """The two pre-declared primary tests (doc/input3.md, step 3, decision Π), Holm over the two.
    H1 standstill: fixed vs dynamic_split+tracking, paired by (scenario, density, path, seed,
    semantics). H2 (mixed clusters) is no longer primary: fixed mixed is 0 by construction and
    the methods cluster different paths; homogeneity / completeness are descriptive (STAT_METRICS). H3 ID switches: offline replay of upstream vs tracking correspondence
    on the SAME recorded clusters of every dynamic_split+tracking run (paired within the run)."""
    if scenario is None:  # main analysis, then the secondary analysis per scenario
        h1 = primary_hypotheses(rows, groups, table, out, scenario=False)
        for sc in sorted({k[0] for k in groups}):
            primary_hypotheses([r for r in rows if r.get('scenario') == sc],
                               {k: g for k, g in groups.items() if k[0] == sc}, table, out, scenario=sc)
        return h1
    h1 = None
    tests = []
    for name, metric, better in (('H1 ακινησία [s]', 'standstill_s', 'μικρότερο'),):
        diffs = [g['dynamic_split+tracking'][metric] - g['fixed'][metric] for g in groups.values()
                 if 'fixed' in g and 'dynamic_split+tracking' in g
                 and g['fixed'].get(metric) is not None and g['dynamic_split+tracking'].get(metric) is not None]
        tests.append((name, 'tracking − fixed', diffs, better))
    diffs = [r['id_far_replay_tracking_id_switches_per_min'] - r['id_far_replay_upstream_id_switches_per_min']
             for r in rows if r.get('variant') == 'dynamic_split' and r.get('correspondence') == 'tracking'
             and r.get('id_far_replay_tracking_id_switches_per_min') is not None
             and r.get('id_far_replay_upstream_id_switches_per_min') is not None]
    tests.append(('H3 ID switches / min', 'replay tracking − replay upstream (ίδια clusters)', diffs, 'μικρότερο'))
    stats = [wilcoxon(d) if len(d) >= 2 else (None, None, None) for _, _, d, _ in tests]
    adjusted = holm([st[1] for st in stats])
    cells = []
    for (name, comp, d, better), (w, p, effect), padj in zip(tests, stats, adjusted):
        if len(d) < 2:
            cells.append([name, comp, len(d), 'n/a', 'n/a', 'n/a', 'n/a', 'n/a', 'n/a', 'n/a', 'n/a']); continue
        med, lo, hi = bootstrap_median(d)
        pt = paired_t(d)
        tcell = 'n/a' if pt is None or pt['p'] is None else f"t={pt['t']:.2f}, p={pt['p']:.4f}, d_z={pt['dz']:+.2f}"
        # Decision Α′: H1 is judged on the CI of the mean difference.
        mean_cells = ['n/a', 'n/a']
        if name.startswith('H1'):
            average, mean_lo, mean_hi = bootstrap_mean(d)
            mean_cells = [f'{average:.3f}', f'[{mean_lo:.3f}, {mean_hi:.3f}]']
            h1 = dict(n=len(d), mean=average, lo=mean_lo, hi=mean_hi, holm=padj)
        cells.append([name, comp, len(d), f'{med:.3f}', f'[{lo:.3f}, {hi:.3f}]', *mean_cells,
                      'n/a' if p is None else f'{p:.4f}',
                      'n/a' if effect is None else f'{effect:+.2f}', 'n/a' if padj is None else f'{padj:.4f}', tcell])
    if all(c[2] < 2 for c in cells): return h1
    title = ('Κύριες υποθέσεις (προδηλωμένες, H1 και H3, Holm στις δύο)' if scenario is False else
             f'Κύριες υποθέσεις ανά σενάριο (δευτερεύουσα): {scenario}')
    table(title,
          ['Υπόθεση', 'Σύγκριση', 'Ζεύγη', 'Διάμεση διαφορά', 'Bootstrap 95% CI διαμέσου', 'Μέση διαφορά',
           'Bootstrap 95% CI μέσης', 'Wilcoxon p', 'Rank-biserial r', 'Holm p', 'Paired t (ευρωστία)'],
          cells)
    if scenario is not False: return h1
    out.append('\nΒελτίωση = αρνητική διαφορά (μικρότερη τιμή για τη νέα μέθοδο). Κανόνας H1 (απόφαση Α′): Holm p < 0.05, '
               'CI της μέσης διαφοράς χωρίς το 0, 0 συγκρούσεις και χρόνος στην προσωπική ζώνη όχι σημαντικά χειρότερος. '
               'Η απόσταση από εμπόδια αναφέρεται ως trade-off (πίνακας «Στατιστική»). Για το H3 ισχύει ο αρχικός κανόνας.')
    return h1


def h1_rule(h1, groups, cells, table, out):
    """Decision Α′: the revised H1 rule, computed from the same statistics that are printed."""
    if h1 is None: return
    pairs = [g for g in groups.values() if 'fixed' in g and 'dynamic_split+tracking' in g]
    collisions = [g[v].get('collisions') for g in pairs for v in ('fixed', 'dynamic_split+tracking')]
    zone = next((c for c in cells if c[0] == 'dynamic_split+tracking − fixed' and c[1] == 'Προσωπική ζώνη [s]'), None)
    obstacle = next((c for c in cells if c[0] == 'dynamic_split+tracking − fixed'
                     and c[1] == 'Min απόσταση εμποδίου [m]'), None)
    zone_p = zone[8] if zone is not None and len(zone) > 8 else None  # [7] is the paired-t cell
    zone_r = None if zone is None or zone[6] == 'n/a' else float(zone[6])
    checks = [h1['holm'] is not None and h1['holm'] < 0.05, h1['hi'] < 0 or h1['lo'] > 0,
              bool(collisions) and all(c == 0 for c in collisions),
              zone_p is not None and zone_r is not None and not (zone_p < 0.05 and zone_r > 0)]
    mark = lambda ok: 'ναι' if ok else 'όχι'
    table('Κανόνας H1 (απόφαση Α′)',
          ['Κριτήριο', 'Τιμή', 'Πέρασε'],
          [['Holm p < 0.05', 'n/a' if h1['holm'] is None else f"{h1['holm']:.4f}", mark(checks[0])],
           ['95% CI μέσης διαφοράς χωρίς το 0', f"{h1['mean']:.3f} [{h1['lo']:.3f}, {h1['hi']:.3f}]", mark(checks[1])],
           ['0 συγκρούσεις', f"{sum(c != 0 for c in collisions)} runs με σύγκρουση από {len(collisions)}", mark(checks[2])],
           ['Προσωπική ζώνη όχι σημαντικά χειρότερη', 'n/a' if zone_p is None else f'Holm p = {zone_p:.3f}', mark(checks[3])],
           ['Απόσταση από εμπόδια (μόνο αναφορά)', 'n/a' if obstacle is None else f'διάμεση διαφορά {obstacle[3]} m', '—'],
           ['**Αποτέλεσμα**', f"{h1['n']} ζεύγη", '**περνά**' if all(checks) else '**δεν περνά**']])


def pairing_check(rows, out):
    """Validity of the pairs (kept from the retired run_dwal_batch.py): a pair compares methods
    on the same situation only if its runs share the agent definitions (same seed -> same agents
    for every method), different seeds must give different agents, and every recorder must
    have exited cleanly. Runs recorded before 2026-11-10 carry no agents hash."""
    sim = [r for r in rows if not str(r['scenario']).startswith('scand:')]
    by_pair, by_layout = {}, {}
    for r in sim:
        if r.get('agents_sha256') is None: continue
        key = (r['scenario'], r['density'], r['path_shape'], r['seed'], r['semantics'])
        by_pair.setdefault(key, set()).add(r['agents_sha256'])
        by_layout.setdefault(key[:3], {}).setdefault(r['agents_sha256'], set()).add(r['seed'])
    unequal = ['/'.join(map(str, k)) for k, h in sorted(by_pair.items(), key=str) if len(h) > 1]
    shared = [f"{'/'.join(map(str, lay))}: seeds {sorted(seeds)}" for lay, d in sorted(by_layout.items(), key=str)
              for seeds in d.values() if len(seeds) > 1]
    bad = [r['run'] for r in sim if r.get('recorder_returncode') not in (None, 0)]
    unhashed = sum(r.get('agents_sha256') is None for r in sim)
    if not by_pair and not bad: return
    out.append('\n## Έλεγχος ζευγών\n')
    out.append(('✔ ίδιοι agents σε κάθε ζεύγος, διαφορετικοί ανά seed' if not unequal and not shared else
                '✘ ' + '; '.join((['διαφορετικοί agents μέσα στο ζεύγος: ' + ', '.join(unequal)] if unequal else []) +
                                 (['ίδιοι agents σε διαφορετικά seeds: ' + ', '.join(shared)] if shared else [])))
               + f' ({len(by_pair)} ζεύγη)' + (f'; {unhashed} runs χωρίς hash (πριν τις 2026-11-10)' if unhashed else '') + '.')
    out.append('✔ όλοι οι recorders τερμάτισαν κανονικά.' if not bad else
               '✘ recorder με σφάλμα: ' + ', '.join(f'`{b}`' for b in bad))


def statistics(rows, table, out):
    pairing_check(rows, out)
    groups = {}
    for r in rows:
        if str(r['scenario']).startswith('scand:'): continue
        key = (r['scenario'], r['density'], r['path_shape'], r['seed'], r['semantics'])
        variant = r['variant'] + ('+tracking' if r.get('correspondence') == 'tracking' else '')
        groups.setdefault(key, {})[variant] = r  # latest run per variant (rows are sorted)
    h1 = primary_hypotheses(rows, groups, table, out)
    cells = []
    for a, b in (('fixed', 'dynamic_split'), ('dynamic_no_split', 'dynamic_split'),
                 ('dynamic_split', 'dynamic_split+tracking'), ('fixed', 'dynamic_split+tracking')):
        for metric, title in STAT_METRICS:
            diffs = [g[b][metric] - g[a][metric] for key, g in groups.items()
                     if a in g and b in g and g[a].get(metric) is not None and g[b].get(metric) is not None
                     and not (metric in LAYOUT_BOUND_HUMAN_METRICS and key[0] in LAYOUT_BOUND_HUMAN_SCENARIOS)]
            if len(diffs) < 2: continue
            w, p, effect = wilcoxon(diffs)
            med, lo, hi = bootstrap_median(diffs)
            pt = paired_t(diffs)
            tcell = 'n/a' if pt is None or pt['p'] is None else f"{pt['mean']:.3f} [{pt['lo']:.3f}, {pt['hi']:.3f}], p={pt['p']:.3f}"
            cells.append([f'{b} − {a}', title, len(diffs), f'{med:.3f}', f'[{lo:.3f}, {hi:.3f}]',
                          p, 'n/a' if effect is None else f'{effect:+.2f}', tcell])
    # Holm-Bonferroni over the method comparisons of each metric
    for title in {c[1] for c in cells}:
        family = sorted((c for c in cells if c[1] == title and c[5] is not None), key=lambda c: c[5])
        running = 0.0
        for k, c in enumerate(family):
            running = max(running, min(1.0, (len(family) - k) * c[5]))
            c.append(running)  # index 8, after the t-test cell
    h1_rule(h1, groups, cells, table, out)
    for c in cells:
        p = c[5]
        holm = c[8] if len(c) > 8 else None
        c[5] = 'n/a' if p is None else f'{p:.3f}'
        c[8:] = ['n/a' if holm is None else f'{holm:.3f}']
    if not cells:
        out.append('\n## Στατιστική\n\nΔεν υπάρχουν ≥ 2 ζεύγη (ίδιο σενάριο, seed, semantics, διαφορετική '
                   'παραλλαγή) για καμία σύγκριση· χρειάζονται runs με περισσότερα seeds ή σενάρια.')
    if cells:
        table('Στατιστική (ζευγαρωτά runs: ίδιο σενάριο, seed, semantics)',
              ['Σύγκριση', 'Μετρική', 'Ζεύγη', 'Διάμεση διαφορά', 'Bootstrap 95% CI', 'Wilcoxon p', 'Rank-biserial r',
               'Paired t (ευρωστία): μέση [95% CI], p', 'Holm p (Wilcoxon)'], cells)
        out.append('\nΔιαφορά = δεύτερο μείον πρώτο. Με λιγότερα από 6 ζεύγη το Wilcoxon δεν μπορεί να δώσει p < 0.05 '
                   '(το μικρότερο δυνατό two-sided p με 5 ζεύγη είναι 0.0625). r = +1: όλα τα ζεύγη προς την ίδια '
                   'θετική κατεύθυνση, 0: καμία τάση. Στις μετρικές «Προσωπική ζώνη» και «Min απόσταση ανθρώπου» '
                   'δεν μετρώνται τα ζεύγη των σεναρίων ' + ', '.join(sorted(LAYOUT_BOUND_HUMAN_SCENARIOS)) +
                   ': οι άνθρωποι στέκονται δίπλα στη διαδρομή (~1.0 m), οπότε κάθε controller είναι ~100% του χρόνου '
                   'στην προσωπική ζώνη και οι τιμές περιγράφουν τη διάταξη, όχι τον controller.')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('roots', nargs='*', type=Path, default=[REPO/'rosbags'],
                   help='directories searched for runs (default: crowd_aware_ws/rosbags)')
    p.add_argument('--evaluate', action='store_true', help='compute missing or outdated metrics in docker')
    p.add_argument('--force', action='store_true', help='with --evaluate: recompute every run')
    p.add_argument('--image', default='iwalk_dwal:latest')
    p.add_argument('--markdown', type=Path, help='also write the tables to this file')
    p.add_argument('--csv', type=Path, help='also write one row per run with all values')
    p.add_argument('--step', choices=['deviation', 'jump', 'tune', 'tune_test', 'compare', 'compare_cp', 'compare_db',
                                      'compare_tau_doorway', 'broad', 'scand'],
                   help='only the runs of this protocol step (rosbags/results/steps/<step>.txt)')
    p.add_argument('--runs-file', type=Path,
                   help='additionally keep only the runs listed in this file, e.g. the valid runs '
                        'from scripts/check_run_validity.py (rosbags/results/validity/compare_valid.txt)')
    p.add_argument('--metrics', choices=['all', 'path_deviation'], default='all',
                   help='path_deviation: only the path deviation of autonomous runs (fast)')
    p.add_argument('--lambdas', default='1,1,1', help='Loss(tau) weights under,over,switch (default 1,1,1)')
    p.add_argument('--obstacle', action='store_true',
                   help='first rewrite only the obstacle distance (definition version 2) of runs still on version 1, '
                        'in one docker container; every other metric is left unchanged')
    a = p.parse_args()
    global LAMBDAS, STEP
    STEP = a.step
    LAMBDAS = tuple(float(v) for v in a.lambdas.split(','))
    runs, no_bag, incomplete = find_runs(a.roots)
    if a.step:
        runs = select_step(runs, a.step)
        incomplete = select_step(incomplete, a.step) if a.step != 'scand' else incomplete
        no_bag = [] if a.step != 'scand' else no_bag
    if a.runs_file:
        keep = {line.strip() for line in a.runs_file.read_text().splitlines() if line.strip()}
        runs = [r for r in runs if r.name in keep]
        incomplete = [r for r in incomplete if r.name in keep]
    if not runs:
        raise SystemExit(f'no runs (evaluation.json + bag/) under {", ".join(map(str, a.roots))}'
                         + (f'; {len(no_bag)} without bag/' if no_bag else ''))
    if a.metrics == 'path_deviation':
        text, rows = deviation_only(runs, a)
        print(text)
        if a.markdown: a.markdown.write_text(text)
        if a.csv and rows:
            with a.csv.open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        return
    if a.evaluate:
        for run in runs:
            data = load(run)
            if a.force or data is None or data.get('schema_version', 0) < SCHEMA: evaluate(run, a.image)
    if a.obstacle:
        patch_obstacles([r for r in runs if (load(r) or {}).get('schema_version', 0) >= SCHEMA
                         and obstacle_version(load(r)) < OBSTACLE_VERSION], a.image)
    rows, skipped = [], []
    for run in runs:
        data = load(run)
        if data is None or data.get('schema_version', 0) < SCHEMA: skipped.append(run.name)
        else: rows.append(rows_for(run, data))
    text = markdown(rows) if rows else '# Μετρικές runs\n\nΚανένα run με τρέχουσες μετρικές.\n'
    old_obstacle = [r['run'] for r in rows if r.get('obstacle_version', 1) < OBSTACLE_VERSION]
    if old_obstacle:
        text += (f'\nΑπόσταση από εμπόδια με τον παλιό ορισμό σε {len(old_obstacle)} runs: εμφανίζεται n/a '
                 '(τρέξε με --obstacle).\n')
    if skipped:
        text += ('\nΧωρίς τρέχουσες μετρικές (τρέξε με --evaluate): ' + ', '.join(f'`{s}`' for s in skipped) + '\n')
    if incomplete:
        text += (f'\n{len(incomplete)} runs με ημιτελές bag (χωρίς bag/metadata.yaml, δεν μετράνε· μετακίνησέ τα '
                 'στο rosbags_failed/): ' + ', '.join(f'`{d.name}`' for d in incomplete) + '\n')
    if a.step:
        text = f'<!-- step: {a.step}, {len(runs)} runs -->\n' + text
    if no_bag:
        text += (f'\n{len(no_bag)} φάκελοι με evaluation.json αλλά χωρίς bag/ (δεν αξιολογούνται, π.χ. scand_ws '
                 'runs πριν προστεθεί η καταγραφή): ' + ', '.join(f'`{d.name}`' for d in no_bag) + '\n')
    print(text)
    if a.markdown: a.markdown.write_text(text)
    if a.csv and rows:
        fields = list(dict.fromkeys(k for r in rows for k in r))
        with a.csv.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader(); writer.writerows(rows)


if __name__ == '__main__':
    main()

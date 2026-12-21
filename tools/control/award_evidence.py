"""Matched-trial evidence report for Control Award; standard Python only.

Run: python award_evidence.py trials.csv --output evidence.json
Manifest: trial_id,condition,scenario,log,attempts,makes,parked
condition: baseline or improved; scenario: matched speed/route/voltage band.
Observer counts are optional but never inferred from encoder shot events.
"""
import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path


def finite(row, key):
    try:
        x = float(row[key])
        return x if math.isfinite(x) else None
    except (KeyError, ValueError, TypeError):
        return None


def summarize(values):
    if not values:
        return None
    ordered = sorted(values)
    return dict(n=len(values), mean=statistics.mean(values),
                rms=math.sqrt(statistics.mean(x*x for x in values)),
                p95=ordered[math.ceil(.95*len(ordered))-1], maximum=ordered[-1])


def wilson(success, count, z=1.96):
    if count == 0:
        return None
    p = success/count
    center = (p+z*z/(2*count))/(1+z*z/count)
    radius = z*math.sqrt(p*(1-p)/count+z*z/(4*count*count))/(1+z*z/count)
    return [max(0., center-radius), min(1., center+radius)]


def log_metrics(path):
    with path.open(newline='', encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    angle, speed, voltage, recovery, stale_angle = [], [], [], [], []
    last_t, last_count, event = None, None, None
    incomplete = gaps = 0
    stable_samples = 0
    for row in rows:
        t = finite(row, 'time_s')
        if t is None or (last_t is not None and t <= last_t):
            raise ValueError(f'{path}: timestamps must strictly increase')
        if last_t is not None and t-last_t > .15:
            gaps += 1
            if event is not None: incomplete += 1
            event = None
            stable_samples = 0
        last_t = t
        a, b = (finite(row,k) for k in ('turret_target_deg','turret_angle_deg'))
        if a is not None and b is not None:
            err = abs(a-b)
            angle.append(err)
            if row.get('vision_fresh','').lower() == 'false': stale_angle.append(err)
        target, actual, power, count, volts = (finite(row,k) for k in (
            'flywheel_target_ticks_s','flywheel_actual_ticks_s','flywheel_power',
            'estimated_shots','battery_v'))
        if volts is not None: voltage.append(volts)
        valid_speed = target is not None and target > 0 and actual is not None and power is not None and power > 0
        if valid_speed: speed.append(abs(target-actual))
        if count is not None and last_count is not None and count > last_count:
            if event is not None: incomplete += 1
            event = (t, target) if valid_speed else None
            if event is None: incomplete += 1
            stable_samples = 0
        if count is not None: last_count = count
        if event is not None:
            if not valid_speed or abs(target-event[1]) > 1:
                incomplete += 1; event = None; stable_samples = 0
            elif abs(actual-target) <= 50:
                stable_samples += 1
                # 3 consecutive logged samples at nominal 20 Hz; measured by timestamps.
                if stable_samples >= 3:
                    recovery.append(t-event[0]); event = None; stable_samples = 0
            else: stable_samples = 0
    if event is not None: incomplete += 1
    return dict(samples=len(rows), timestamp_gaps=gaps,
                turret_abs_deg=summarize(angle), stale_vision_abs_deg=summarize(stale_angle),
                flywheel_abs_ticks_s=summarize(speed), battery_v=summarize(voltage),
                estimated_recovery_s=summarize(recovery), censored_recoveries=incomplete)


def count(row, key):
    val = row.get(key, '').strip()
    if not val: return None
    if not val.isdecimal(): raise ValueError(f'{key} must be a nonnegative integer')
    return int(val)


def report(manifest):
    groups = defaultdict(list)
    seen, used_logs = set(), set()
    with manifest.open(newline='', encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            ident, condition, scenario = (row.get(k,'').strip() for k in ('trial_id','condition','scenario'))
            if not ident or ident in seen or condition not in ('baseline','improved') or not scenario:
                raise ValueError('Unique trial_id, baseline/improved condition and scenario required')
            seen.add(ident)
            path = (manifest.parent / row['log']).resolve()
            if path in used_logs: raise ValueError(f'Duplicate telemetry log: {path}')
            used_logs.add(path)
            attempts, makes, parked = (count(row,k) for k in ('attempts','makes','parked'))
            if (attempts is None) != (makes is None) or (attempts is not None and makes > attempts):
                raise ValueError('Observer makes/attempts must both be valid, or both blank')
            if parked not in (None,0,1): raise ValueError('parked must be 0, 1, or blank')
            groups[scenario, condition].append(dict(trial=ident, attempts=attempts, makes=makes,
                parked=parked, telemetry=log_metrics(path)))
    output = {}
    for (scenario, condition), trials in sorted(groups.items()):
        a = sum(t['attempts'] or 0 for t in trials)
        m = sum(t['makes'] or 0 for t in trials)
        p = [t['parked'] for t in trials if t['parked'] is not None]
        # Each trial contributes one summary, rather than weighting longer runs by loop count.
        metric = {}
        for key in ('turret_abs_deg','stale_vision_abs_deg','flywheel_abs_ticks_s','battery_v','estimated_recovery_s'):
            values = [t['telemetry'][key]['mean'] for t in trials if t['telemetry'][key] is not None]
            metric[key] = summarize(values)
        output.setdefault(scenario,{})[condition] = dict(
            trials=len(trials), actual_attempts=a, actual_makes=m, shot_rate=m/a if a else None,
            shot_rate_wilson95=wilson(m,a), observed_parks=sum(p), park_trials=len(p),
            park_rate=sum(p)/len(p) if p else None, trial_mean_metrics=metric,
            timestamp_gaps=sum(t['telemetry']['timestamp_gaps'] for t in trials),
            censored_recoveries=sum(t['telemetry']['censored_recoveries'] for t in trials),
            individual_trials=trials)
    return dict(disclaimer='Observer counts only; telemetry recovery is estimated. Wilson intervals assume independent attempts; repeated shots can be correlated. Review conditions and raw trials before claiming an improvement.', scenarios=output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest',type=Path)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    result = json.dumps(report(args.manifest),indent=2,allow_nan=False)
    if args.output: args.output.write_text(result+'\n',encoding='utf-8')
    else: print(result)

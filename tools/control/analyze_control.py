"""Analyze recorded CSV files (Python standard library only). Shot counts are estimates, not scores."""
import argparse
import csv
import math
import statistics

def number(row, key):
    try:
        return float(row[key])
    except (ValueError, KeyError, TypeError):
        return math.nan

def percentile(values, f):
    vals = sorted(values)
    return vals[min(len(vals)-1, int(math.ceil(f*len(vals)))-1)] if vals else math.nan

def metrics(path):
    with open(path, newline='', encoding='utf-8-sig') as f:
        rows = list(csv.DictReader(f))
    angle, velocity, counted, recoveries = [], [], [], []
    previous = None
    recovering = None
    for row in rows:
        # Use unwrapped target vs angle: wrapping hides an intentional long-way rotation.
        a = abs(number(row,'turret_target_deg') - number(row,'turret_angle_deg'))
        if math.isfinite(a):
            angle.append(a)
        t, actual, target = (number(row,k) for k in
                             ('time_s','flywheel_actual_ticks_s','flywheel_target_ticks_s'))
        running = number(row,'flywheel_power') > 0
        if running and math.isfinite(actual-target):
            velocity.append(abs(actual-target))
        shot = number(row,'estimated_shots')
        if previous is not None and math.isfinite(shot) and shot > previous:
            counted.append(t)
            recovering = t
        previous = shot
        # Approximate recovery based on logged samples and a stable target, not a ball sensor.
        if recovering is not None and running and abs(actual-target) <= 50:
            recoveries.append(t-recovering)
            recovering = None
        elif not running:
            recovering = None
    def summary(xs):
        if not xs:
            return 'n/a'
        return f'n={len(xs)} mean={statistics.mean(xs):.3f} rms={math.sqrt(statistics.mean(x*x for x in xs)):.3f} p95={percentile(xs,.95):.3f}'
    print(path, 'samples=',len(rows))
    print('  turret absolute error (deg):',summary(angle))
    print('  powered flywheel absolute error (ticks/s):',summary(velocity))
    print('  observed shot-count increments:',len(counted))
    print('  estimated recovery to +/-50 ticks/s (s):',summary(recoveries))
    print('  Score actual makes/attempts from independent video or observer sheets.')

if __name__ == '__main__':
    p=argparse.ArgumentParser()
    p.add_argument('csv', nargs='+')
    for path in p.parse_args().csv:
        metrics(path)

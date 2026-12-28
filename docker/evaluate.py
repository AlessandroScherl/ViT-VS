"""Recompute the Table I columns from the saved trials and compare them with the paper.

APE and length ratio come from the authors' classes in ibvs/src/eval. usage: evaluate.py <results dir>
(sub-folders <method>_standard and <method>_perturbed)

The limits C1 to C4 were fixed for 48 poses per condition before the first run. With fewer poses every check is
printed with the same limits, but no PASS or FAIL about Table I is given, and the exit code only says if the trials ran.
"""
import contextlib
import glob
import io
import math
import os
import sys
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation as R

GOAL_P = np.array([0, 0, 0.61])
GOAL_Q = np.array([0, 0.7071068, 0, 0.7071068])
MIN_RTF = 0.8
POSES_FOR_VERDICT = 48
# converged %, end error mm, end error deg, APE cm, APE deg, length ratio (paper, Table I)
PAPER = {'dino_standard': (100.0, 18.62, 1.50, 17.14, 16.34, 1.21),
         'dino_perturbed': (76.6, 21.54, 1.83, 17.05, 16.29, 1.90),
         'dino_norot_standard': (83.8, 21.68, 1.66, 18.36, 25.37, 2.34),
         'dino_norot_perturbed': (57.2, 24.10, 1.94, 17.94, 22.99, 2.95),
         'sift_standard': (89.6, 1.17, 0.09, 18.22, 27.76, 2.37),
         'sift_perturbed': (24.0, 2.78, 0.23, 20.29, 26.66, 3.64),
         'orb_standard': (98.6, 3.32, 0.25, 16.60, 25.66, 1.82),
         'orb_perturbed': (58.4, 3.86, 0.30, 16.76, 24.33, 1.91),
         'akaze_standard': (89.0, 1.03, 0.08, 16.99, 28.79, 1.91),
         'akaze_perturbed': (58.0, 1.44, 0.12, 16.86, 25.70, 1.91)}


def wilson(k, n, z=1.96):
    p, d = k / n, 1 + z * z / n
    c, h = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return 100 * (c - h) / d, 100 * (c + h) / d


def errors(position, quaternion):
    rot = (R.from_quat(quaternion).inv() * R.from_quat(GOAL_Q)).magnitude()
    return np.linalg.norm(position - GOAL_P) * 1000, np.degrees(rot)


def authors_metrics(trials, eval_dir):
    """Feed the converged trials to the authors' APE and length-ratio scripts."""
    sys.path.insert(0, eval_dir)
    from eval_ape_calc import APECalculator
    from eval_lenght_ratio import LengthRatioCalculator

    def objects(key):
        out = np.empty(len(trials), dtype=object)
        for n, t in enumerate(trials):
            out[n] = t[key]
        return out

    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
        path = os.path.join(tmp, 'results.npz')
        np.savez(path, convergence_flags=np.array([bool(t['converged']) for t in trials]),
                 all_position_histories=objects('position_history'),
                 all_orientation_histories=objects('orientation_history'),
                 all_iteration_histories=np.array([int(t['iterations']) for t in trials]),
                 initial_orientations=np.array([t['initial_quaternion'] for t in trials]))
        ape_p, ape_r = APECalculator(path).calculate_overall_ape()
        ratio = LengthRatioCalculator(path).calculate_overall_length_ratios()
    return ape_p, ape_r, (ratio['mean'], ratio['std'])


def summarise(name, folder, eval_dir):
    everything = [dict(np.load(f)) for f in sorted(glob.glob(os.path.join(folder, 'trial_*.npz')))]
    if not everything:
        return None
    trials, rates, hz = [], [], []
    for t in everything:
        sim, wall = t['clock'][-1] - t['clock'][0] if len(t['clock']) > 1 else (0.0, 1.0)
        rates.append(sim / wall)
        hz.append((len(t['clock']) - 1) / sim if sim else 0.0)
        if sim / wall >= MIN_RTF or t['lockstep'] > 0:
            trials.append(t)
    out = {'run': len(everything), 'counted': len(trials)}
    print(f'\n== {name}: {len(everything)} trials, {len(trials)} counted; real-time factor '
          f'{min(rates):.3f}..{max(rates):.3f}, {np.mean(hz):.2f} control steps per simulated second')
    if not trials:
        return out
    done = [t for t in trials if t['converged']]
    n, k = len(trials), len(done)
    strict = 0
    for t in trials:
        if len(t['position_history']):
            p0, r0 = errors(t['initial_position'], t['initial_quaternion'])
            p1, r1 = errors(t['position_history'][-1], t['orientation_history'][-1])
            strict += p1 < 0.1 * p0 and r1 < 0.1 * r0
    low, high = wilson(k, n)
    paper = PAPER.get(name)
    out.update(rate=100 * k / n, low=low, high=high)
    print(f'converged            {k}/{n} = {100 * k / n:.1f} % (95 % interval {low:.1f}..{high:.1f})   paper {paper[0]} %')
    print(f'  each trial against its own initial error: {strict}/{n} = {100 * strict / n:.1f} %')
    if not done:
        return out
    final = np.array([errors(t['position_history'][-1], t['orientation_history'][-1]) for t in done])
    lowest = np.array([(t['lowest_position_error'] * 10, t['lowest_orientation_error']) for t in done])
    ape_p, ape_r, ratio = authors_metrics(trials, eval_dir)
    out.update(mm=final[:, 0].mean(), deg=final[:, 1].mean())
    rows = [('end error [mm]', final[:, 0].mean(), final[:, 0].std(), paper[1]),
            ('end error [deg]', final[:, 1].mean(), final[:, 1].std(), paper[2]),
            ('lowest error [mm]', lowest[:, 0].mean(), lowest[:, 0].std(), paper[1]),
            ('lowest error [deg]', lowest[:, 1].mean(), lowest[:, 1].std(), paper[2]),
            ('APE [cm]', *ape_p, paper[3]), ('APE [deg]', *ape_r, paper[4]), ('length ratio', *ratio, paper[5])]
    for label, mean, std, ref in rows:
        print(f'{label:20s} {mean:.2f} +- {std:.2f}   paper {ref}')
    print(f'iterations           {np.mean([int(t["iterations"]) for t in trials]):.0f}')
    return out


def main():
    root = sys.argv[1]
    eval_dir = os.environ.get('VITVS_EVAL', '/opt/catkin_ws/src/ibvs/src/eval')
    results = {name: summarise(name, os.path.join(root, name), eval_dir)
               for name in PAPER if os.path.isdir(os.path.join(root, name))}
    std, per = results.get('dino_standard'), results.get('dino_perturbed')
    if not (std and per and 'rate' in std and 'rate' in per):
        absent = [n for n in ('dino_standard', 'dino_perturbed') if not os.path.isdir(os.path.join(root, n))]
        if absent and results and all(r and 'rate' in r for r in results.values()):
            print(f'\n[demo] RESULT: no verdict, the checks need both ViT-VS conditions (not run: {", ".join(absent)})')
            return 0
        print('[demo] RESULT: FAIL (a condition has no counted trial)')
        return 1
    checks = [
        ('enough trials at >= 0.8 of real time or in lock-step', all(r['counted'] >= 0.9 * r['run'] for r in (std, per))),
        ('C1 unperturbed: converged >= 90 %', std['rate'] >= 90),
        ('C2 unperturbed: end error <= 23.3 mm, <= 1.88 deg', std.get('mm', 1e9) <= 23.3 and std['deg'] <= 1.88),
        ('C3 perturbed: 76.6 % inside or below our 95 % interval', per['high'] >= 76.6),
        ('C4 perturbed: end error <= 26.9 mm, <= 2.29 deg', per.get('mm', 1e9) <= 26.9 and per['deg'] <= 2.29)]
    print()
    for label, good in checks:
        print(f'[check] {"ok  " if good else "FAIL"} {label}')
    fewest = min(std['counted'], per['counted'])
    if fewest < POSES_FOR_VERDICT:
        print(f'[demo] The checks are made for {POSES_FOR_VERDICT} poses per condition. With {fewest}, "ok" and "FAIL" can be chance.')
        print(f'[demo] RESULT: {"the trials ran" if checks[0][1] else "FAIL, trials not counted"}; '
              'too few poses to say if Table I is reproduced')
        return 0 if checks[0][1] else 1
    good = all(c[1] for c in checks)
    print(f'[demo] RESULT: {"PASS" if good else "FAIL"}')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())

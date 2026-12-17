#!/usr/bin/env python3
"""Write a FAKE data set in the CODEBOOK.md format, only to test analyze_survey.py.

The numbers are random. Never report them as results.
    python3 analysis/make_example_data.py --out analysis/example_FAKE_round1.csv
    python3 analysis/make_example_data.py --round2 1.4 1.2 --out analysis/example_FAKE_round2.csv
"""
import argparse
import itertools

import numpy as np
import pandas as pd

p = argparse.ArgumentParser()
p.add_argument('--n', type=int, default=32)
p.add_argument('--seed', type=int, default=466)
p.add_argument('--round2', nargs=2, metavar=('REFINED', 'SAFEST'), help='make a two-condition round-2 file')
p.add_argument('--out', required=True)
a = p.parse_args()
rng = np.random.default_rng(a.seed)
conds = a.round2 if a.round2 else ['0.6', '1.2', '2.0']
orders = list(itertools.permutations(conds))
rows = []
for i in range(a.n):
    person = rng.normal(0, .5)
    row = {'participant': f'P{i + 1:02d}', 'order': '-'.join(orders[i % len(orders)]),
           'age': int(rng.integers(19, 30)), 'gender': rng.choice(['female', 'male', 'other/none']),
           'robot_experience': int(rng.integers(1, 6)), 'device': rng.choice(['phone', 'computer']),
           'attention_ok': int(rng.random() > .06), 'manip_correct': int(rng.random() > .1),
           'imagined_location': rng.choice(['hospital'] * 9 + ['other'])}
    for rank, c in enumerate(sorted(conds, key=lambda c: abs(float(c) - 1.3) + rng.normal(0, .3)), 1):
        row[f'rank_{c}'] = rank
    for c in conds:
        d = float(c)
        safe = 3.6 - 2.0 * (d - 1.3) ** 2 + person           # fake inverted U
        for item in ['anxious_relaxed', 'agitated_calm']:
            row[f'gs_{item}_{c}'] = int(np.clip(round(safe + rng.normal(0, .6)), 1, 5))
        row[f'gs_quiescent_surprised_{c}'] = int(np.clip(round(6 - safe + rng.normal(0, .8)), 1, 5))
        for item in ['scary', 'strange', 'awkward', 'dangerous', 'awful', 'aggressive']:
            row[f'rosas_{item}_{c}'] = int(np.clip(round(3 + 4 * max(0, 1.2 - d) + rng.normal(0, 1.2)), 1, 9))
        row[f'comfort_{c}'] = int(np.clip(round(safe + 1.5 + rng.normal(0, .8)), 1, 7))
        row[f'appropriateness_{c}'] = int(np.clip(round(1.6 + 1.7 * (d - .6) + rng.normal(0, .6)), 1, 5))
        row[f'predictability_{c}'] = int(np.clip(round(4 + rng.normal(0, 1)), 1, 7))
        row[f'intention_{c}'] = int(np.clip(round(safe + 1 + rng.normal(0, 1)), 1, 7))
    rows.append(row)
pd.DataFrame(rows).to_csv(a.out, index=False)
print('FAKE example data written to', a.out)

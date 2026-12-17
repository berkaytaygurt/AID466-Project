#!/usr/bin/env python3
"""Analysis of the following-distance survey (AID466 Group 3).

Implements the analysis plan of the proposal (Section 5.7):
  * exclusions (failed attention check, incomplete primary outcome)
  * scale scores and Cronbach's alpha (Godspeed perceived safety, RoSAS discomfort)
  * RQ1/H1: repeated-measures ANOVA (Mauchly test, Greenhouse-Geisser correction,
    partial eta squared), Friedman test (Kendall's W), quadratic contrast for the
    inverted-U pattern, Holm-corrected pairwise comparisons (paired t + Wilcoxon, Cohen's dz)
  * RQ2/H2: the same tests for distance appropriateness, RoSAS discomfort and comfort;
    ranking counts; manipulation and context checks
  * round-2 distance rule (fixed before data collection): the distance where the mean
    appropriateness rating (1 much too close ... 3 about right ... 5 much too far)
    equals 3, linearly interpolated between the tested distances and rounded to 0.1 m
  * round 2 (two conditions): paired comparison of the refined distance with the
    round-1 safest distance (descriptive across rounds only)
  * optional supplementary mixed model (needs statsmodels)

Input: one row per participant, wide format, see analysis/CODEBOOK.md.
Usage:
    python3 analysis/analyze_survey.py data/round1.csv --out results/survey_round1
    python3 analysis/analyze_survey.py data/round2.csv --out results/survey_round2
Only needs numpy, pandas, scipy and matplotlib.
"""
import argparse
import json
import math
import re
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import stats

SAFETY_ITEMS = ['anxious_relaxed', 'agitated_calm', 'quiescent_surprised']   # Godspeed, 5-point
ROSAS_ITEMS = ['scary', 'strange', 'awkward', 'dangerous', 'awful', 'aggressive']  # RoSAS discomfort, 9-point

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument('csv')
p.add_argument('--out', default='results/survey')
p.add_argument('--reverse', nargs='*', default=['quiescent_surprised'],
               help='Godspeed safety items to reverse-score (check the anchors used in the form; '
                    'default: quiescent_surprised, so that higher = safer for every item)')
p.add_argument('--alpha', type=float, default=.05)
args = p.parse_args()
out = Path(args.out)
out.mkdir(parents=True, exist_ok=True)
raw = pd.read_csv(args.csv)
lines = []          # markdown report
results = {}        # machine-readable results


def say(text=''):
    print(text)
    lines.append(text)


def fmt_p(pv):
    return 'p < .001' if pv < .001 else f'p = {pv:.3f}'


# ---------------------------------------------------------------- conditions
conds = sorted({m.group(1) for c in raw.columns if (m := re.match(r'gs_anxious_relaxed_(.+)$', c))},
               key=lambda s: float(re.sub(r'[^0-9.]', '', s) or 0))
if len(conds) < 2:
    raise SystemExit('No conditions found: expected columns like gs_anxious_relaxed_0.6 (see CODEBOOK.md)')
k = len(conds)
say(f'# Survey analysis: {Path(args.csv).name}')
say(f'Conditions: {", ".join(c + " m" for c in conds)}')

# ---------------------------------------------------------------- exclusions
df = raw.copy()
n_raw = len(df)
excl = {}
if 'attention_ok' in df:
    bad = df['attention_ok'].fillna(0).astype(int) != 1
    excl['failed attention check'] = int(bad.sum())
    df = df[~bad]
if 'previous_participation' in df:
    prev = df['previous_participation'].fillna(0).astype(int) == 1
    excl['took part before (pilot or earlier round)'] = int(prev.sum())
    df = df[~prev]
need = [f'gs_{i}_{c}' for i in SAFETY_ITEMS for c in conds]
missing = df[need].isna().any(axis=1)
excl['incomplete primary outcome'] = int(missing.sum())
df = df[~missing].reset_index(drop=True)
n = len(df)
say(f'\n## Participants\nCollected {n_raw}, excluded {n_raw - n} '
    f'({", ".join(f"{v} {k_}" for k_, v in excl.items())}), analysed N = {n}.')
results['n_collected'], results['n_analysed'], results['exclusions'] = n_raw, n, excl
for col in ['age', 'robot_experience']:
    if col in df:
        say(f'- {col}: mean {df[col].mean():.1f}, SD {df[col].std():.1f}, range {df[col].min()}-{df[col].max()}')
for col in ['gender', 'device', 'order']:
    if col in df:
        say(f'- {col}: ' + ', '.join(f'{a} {b}' for a, b in df[col].value_counts().items()))

# ---------------------------------------------------------------- scale scores
for i in args.reverse:
    for c in conds:
        df[f'gs_{i}_{c}'] = 6 - df[f'gs_{i}_{c}']


def cronbach(items):
    items = items.dropna()
    kk = items.shape[1]
    return kk / (kk - 1) * (1 - items.var(ddof=1).sum() / items.sum(axis=1).var(ddof=1))


say('\n## Reliability (Cronbach alpha per condition)')
rel = {}
for c in conds:
    df[f'safety_{c}'] = df[[f'gs_{i}_{c}' for i in SAFETY_ITEMS]].mean(axis=1)
    a_s = cronbach(df[[f'gs_{i}_{c}' for i in SAFETY_ITEMS]])
    rel[c] = {'safety': a_s}
    rcols = [f'rosas_{i}_{c}' for i in ROSAS_ITEMS]
    if all(col in df for col in rcols):
        df[f'discomfort_{c}'] = df[rcols].mean(axis=1)
        rel[c]['discomfort'] = cronbach(df[rcols])
    say(f'- {c} m: perceived safety alpha = {a_s:.2f}' +
        (f', RoSAS discomfort alpha = {rel[c]["discomfort"]:.2f}' if 'discomfort' in rel[c] else ''))
results['cronbach_alpha'] = rel


# ---------------------------------------------------------------- statistics
def rm_anova(Y):
    """One-way repeated-measures ANOVA on an n x k matrix."""
    nn, kk = Y.shape
    gm = Y.mean()
    ss_c = nn * ((Y.mean(0) - gm) ** 2).sum()
    ss_s = kk * ((Y.mean(1) - gm) ** 2).sum()
    ss_e = ((Y - gm) ** 2).sum() - ss_c - ss_s
    df1, df2 = kk - 1, (kk - 1) * (nn - 1)
    F = (ss_c / df1) / (ss_e / df2)
    res = {'F': F, 'df1': df1, 'df2': df2, 'p': stats.f.sf(F, df1, df2), 'partial_eta2': ss_c / (ss_c + ss_e)}
    if kk > 2:
        # Orthonormal contrasts -> sphericity (Mauchly) and Greenhouse-Geisser epsilon.
        C = np.linalg.qr(np.column_stack([np.ones(kk), np.eye(kk)[:, :kk - 1]]))[0][:, 1:]
        S = C.T @ np.cov(Y, rowvar=False) @ C
        eps = np.trace(S) ** 2 / (df1 * np.trace(S @ S))
        W = np.linalg.det(S) / (np.trace(S) / df1) ** df1
        chi = -(nn - 1 - (2 * df1 ** 2 + df1 + 2) / (6 * df1)) * math.log(W)
        dfm = kk * (kk - 1) / 2 - 1
        res.update(gg_epsilon=eps, p_gg=stats.f.sf(F, df1 * eps, df2 * eps),
                   mauchly_W=W, mauchly_p=stats.chi2.sf(chi, dfm))
    return res


def holm(pvals):
    order = np.argsort(pvals)
    adj, running = np.empty(len(pvals)), 0.0
    for rank, idx in enumerate(order):
        running = max(running, (len(pvals) - rank) * pvals[idx])
        adj[idx] = min(1.0, running)
    return adj


def ci95(x):
    x = np.asarray(x, float)
    h = stats.t.ppf(.975, len(x) - 1) * x.std(ddof=1) / math.sqrt(len(x))
    return x.mean() - h, x.mean() + h


def analyse(measure, label, higher_is):
    cols = [f'{measure}_{c}' for c in conds]
    if not all(c in df for c in cols):
        return None
    d = df[cols].dropna()
    Y = d.to_numpy(float)
    nn = len(Y)
    say(f'\n## {label} (N = {nn}; higher = {higher_is})')
    say('| Distance | Mean | SD | 95% CI |\n|---|---|---|---|')
    desc = {}
    for j, c in enumerate(conds):
        lo, hi = ci95(Y[:, j])
        desc[c] = {'mean': Y[:, j].mean(), 'sd': Y[:, j].std(ddof=1), 'ci95': [lo, hi]}
        say(f'| {c} m | {Y[:, j].mean():.2f} | {Y[:, j].std(ddof=1):.2f} | [{lo:.2f}, {hi:.2f}] |')
    r = {'n': nn, 'descriptives': desc}
    if k > 2:
        a = rm_anova(Y)
        r['rm_anova'] = a
        say(f'- RM-ANOVA: F({a["df1"]}, {a["df2"]}) = {a["F"]:.2f}, {fmt_p(a["p"])}, '
            f'partial eta2 = {a["partial_eta2"]:.3f}; Mauchly W = {a["mauchly_W"]:.3f} ({fmt_p(a["mauchly_p"])}); '
            f'Greenhouse-Geisser eps = {a["gg_epsilon"]:.3f}, corrected {fmt_p(a["p_gg"])}')
        chi, pf = stats.friedmanchisquare(*Y.T)
        r['friedman'] = {'chi2': chi, 'p': pf, 'kendall_W': chi / (nn * (k - 1))}
        say(f'- Friedman: chi2({k - 1}) = {chi:.2f}, {fmt_p(pf)}, Kendall W = {chi / (nn * (k - 1)):.3f}')
        resid = Y - Y.mean(1, keepdims=True) - Y.mean(0) + Y.mean()
        sw = stats.shapiro(resid.ravel())
        r['shapiro_residuals_p'] = sw.pvalue
        say(f'- Normality of residuals (Shapiro-Wilk): {fmt_p(sw.pvalue)} '
            f'-> report {"the Friedman test as primary" if sw.pvalue < args.alpha else "the RM-ANOVA as primary"}')
        if k == 3:
            # Orthogonal polynomial contrasts for the actual (unequally spaced) distances.
            x = np.array([float(re.sub(r'[^0-9.]', '', c)) for c in conds])
            Q = np.linalg.qr(np.column_stack([np.ones(3), x, x ** 2]))[0]
            quad = Q[:, 2] * np.sign(Q[1, 2])   # sign: positive score = middle above the ends
            score = Y @ quad
            t, pq = stats.ttest_1samp(score, 0)
            dz = score.mean() / score.std(ddof=1)
            r['quadratic_contrast'] = {'weights': quad.tolist(), 't': t, 'df': nn - 1, 'p': pq, 'dz': dz}
            say(f'- Quadratic contrast (weights {np.round(quad, 3).tolist()}, positive = inverted U): '
                f't({nn - 1}) = {t:.2f}, {fmt_p(pq)}, dz = {dz:.2f}')
    pairs, rows = [(i, j) for i in range(k) for j in range(i + 1, k)], []
    for i, j in pairs:
        diff = Y[:, i] - Y[:, j]
        t, pt = stats.ttest_rel(Y[:, i], Y[:, j])
        try:
            pw = stats.wilcoxon(Y[:, i], Y[:, j]).pvalue
        except ValueError:
            pw = 1.0
        lo, hi = ci95(diff)
        rows.append({'pair': f'{conds[i]} vs {conds[j]}', 'mean_diff': diff.mean(), 'ci95': [lo, hi], 't': t,
                     'p': pt, 'p_wilcoxon': pw, 'dz': diff.mean() / diff.std(ddof=1) if diff.std(ddof=1) else 0.0})
    for row, ph, pwh in zip(rows, holm([r_['p'] for r_ in rows]), holm([r_['p_wilcoxon'] for r_ in rows])):
        row['p_holm'], row['p_wilcoxon_holm'] = ph, pwh
    say('\n| Pair | Mean diff [95% CI] | t | p (Holm) | Wilcoxon p (Holm) | dz |\n|---|---|---|---|---|---|')
    for row in rows:
        say(f'| {row["pair"]} | {row["mean_diff"]:.2f} [{row["ci95"][0]:.2f}, {row["ci95"][1]:.2f}] | '
            f'{row["t"]:.2f} | {row["p_holm"]:.3f} | {row["p_wilcoxon_holm"]:.3f} | {row["dz"]:.2f} |')
    r['pairwise'] = rows
    plot(Y, label, measure, desc)
    return r


def plot(Y, label, measure, desc):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    xs = np.arange(len(conds))
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9, 3.6))
    means = [desc[c]['mean'] for c in conds]
    err = np.array([[m - desc[c]['ci95'][0], desc[c]['ci95'][1] - m] for c, m in zip(conds, means)]).T
    a1.bar(xs, means, color='#9ab8d8', yerr=err, capsize=6)
    jitter = np.random.default_rng(0).uniform(-.08, .08, len(Y))
    for row, jj in zip(Y, jitter):
        a1.plot(xs + jj, row, color='grey', alpha=.35, lw=.8, marker='o', ms=2)
    a2.boxplot([Y[:, j] for j in range(len(conds))], showmeans=True)
    a2.set_xticks(xs + 1, [f'{c} m' for c in conds])
    a1.set_xticks(xs, [f'{c} m' for c in conds])
    a1.set_ylabel(label if len(label) < 40 else label.split(' (')[0] + '\n(1 too close, 3 about right, 5 too far)')
    a1.set_title('Mean with 95% CI and participants')
    a2.set_title('Distribution')
    fig.tight_layout()
    fig.savefig(out / f'{measure}.png', dpi=150)
    plt.close(fig)


measures = [('safety', 'Perceived safety (Godspeed, 1-5)', 'safer'),
            ('discomfort', 'RoSAS discomfort (1-9)', 'more discomfort'),
            ('comfort', 'Comfort (1-7)', 'more comfortable'),
            ('appropriateness', 'Distance appropriateness (1 much too close, 3 about right, 5 much too far)',
             'farther than wanted'),
            ('predictability', 'Predictability', 'more predictable'),
            ('intention', 'Intention to use', 'more willing')]
for m, label, hi in measures:
    r = analyse(m, label, hi)
    if r:
        results[m] = r

# ---------------------------------------------------------------- rankings and checks
if all(f'rank_{c}' in df for c in conds):
    say('\n## Final ranking (1 = most preferred)')
    for c in conds:
        counts = df[f'rank_{c}'].value_counts().sort_index()
        say(f'- {c} m: ' + ', '.join(f'rank {int(a)}: {b}' for a, b in counts.items())
            + f' (mean rank {df[f"rank_{c}"].mean():.2f})')
if 'manip_correct' in df:
    ok = df['manip_correct'].mean()
    results['manipulation_check_correct'] = ok
    say(f'\n## Manipulation check\n{ok * 100:.0f}% ordered the three clips correctly by distance.')
if 'imagined_location' in df:
    say('\n## Context check (where did you imagine yourself?)\n' +
        ', '.join(f'{a}: {b}' for a, b in df['imagined_location'].value_counts().items()))

# ---------------------------------------------------------------- round-2 distance rule
if k == 3 and 'appropriateness' in results:
    x = np.array([float(c) for c in conds])
    y = np.array([results['appropriateness']['descriptives'][c]['mean'] for c in conds])
    refined, note = None, ''
    for i in range(2):
        if (y[i] - 3) * (y[i + 1] - 3) <= 0 and y[i] != y[i + 1]:
            refined = x[i] + (3 - y[i]) * (x[i + 1] - x[i]) / (y[i + 1] - y[i])
            break
    if refined is None:
        refined = x[np.argmin(np.abs(y - 3))]
        note = ' (no crossing of 3 inside the tested range: nearest tested distance used; report this)'
    safest = conds[int(np.argmax([results['safety']['descriptives'][c]['mean'] for c in conds]))]
    results['round2_rule'] = {'mean_appropriateness': dict(zip(conds, y.tolist())),
                              'refined_distance_unrounded': float(refined),
                              'refined_distance': round(float(refined), 1), 'round1_safest': safest}
    say(f'\n## Round-2 distance (pre-registered rule)\nMean appropriateness: '
        + ', '.join(f'{c} m = {v:.2f}' for c, v in zip(conds, y))
        + f'.\nInterpolated "about right" distance = {refined:.3f} m -> **{round(float(refined), 1):.1f} m**{note}. '
          f'Round 2 compares it with the round-1 safest distance ({safest} m).')

# ---------------------------------------------------------------- supplementary mixed model
try:
    import statsmodels.formula.api as smf
    ids = [c for c in ['participant', 'order', 'robot_experience'] if c in df]
    long = df.melt(id_vars=ids, value_vars=[f'safety_{c}' for c in conds], var_name='distance', value_name='safety')
    long['distance'] = long['distance'].str.replace('safety_', '')
    covs = []
    for c in ['order', 'robot_experience']:
        if c in long and long[c].replace('', np.nan).notna().all() and long[c].nunique() > 1:
            covs.append(c)
    long = long.dropna(subset=['safety'])
    fit = smf.mixedlm('safety ~ C(distance)' + ''.join(f' + {c}' for c in covs), long,
                      groups=long['participant'] if 'participant' in long else long.index // k).fit()
    say('\n## Supplementary mixed model (random intercept per participant)\n'
        + (f'Covariates: {", ".join(covs)}' if covs else 'No covariates (missing or constant).')
        + '\n```\n' + str(fit.summary().tables[1]) + '\n```')
except ImportError:
    say('\n(Supplementary mixed model skipped: pip install statsmodels)')
except Exception as exc:  # never let the supplementary model stop the report
    say(f'\n(Supplementary mixed model skipped: {exc})')

(out / 'results.md').write_text('\n'.join(lines) + '\n')
(out / 'results.json').write_text(json.dumps(results, indent=2, default=float) + '\n')
df.to_csv(out / 'scored_data.csv', index=False)
print(f'\nWritten: {out}/results.md, results.json, scored_data.csv and plots')

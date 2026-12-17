# Survey analysis: tur2_ana.csv
Conditions: 1.2 m, 1.3 m

## Participants
Collected 22, excluded 2 (2 failed attention check, 0 incomplete primary outcome), analysed N = 20.
- age: mean 20.6, SD 2.1, range 18-24
- robot_experience: mean 3.0, SD 1.5, range 1-5
- gender: Erkek 13, Kadın 4, Belirtmek istemiyorum 3

## Reliability (Cronbach alpha per condition)
- 1.2 m: perceived safety alpha = 0.75
- 1.3 m: perceived safety alpha = 0.77

## Perceived safety (Godspeed, 1-5) (N = 20; higher = safer)
| Distance | Mean | SD | 95% CI |
|---|---|---|---|
| 1.2 m | 3.30 | 0.81 | [2.92, 3.68] |
| 1.3 m | 3.43 | 0.80 | [3.06, 3.81] |

| Pair | Mean diff [95% CI] | t | p (Holm) | Wilcoxon p (Holm) | dz |
|---|---|---|---|---|---|
| 1.2 vs 1.3 | -0.13 [-0.48, 0.21] | -0.81 | 0.428 | 0.430 | -0.18 |

## Comfort (1-7) (N = 20; higher = more comfortable)
| Distance | Mean | SD | 95% CI |
|---|---|---|---|
| 1.2 m | 4.40 | 1.70 | [3.61, 5.19] |
| 1.3 m | 4.75 | 1.33 | [4.13, 5.37] |

| Pair | Mean diff [95% CI] | t | p (Holm) | Wilcoxon p (Holm) | dz |
|---|---|---|---|---|---|
| 1.2 vs 1.3 | -0.35 [-0.86, 0.16] | -1.44 | 0.167 | 0.163 | -0.32 |

## Distance appropriateness (1 much too close, 3 about right, 5 much too far) (N = 20; higher = farther than wanted)
| Distance | Mean | SD | 95% CI |
|---|---|---|---|
| 1.2 m | 2.15 | 0.67 | [1.84, 2.46] |
| 1.3 m | 2.80 | 0.62 | [2.51, 3.09] |

| Pair | Mean diff [95% CI] | t | p (Holm) | Wilcoxon p (Holm) | dz |
|---|---|---|---|---|---|
| 1.2 vs 1.3 | -0.65 [-0.88, -0.42] | -5.94 | 0.000 | 0.000 | -1.33 |

## Final ranking (1 = most preferred)
- 1.2 m: rank 1: 11, rank 2: 9 (mean rank 1.45)
- 1.3 m: rank 1: 9, rank 2: 11 (mean rank 1.55)

## Manipulation check
65% ordered the three clips correctly by distance.

## Context check (where did you imagine yourself?)
Hastanede: 16, Belirli bir yer hayal etmedim: 2, Okul veya üniversite binasında: 1, Alışveriş merkezinde: 1

## Supplementary mixed model (random intercept per participant)
Covariates: robot_experience
```
                    Coef. Std.Err.      z  P>|z|  [0.025 0.975]
Intercept           2.990    0.377  7.941  0.000   2.252  3.729
C(distance)[T.1.3]  0.133    0.165  0.809  0.418  -0.190  0.456
robot_experience    0.103    0.110  0.935  0.350  -0.113  0.319
Group Var           0.375    0.456                             
```

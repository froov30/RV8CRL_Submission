Workspace sample: 100,000 uniform joint vectors (seed 0).

| Set | Share of samples within 5° (shoulder: 2 cm) | median s_min there | median s_min elsewhere |
|---|---|---|---|
| wrist (q5 = 0) | 4.21 % | 0.0079 | 0.1017 |
| elbow stretched (q3 = 0.209) | 6.15 % | 0.0068 | 0.1046 |
| shoulder (wrist centre on J1 axis) | 2.18 % | 0.0055 | 0.0988 |

Median Yoshikawa w = |det J| over the sample: 0.0311; 10th percentile of s_min: 0.0117.

Planning calls joined: 24,000 (all planners, default configuration).

| Goal s_min decile | s_min range | Failure rate % | Calls |
|---|---|---|---|
| 1 | 0.002–0.039 | 7.6 | 2400 |
| 2 | 0.039–0.100 | 11.0 | 2400 |
| 3 | 0.100–0.146 | 6.5 | 2400 |
| 4 | 0.146–0.186 | 32.8 | 2400 |
| 5 | 0.186–0.236 | 24.4 | 2400 |
| 6 | 0.236–0.258 | 56.2 | 2400 |
| 7 | 0.258–0.272 | 69.4 | 2400 |
| 8 | 0.272–0.286 | 67.6 | 2400 |
| 9 | 0.286–0.294 | 83.5 | 2400 |
| 10 | 0.294–0.312 | 59.9 | 2400 |

| Goal near | Share of failed calls % | Share of all calls % | Queries |
|---|---|---|---|
| wrist singularity (|q5| < 5°) | 0.0 | 1.3 | 2 |
| stretched elbow (5°) | 0.0 | 1.3 | 2 |
| J1 axis (2 cm) | 0.0 | 0.0 | 0 |

Median goal s_min by tier: easy 0.106, hard 0.275, medium 0.238. Tier and manipulability are correlated, so the decile table above does not separate their effects.

![workspace](workspace.png)

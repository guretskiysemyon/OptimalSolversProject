


# Experimental Results and Analysis

The experiments evaluate two implemented deterministic solvers:

- `TDO` = `TwoDiscsOptimalSolver`
- `TSO` = `TwoSquareOptimalSolver`

The main metric is `total_path_length`, which is the sum of the distances traveled by both robots. I also use path stretch:

$\text{stretch} = \frac{\text{total path length}}{\text{direct path length}}$

where `direct_path_length` is the sum of the two straight-line start-to-goal distances. A stretch of `1.0` means that the motion has the same length as the direct lower bound.

For stretch-only analysis, the trivial families should not dominate the conclusion. For discs, `case 1` always has stretch `1.0`. For squares, the `easy` case also always has stretch `1.0`. These cases are useful as correctness checks, but they should not be counted as meaningful evidence for hard geometric behavior. The important stretch analysis is therefore focused on the non-trivial families: `case 2` and `case 3` for discs, and `multi` and `nested` for squares.

---

## 1. Comparison with Sampling-Based Solvers

The deterministic optimal solvers were compared with `BiRRT`, `dRRT*`, and `PRM`. For each scene and each sampling-based solver, the best valid run was used. The deterministic solver has one run per scene.

---

## 1.1 Disc Solver Results

### Disc Solver Summary

| Solver | Scenes with a valid result | Mean best total | Median best total | Mean best stretch | Mean best makespan | Mean runtime (s) | Scene wins on total |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `BiRRT` | 9/9 | 26.296 | 19.271 | 1.676 | 17.429 | 32.581 | 0 |
| `dRRT*` | 9/9 | 17.962 | 12.778 | 1.159 | 12.444 | 66.166 | 0 |
| `PRM` | 9/9 | 17.968 | 13.758 | 1.182 | 12.876 | 36.471 | 0 |
| `TDO` | 9/9 | 15.826 | 11.426 | 1.015 | 15.826 | 0.025 | 9 |

`TDO` wins all 9 disc scenes by total path length. It is also much faster than the sampling-based solvers. The mean runtime is `0.025s`, while the baselines take tens of seconds. The trade-off is makespan: the returned motion is mostly sequential, so it is longer in time even when it is shorter in total distance.

### Disc Case Patterns

| Case family | Scenes | TDO mean stretch | Mean gain vs best other | Closest competing family | Mean makespan gap |
| --- | ---: | ---: | ---: | --- | ---: |
| `CASE_1A` | 1 | 1.000 | 6.3% shorter | PRM | 29.2% longer |
| `CASE_2A` | 2 | 1.023 | 8.0% shorter | split between dRRT* and PRM | 43.4% longer |
| `CASE_2B` | 2 | 1.017 | 11.8% shorter | PRM | 45.8% longer |
| `CASE_3A` | 2 | 1.015 | 14.6% shorter | dRRT* | 15.1% longer |
| `CASE_3B` | 2 | 1.014 | 11.5% shorter | dRRT* | 7.0% longer |

The smallest gain appears in `CASE_1A`, which is expected because this is the easiest geometry. The strongest path-length separation appears in `CASE_3A`, where `TDO` is `14.6%` shorter on average than the best competing solver while staying close to the lower bound. `CASE_2A` and `CASE_2B` have the largest makespan gaps, so their weakness is scheduling, not path quality.

### Disc Scene-by-Scene Best Results

| Scene | Case / Zone | Direct lower bound | BiRRT best total | dRRT* best total | PRM best total | TDO total | TDO stretch | Best other solver | TDO gain vs best other |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |
| `case_2_zone_3_2.json` | `CASE_2B / ZONE3` | 17.535 | 27.678 | 20.986 | 20.150 | 18.038 | 1.029 | PRM | 10.5% shorter |
| `case_3_zone_3.json` | `CASE_3A / ZONE3` | 11.281 | 18.737 | 12.778 | 13.758 | 11.426 | 1.013 | dRRT* | 10.6% shorter |
| `case_3_zone_1.json` | `CASE_3A / ZONE1` | 11.456 | 18.301 | 14.308 | 14.418 | 11.642 | 1.016 | dRRT* | 18.6% shorter |
| `case_2_zone_3_1.json` | `CASE_2A / ZONE3` | 17.121 | 26.152 | 19.113 | 19.165 | 17.413 | 1.017 | dRRT* | 8.9% shorter |
| `case_3_zone_4_1.json` | `CASE_3B / ZONE4` | 10.832 | 20.323 | 12.512 | 13.513 | 11.018 | 1.017 | dRRT* | 11.9% shorter |
| `case_3_zone_4_2.json` | `CASE_3B / ZONE4` | 10.220 | 19.271 | 11.630 | 13.427 | 10.337 | 1.011 | dRRT* | 11.1% shorter |
| `case_1_zone_undefined.json` | `CASE_1A / UNDEFINED` | 48.573 | 84.474 | 54.389 | 51.864 | 48.573 | 1.000 | PRM | 6.3% shorter |
| `case_2_zone_4.json` | `CASE_2B / ZONE4` | 4.700 | 7.933 | 5.461 | 5.445 | 4.728 | 1.006 | PRM | 13.2% shorter |
| `case_2_zone_3_3.json` | `CASE_2A / ZONE3` | 9.000 | 13.790 | 10.481 | 9.974 | 9.260 | 1.029 | PRM | 7.2% shorter |

### Disc Makespan Snapshot

| Scene | TDO makespan | Best competing makespan | Gap |
| --- | ---: | ---: | ---: |
| `case_2_zone_3_2.json` | 18.038 | 12.185 | 48.0% longer |
| `case_3_zone_3.json` | 11.426 | 9.804 | 16.5% longer |
| `case_3_zone_1.json` | 11.642 | 10.244 | 13.6% longer |
| `case_2_zone_3_1.json` | 17.413 | 11.344 | 53.5% longer |
| `case_3_zone_4_1.json` | 11.018 | 9.873 | 11.6% longer |
| `case_3_zone_4_2.json` | 10.337 | 10.101 | 2.3% longer |
| `case_1_zone_undefined.json` | 48.573 | 37.606 | 29.2% longer |
| `case_2_zone_4.json` | 4.728 | 3.293 | 43.6% longer |
| `case_2_zone_3_3.json` | 9.260 | 6.943 | 33.4% longer |

The makespan table shows the main limitation of the deterministic solver. `TDO` optimizes total path length, not temporal overlap. In several case-2 scenes, the total path is short, but the motion is sequential enough that the competing solvers finish earlier in time.


# 2. Random-Scene Stretch Analysis

## 2.1 Random Disc Scenes

The random disc stretch analysis contains only the non-trivial cases: `case 2` and `case 3`.

### Random Disc Stretch Distribution

| Stretch band   | Runs | Share |
| -------------- | ---: | ----: |
| `(1.0, 1.01]`  |   24 | 80.0% |
| `(1.01, 1.03]` |    6 | 20.0% |
| `> 1.03`       |    0 |  0.0% |

### Random Disc Family Patterns

| Family | Runs | Mean stretch | Median stretch | Max stretch | Mean extra path length |
| --- | ---: | ---: | ---: | ---: | ---: |
| `case 2` | 20 | 1.006 | 1.003 | 1.024 | 0.352 |
| `case 3` | 10 | 1.000 | 1.000 | 1.001 | 0.033 |

### Random Disc Zone Snapshot

| Family | Zone mix |
| --- | --- |
| `case 2` | `ZONE1 = 3`, `ZONE2 = 3`, `ZONE3 = 13`, `ZONE4 = 1` |
| `case 3` | `ZONE1 = 5`, `ZONE2 = 3`, `ZONE3 = 1`, `ZONE4 = 1` |

### Random Disc Highest-Stretch Runs

| Scene | Case | Zone | Stretch | Direct path | Total path | Extra path |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| `crossing/disc_scene_056.json` | `case 2` | `ZONE3` | 1.024 | 54.544 | 55.873 | 1.330 |
| `tight/disc_scene_094.json` | `case 2` | `ZONE2` | 1.016 | 60.509 | 61.480 | 0.971 |
| `tight/disc_scene_096.json` | `case 2` | `ZONE1` | 1.016 | 60.499 | 61.444 | 0.945 |
| `crossing/disc_scene_067.json` | `case 2` | `ZONE3` | 1.014 | 55.561 | 56.319 | 0.758 |
| `tight/disc_scene_089.json` | `case 2` | `ZONE3` | 1.013 | 60.472 | 61.276 | 0.805 |
| `crossing/disc_scene_059.json` | `case 2` | `ZONE3` | 1.010 | 65.674 | 66.344 | 0.670 |

### Random Disc Interpretation

The non-trivial random disc scenes stay very close to the direct lower bound. `case 2` is the only family with a visible detour tail, with mean stretch `1.006` and maximum stretch `1.024`. `case 3` is almost direct, with maximum stretch only `1.001`. The largest stretch examples all come from `case 2`, mostly from `ZONE3`.

---

## 2.2 Random Square Scenes

The random square stretch analysis contains only the non-trivial cases: `multi` and `nested`.

### Random Square Stretch Distribution

| Stretch band | Runs | Share |
| --- | ---: | ---: |
| `(1.0, 1.01]` | 27 | 67.5% |
| `(1.01, 1.03]` | 9 | 22.5% |
| `(1.03, 1.05]` | 3 | 7.5% |
| `> 1.05` | 1 | 2.5% |

### Random Square Family Patterns

| Family | Runs | Mean stretch | Median stretch | Max stretch | Mean extra path length |
| --- | ---: | ---: | ---: | ---: | ---: |
| `multi` | 30 | 1.014 | 1.008 | 1.078 | 0.647 |
| `nested` | 10 | 1.004 | 1.003 | 1.011 | 0.291 |

### Random Square Zone Snapshot

| Family | Zone mix |
| --- | --- |
| `multi` | `ZONE1 = 6`, `ZONE2 = 4`, `ZONE3 = 19`, `ZONE4 = 1` |
| `nested` | `ZONE1 = 2`, `ZONE2 = 3`, `ZONE3 = 2`, `ZONE4 = 3` |

### Random Square Highest-Stretch Runs

| Scene | Case | Zone | Stretch | Direct path | Total path | Extra path |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| `crossing/square_scene_065.json` | `multi` | `ZONE3` | 1.078 | 39.203 | 42.250 | 3.046 |
| `tight/square_scene_074.json` | `multi` | `ZONE2` | 1.049 | 68.134 | 71.461 | 3.327 |
| `crossing/square_scene_066.json` | `multi` | `ZONE3` | 1.034 | 38.141 | 39.420 | 1.279 |
| `tight/square_scene_087.json` | `multi` | `ZONE3` | 1.031 | 26.626 | 27.443 | 0.817 |
| `tight/square_scene_092.json` | `multi` | `ZONE3` | 1.029 | 32.348 | 33.293 | 0.945 |
| `tight/square_scene_089.json` | `multi` | `ZONE3` | 1.028 | 36.206 | 37.205 | 0.999 |

### Random Square Interpretation

The square solver stays close to the direct lower bound, but the detour tail is larger than for discs. The non-trivial random square scenes have a weighted mean stretch of about `1.012`. The main source of stretch is the `multi` family, especially `ZONE3`. The nested random scenes are milder, with maximum stretch only `1.011`.

---

# 3. Main Conclusions

First, the path stretch is generally close to the direct lower bound. This is especially strong for discs: in random non-trivial disc scenes, the maximum stretch is only `1.024`. For squares, the stretch is also low, but the tail is larger because square geometry introduces edge and corner effects.

Second, in the stretch-only experiments, the meaningful cases are `case 2` and `case 3` for discs, and `multi` and `nested` for squares. These are the cases where robot interaction actually forces a detour. 
An additional but mostly minor observation is that about 80% of all random scenes that I generated were `case 1` or `easy` cases. Since both solvers are optimal, this does not matter much, but it does mean that in about 80% of the scenes we get the trivial shortest possible path.

Third, the main weakness is makespan, not total path length. The deterministic solvers produce near-optimal geometric traces, but the schedules are mostly sequential. Sampling-based solvers sometimes achieve shorter completion time by moving both robots in parallel. The articles note that such a parametrization is possible, but I could not implement it within the time I had for this project.

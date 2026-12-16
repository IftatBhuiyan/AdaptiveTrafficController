# Learned controllers and heavier traffic (run Dec 13, 2026)

Same code, SUMO 1.27.1 and compare_controllers.py as the fresh test (results/fresh).
Learned models are Iftat's, unchanged (branch iftat/neighborhood-ml-controller, commit 2d1f954).
Each run took 13-27 minutes, so only part of the plan finished in this session.

## Learned controllers (results/ml-fresh), seeds 1001-1003
Vehicle-hours 4:00-6:30 PM (lower is better); gridlock = more than 100 cars stopped over 3 min at 6:30 PM.

| Seed | Fixed-time | Group (ours) | ml-local | ml-neighborhood |
|---|---|---|---|---|
| 1001 | 7,473.6 | 6,878.8 | 8,717.0 (gridlock) | 7,668.4 |
| 1002 | 9,537.5 (gridlock) | 6,918.3 | 7,729.1 | 7,521.4 |
| 1003 | 8,101.2 (gridlock) | 6,982.7 | 7,408.1 | 7,640.4 |

Off-ramp cars 4-6 PM: fixed-time 1,306 / 733 / 1,170; group 1,407 / 1,387 / 1,387;
ml-local 577 / 812 / 857; ml-neighborhood 719 / 688 / 650.

## Heavier traffic (results/heavy): all demand x1.2 (--scale 1.2), seeds 1001-1003

| Seed | Fixed-time | Group (ours) |
|---|---|---|
| 1001 | 11,115.5 (gridlock, 682 stuck) | 10,160.8 (0 stuck at 6:30) |
| 1002 | 11,314.1 (gridlock, 180 stuck) | 10,142.7 (0 stuck at 6:30) |
| 1003 | 15,869.3 (gridlock, 1,328 stuck) | not finished (run stopped by the 2-hour job limit) |

Off-ramp cars 4-6 PM: fixed-time 1,235 / 1,249 / 200; group 1,346 / 1,222.

Not yet run: learned controllers on seeds 1004-1020; heavier traffic on seeds 1003-1020 for the group controller.

How to re-run (from simulation/baseline-v2):

    python compare_controllers.py --policy ml-local --seed 1004 --json results/ml-fresh/ml-local_1004.json
    python compare_controllers.py --policy group --seed 1003 --scale 1.2 --json results/heavy/group_1003.json

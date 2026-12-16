# Fresh test (written before any run)

Seeds 1001-1020: never used for tuning our controllers, and outside every seed
the learned models were trained, validated or tested on (101-126, 201-213, and
3, 5, 7, 11, 13, 21, 42, 99). Code frozen as committed on Dec 1 (group_controller.py,
LOOP_FULL = 0.35); no changes between runs. Same SUMO 1.27.1, same Linux machine,
same compare_controllers.py for every policy.

Policies: webster (fixed-time), group (controller 1 v5.2), ml-local, ml-neighborhood.

## Results (all 20 evenings, run Dec 7, 2026)

Total time cars spent in the system 4:00-6:30 PM (vehicle-hours, incl. cars waiting to enter; lower is better).

- Controller 1 v5.2 (group) is lower than fixed-time on 20 of 20 evenings
  (exact two-sided sign test p = 2 / 2^20, about 0.000002).
- Median 6,924 vs 7,740 vehicle-hours (-10.5%); per evening -6.1% to -37.2%.
- Gridlock at 6:30 PM (more than 100 cars stopped over 3 minutes): fixed-time 5 of 20, v5.2 0 of 20.
- Off-ramp cars 4-6 PM: v5.2 1,330-1,428 on every evening, more than fixed-time (391-1,327) on all 20.
- No teleports; junction collision reports 338 (v5.2) vs 502 (fixed-time).

| Seed | Fixed-time | v5.2 | Change | Fixed-time gridlock |
|---|---|---|---|---|
| 1001 | 7,473.6 | 6,878.8 | -8.0% | no |
| 1002 | 9,537.5 | 6,918.3 | -27.5% | yes |
| 1003 | 8,101.2 | 6,982.7 | -13.8% | yes |
| 1004 | 7,989.2 | 6,969.1 | -12.8% | no |
| 1005 | 7,404.4 | 6,888.0 | -7.0% | no |
| 1006 | 7,549.4 | 7,087.4 | -6.1% | no |
| 1007 | 11,049.7 | 6,940.6 | -37.2% | yes |
| 1008 | 7,644.3 | 6,913.7 | -9.6% | no |
| 1009 | 7,547.1 | 7,047.5 | -6.6% | no |
| 1010 | 7,849.0 | 6,763.4 | -13.8% | no |
| 1011 | 7,793.5 | 6,982.4 | -10.4% | no |
| 1012 | 7,733.2 | 6,843.3 | -11.5% | no |
| 1013 | 7,916.7 | 7,041.4 | -11.1% | yes |
| 1014 | 7,615.5 | 6,956.9 | -8.6% | no |
| 1015 | 7,745.8 | 6,821.1 | -11.9% | no |
| 1016 | 7,653.3 | 6,846.6 | -10.5% | no |
| 1017 | 7,824.8 | 6,875.2 | -12.1% | yes |
| 1018 | 7,650.7 | 6,910.8 | -9.7% | no |
| 1019 | 7,886.2 | 7,034.5 | -10.8% | no |
| 1020 | 7,688.3 | 6,930.3 | -9.9% | no |

How to re-run one evening (from simulation/baseline-v2):

    python compare_controllers.py --policy group --seed 1001 --json results/fresh/group_1001.json
    python compare_controllers.py --policy webster --seed 1001 --json results/fresh/webster_1001.json

# Controller 1 v5: signals A–D as one group

Code: `simulation/group_controller.py` (tests: `simulation/test_group_controller.py`, 9 tests).
Runner: `simulation/baseline-v2/compare_controllers.py --policy group --seed N`.

## Why

The four interchange signals (A: the junction under I-278, B/C: Astoria Blvd / 31st St N and S,
D: the signal next to Astoria Blvd / 33rd St) are joined by roads that hold 3–4 cars.

In the Webster fixed-time plan their cycles are **120 s, 63 s, 63 s and 67 s, all with offset 0**.
Because the cycles differ, the signals' relative timing drifts every cycle: in some cycles a
green sends cars into a 3–4-car road while the signal at its far end is red, the road fills,
and the signal behind it is blocked. This is why adjusting any one of them on its own
(controller 1 v1–v3) locked the loop, and freezing them on the plan (v4) only avoided the lock
by giving up most of the gain.

## What it does

Adapted from Do, Chen & Chang (2022), who set the cycle, splits and offsets of an interchange's
two signals together, with queue storage limits on the short link between them:

1. **One shared period.** A keeps its 120 s cycle; B, C and D run 60 s cycles (two per period).
   Yellow and all-red stay as planned; green times are scaled to fit.
2. **Offsets** chosen once, before the evening, to minimise the seconds per period in which a
   3–4-car road is fed while its exit is red (weighted by 1 / road capacity).
3. **Splits re-decided every cycle**: each green gets time in proportion to the largest queue its
   lanes built up while red in the last cycle, within 70–130 % of its plan share, at least 5 s.
   The cycle total stays fixed, so the offsets keep holding.
4. **Loop guard**: when the 3–4-car roads inside the group are more than 35 % full (queued cars /
   room), a green that only lets cars *into* the loop from outside (and lets none out) ends after
   5 s, and its time goes to the next green.
5. **Storage gate**: a green whose queued cars all lead to a full road ends early (two checks in
   a row, 4 s), and its unused time goes to the next green in the same cycle.
6. **Grid correction**: a cycle that starts late or early against its grid is shortened or
   lengthened by up to 8 s (16 s in the first 20 minutes after the 4:00 PM takeover).

Every other signal keeps controller 1's plan-anchored rules (v4).

## Tuning (seed 1, not one of the 8 test evenings)

| Version | Vehicle-hours 4:00–6:30 | Trips finished | Gridlock at 6:30 |
|---|---|---|---|
| Fixed-time (Webster) | 7,651 | 11,604 | no |
| Group, A at 120 s, B–D at 60 s | 7,006 | 11,935 | no |
| Group, all four at 60 s | 10,205 | 8,303 | yes |

Shorter cycles at A cost too much capacity there, so the 120 s / 60 s version is used.

## Versions tried (the failures)

| Version | What changed | Result |
|---|---|---|
| v5 | shared period, offsets, adaptive splits, storage gate | fixed both lockup evenings (11, 21) but locked on 3, 5, 7 and 42: each lock began with the short roads inside A–D full while the off-ramp was full |
| v5.1 | + loop guard at 50 % full | seed 42: lock moved from 5:40 to 6:12 PM |
| v5 at 134 s | longer shared period (B–D at 67 s, so D keeps its plan green) | seed 5 cleared, seed 42 locked at 5:45: rejected |
| v5 + drain extension | greens that empty a full loop may run 30 % longer | seed 42 cleared (7,164 veh-h); kept off (the earlier guard did better) |
| **v5.2** | loop guard at **35 %** full | seed 42 cleared all evening (6,934 veh-h, 0 cars stuck) — **used below** |

Tuning decisions used seed 1 (not a test evening) and seed 42 (a test evening), plus seed 5 for the
rejected 134 s test. Seeds 42 and 5 are therefore not fully clean tests; the planned 20–30 fresh
evenings are the real check.

## Results: 8 test evenings, all on the same Linux machine

Vehicle-hours in the system 4:00–6:30 PM, including cars waiting to enter the map (lower is better).
Fixed-time = `anchored-plan` (Webster plan on the same network file; identical to `webster` on 8 of 8).

| Controller | 3 | 5 | 7 | 11 | 13 | 21 | 42 | 99 | median | gridlock at 6:30 |
|---|---|---|---|---|---|---|---|---|---|---|
| Fixed-time (Webster) | 7,898 | 7,512 | 7,832 | 10,508 | 7,610 | 9,668 | 7,857 | 7,800 | 7,844 | 2 of 8 |
| Controller 1 v4: A–D frozen | 7,700 | 7,759 | 7,646 | 7,977 | 7,492 | 7,812 | 7,640 | 7,573 | 7,673 | 2 of 8 |
| **Controller 1 v5.2: A–D as a group** | 6,985 | 7,042 | 6,989 | 6,885 | 7,011 | 6,902 | 6,934 | 6,789 | **6,960** | **0 of 8** |

- v5.2 has fewer vehicle-hours than fixed-time on 8 of 8 evenings (exact sign test p = 0.008),
  6–13 % on normal evenings and 29–35 % on the two where fixed-time locks.
- It finishes more trips (11,871–12,028 vs 8,175–11,682) and lets **more** off-ramp cars through
  on every evening (1,341–1,457 vs 510–1,309 from 4 to 6 PM), so it does not avoid gridlock by
  holding the ramp back.
- Mean delay of finished trips is lower (221–236 s vs 307–337 s on normal evenings). On 11 and 21
  fixed-time's delay looks low only because the trips stuck in the lock never finish.
- Junction collision reports (SUMO's `--collision.check-junctions`, which also occur under the
  unmodified fixed-time plan): 134 in total vs 168 for fixed-time; no teleports in any run.
- Tuning evening (seed 1): 6,972 vs 7,651 veh-h, no gridlock.

Each result file (`results/group_N.json`) also has the queue on the A–D short roads, the off-ramp
and 28th Ave every minute (`halted_by_minute`), and the longest queues by road every 15 minutes.

## Learned controllers on the same machine (first 4 evenings)

Iftat's frozen models, his code unchanged, run through `compare_controllers.py` on the same Linux
machine (they control from 3:45 PM, as in his runner; every policy is scored from 4:00 PM).

| Evening | Fixed-time | Learned, own intersection | Learned, + nearby blocks | v5.2 group |
|---|---|---|---|---|
| 3 | 7,898 | 7,466 (gridlock at 6:30) | 7,620 | 6,985 |
| 11 | 10,508 (gridlock) | 7,480 | 7,712 | 6,885 |
| 21 | 9,668 (gridlock) | 7,576 | 7,742 | 6,902 |
| 42 | 7,857 | 7,705 | 7,635 | 6,934 |

Off-ramp cars 4–6 PM: learned 613–815, group 1,360–1,457, fixed-time 510–1,291. The learned
controllers avoid most gridlock partly by holding the ramp back. On this machine the
own-intersection model locks on seed 3 and clears seed 42 (on Iftat's Mac it locked on 42).
The other four evenings (5, 7, 13, 99) are still to run.

## Files

- `simulation/group_controller.py`, `simulation/test_group_controller.py` (12 tests:
  `cd simulation && python -m unittest test_group_controller`)
- `compare_controllers.py`: new policies `group` (this controller), `group60` (rejected all-60 s
  version), `anchored-plan` (Webster on the controllers' network file), `ml-local` /
  `ml-neighborhood` (Iftat's frozen models, his code unchanged; needs his branch merged or
  `ML_CODE=<path to his simulation folder>`). Results now also log queues every minute on the
  A–D short roads, the off-ramp and 28th Ave, and the longest queues every 15 minutes.
  Tuning hook: `GROUP_TUNING='{"LOOP_FULL": 0.35}'`.
- `results/group_N.json` (8 test evenings), `results/group-tuning/` (seed 1),
  `results/group-versions/` (v5, v5.1, 134 s and drain-extension runs).
- `make_group_charts.py` → `group_vehicle_hours.png`, `group_versions_seed42.png`, `group_results.md`.

## Still open

- Fresh evenings: 20–30 new seeds, one machine, pinned SUMO 1.27.1 (seeds 42 and 5 were looked at
  while tuning).
- The learned controllers on evenings 5, 7, 13 and 99 (same commands).
- Higher demand: does the loop guard still hold when ramp demand rises?


"""Group controller for A-D: split fitting, cycle grid, storage gate and offsets, with no SUMO."""
from collections import defaultdict
from types import SimpleNamespace
import unittest

from adaptive_controller import Movement
from anchored_controller import AnchoredController
from group_controller import GroupController, MINIMUM_GREEN, MAX_CORRECTION

# Two signals: "u" (120 s cycle) feeds a 3-car road into "d" (60 s cycle).
U = ((50.0, "GGrr"), (4.0, "yyrr"), (2.0, "rrrr"), (60.0, "rrGG"), (4.0, "rryy"))
D = ((26.0, "GGrr"), (4.0, "yyrr"), (26.0, "rrGG"), (4.0, "rryy"))


def make(queue=None, room=None):
    calls = []
    lights = SimpleNamespace(setPhaseDuration=lambda key, value: calls.append((key, "duration", value)),
                             setPhase=lambda key, value: calls.append((key, "phase", value)))
    a = AnchoredController.__new__(AnchoredController)
    a.api, a.mode = SimpleNamespace(trafficlight=lights), "fixed"
    a.ids = ["d", "u"]
    a.phases = {"u": U, "d": D}
    a.movements = {"u": (Movement("u_in", "link", 0, "s"), Movement("u_in", "link", 1, "s"),
                         Movement("u_side", "away", 2, "s"), Movement("u_side", "away", 3, "r")),
                   "d": (Movement("link", "out", 0, "s"), Movement("link", "out", 1, "l"),
                         Movement("d_side", "out2", 2, "s"), Movement("d_side", "out2", 3, "r"))}
    a.exit_of = {"link": "link", "away": "away", "out": "out", "out2": "out2"}
    a.queue = {"u_in": 0, "u_side": 0, "link": 0, "d_side": 0, **(queue or {})}
    a.arriving, a.occupancy = defaultdict(int), defaultdict(float)
    a.room = {"link": 3, "away": 10, "out": 10, "out2": 10, **(room or {})}
    a.topology = SimpleNamespace(capacities={"link": 3.0})
    a.blocked_ticks, a.adjustments = defaultdict(int), defaultdict(int)
    a.by_signal = defaultdict(lambda: defaultdict(int))
    a.reasons, a.decisions, a.plan_locked = {}, 0, {"u", "d"}
    a.last_tick = 0.0
    g = GroupController.__new__(GroupController)
    g.anchored, g.api, g.mode = a, a.api, "group"
    g.adaptive = g.gate = True
    g.guard = True
    g.loop_lanes = {"link"}
    g.group = ["d", "u"]
    g.cycle = {"u": 120.0, "d": 60.0}
    g.plan = {"u": [d for d, _ in U], "d": [d for d, _ in D]}
    g.links = [("u", "d", [0, 1], [0, 1], 3.0)]
    g.offset = {"u": 0.0, "d": 0.0}
    g.durations = {k: list(v) for k, v in g.plan.items()}
    g.phase, g.started, g.cycle_start = {}, {}, {}
    g.red_queue = {k: defaultdict(int) for k in g.group}
    g.bonus, g.blocked = defaultdict(float), defaultdict(int)
    g.last_tick, g.active_since = -1e9, 0.0
    g.own_adjustments = defaultdict(int)
    return g, calls


class Splits(unittest.TestCase):
    def test_equal_demand_keeps_the_plan(self):
        out = GroupController.fit({0: 26.0, 2: 26.0}, {0: 26.0, 2: 26.0}, 52.0)
        self.assertEqual(out, {0: 26.0, 2: 26.0})

    def test_busier_green_gets_more_but_stays_within_130_percent(self):
        out = GroupController.fit({0: 26.0 * 100, 2: 26.0}, {0: 26.0, 2: 26.0}, 52.0)
        self.assertAlmostEqual(out[0], 33.8, places=1)
        self.assertAlmostEqual(out[0] + out[2], 52.0, places=1)

    def test_minimum_green_holds(self):
        out = GroupController.fit({0: 1.0, 2: 1000.0}, {0: 6.0, 2: 46.0}, 52.0)
        self.assertGreaterEqual(out[0], MINIMUM_GREEN)


class Cycle(unittest.TestCase):
    def test_cycle_total_stays_fixed_so_offsets_hold(self):
        g, _ = make()
        g.red_queue["d"][0], g.red_queue["d"][2] = 6, 1
        g.new_cycle("d", 60.0)  # on its grid
        self.assertAlmostEqual(sum(g.durations["d"]), 60.0, places=1)
        self.assertGreater(g.durations["d"][0], g.durations["d"][2])

    def test_late_cycle_is_shortened_to_get_back_on_its_grid(self):
        g, _ = make()
        g.active_since = -10000.0
        g.new_cycle("d", 65.0)  # 5 s late
        self.assertAlmostEqual(sum(g.durations["d"]), 55.0, delta=.3)

    def test_correction_is_bounded(self):
        g, _ = make()
        g.active_since = -10000.0
        g.new_cycle("d", 85.0)  # 25 s late
        self.assertAlmostEqual(sum(g.durations["d"]), 60.0 - MAX_CORRECTION, places=1)


class StorageGate(unittest.TestCase):
    def _run(self, room):
        g, calls = make(queue={"u_in": 3}, room={"link": room})
        c = SimpleNamespace(TL_CURRENT_PHASE=0, TL_NEXT_SWITCH=1)
        g.anchored.constants = c
        g.anchored.step = lambda now: None
        g.anchored.observe = lambda: None
        rows = {"u": {0: 0, 1: 40.0}, "d": {0: 0, 1: 30.0}}
        g.api.trafficlight.getAllSubscriptionResults = lambda: rows
        g.step(0.0)
        calls.clear()
        for now in (6.0, 8.0, 10.0):
            g.anchored.last_tick = now
            g.step(now)
        return g, calls

    def test_green_into_a_full_short_road_ends_and_its_time_moves_on(self):
        g, calls = self._run(room=0)
        self.assertIn(("u", "duration", 0), calls)
        self.assertEqual(g.adjustments["storage_gate"], 1)
        self.assertGreater(g.bonus["u"], 0)

    def test_green_with_room_ahead_keeps_running(self):
        g, calls = self._run(room=2)
        self.assertNotIn(("u", "duration", 0), calls)


class LoopGuard(unittest.TestCase):
    def _run(self, link_queue):
        g, calls = make(queue={"u_in": 3, "link": link_queue}, room={"link": 3})
        c = SimpleNamespace(TL_CURRENT_PHASE=0, TL_NEXT_SWITCH=1)
        g.anchored.constants = c
        g.anchored.step = lambda now: None
        g.anchored.observe = lambda: None
        rows = {"u": {0: 0, 1: 40.0}, "d": {0: 3, 1: 30.0}}  # d is on its other green, so "link" waits
        g.api.trafficlight.getAllSubscriptionResults = lambda: rows
        g.step(0.0)
        calls.clear()
        g.anchored.last_tick = 6.0
        g.step(6.0)
        return g, calls

    def test_entry_green_ends_when_the_loop_is_full(self):
        g, calls = self._run(link_queue=2)  # 2 of 3 cars: 67% full
        self.assertIn(("u", "duration", 0), calls)
        self.assertEqual(g.adjustments["loop_guard"], 1)

    def test_entry_green_runs_while_the_loop_has_room(self):
        g, calls = self._run(link_queue=1)  # 33% full
        self.assertNotIn(("u", "duration", 0), calls)


class DrainExtension(unittest.TestCase):
    def test_green_that_empties_a_full_loop_runs_longer(self):
        import group_controller as gc
        old = gc.DRAIN_EXTENSION
        gc.DRAIN_EXTENSION = .3
        try:
            g, calls = make(queue={"link": 2}, room={"out": 10})
            c = SimpleNamespace(TL_CURRENT_PHASE=0, TL_NEXT_SWITCH=1)
            g.anchored.constants = c
            g.anchored.step = lambda now: None
            g.anchored.observe = lambda: None
            rows = {"u": {0: 3, 1: 99.0}, "d": {0: 0, 1: 0.0}}
            g.api.trafficlight.getAllSubscriptionResults = lambda: rows
            g.step(0.0)
            calls.clear()
            rows["d"][1] = 20.0  # 20 s into a 26 s green, 0 s left
            g.anchored.last_tick = 20.0
            g.step(20.0)
            self.assertIn(("d", "duration", 4.0), calls)
            self.assertEqual(g.adjustments["drain_extension"], 1)
        finally:
            gc.DRAIN_EXTENSION = old


class Offsets(unittest.TestCase):
    def test_offset_search_lines_up_feed_and_exit_greens(self):
        g, _ = make()
        before = g.spill({"u": 0.0, "d": 30.0})
        best = g.choose_offsets()
        self.assertLessEqual(g.group_spill, before)
        self.assertEqual(best["u"], 0.0)


if __name__ == "__main__":
    unittest.main()

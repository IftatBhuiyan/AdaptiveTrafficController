"""Group control of the interchange signals A-D, on top of the plan-anchored controller.

Why: the four signals at the I-278 interchange (the junction under the
highway, Astoria Blvd / 31st St N and S, and the signal next to Astoria Blvd /
33rd St) are joined by roads that hold 3-4 cars. In the Webster plan they run
cycles of 120, 63, 63 and 67 s, all with offset 0, so their relative timing
drifts every cycle: some cycles a green feeds a 3-4-car road while the signal
at its far end is red, the road fills, and the signal behind it is blocked.
Adjusting any one of them on its own (anchored controller v1-v3) locked the
loop, and freezing them (v4) lost most of the gain.

What this controller does (adapted from Do, Chen & Chang 2022, who set cycle,
splits and offsets of an interchange's two signals together, with queue
storage limits on the short link between them):

1. One shared period. The junction under I-278 keeps its 120 s cycle; the
   other three run 60 s cycles (two per period). Yellow and all-red times stay
   as planned; the green times are scaled to fit.
2. Offsets chosen once, before the evening, so that a green feeding a short
   link overlaps the green at its far end: we minimise the seconds per period
   in which cars are sent into a 3-4-car road whose exit is red (weighted by
   1 / road capacity).
3. Splits re-decided every cycle. Each green gets time in proportion to the
   largest queue its lanes built up while red in the last cycle, within 70-130%
   of its planned share, at least MINIMUM_GREEN, and the cycle total stays
   fixed, so the offsets keep holding.
4. Storage gate: a green whose queued cars all lead to a full road ends early
   (two checks in a row), and its unused time goes to the next green in the
   same cycle.
5. Loop guard: when the 3-4-car roads inside the group are more than
   LOOP_FULL full (queued cars / room), a green that only lets cars into the
   loop from outside (and lets none out) ends after MINIMUM_GREEN, and its time
   goes to the next green. Without it, seed 42 filled all four sides at
   5:40 PM and locked (version 5 without the guard).
6. Drift correction: if a cycle starts late or early against its grid (after
   a storage-gate cut, or at the 4:00 PM takeover), the next cycle's greens
   are shortened or lengthened by up to MAX_CORRECTION s to get back.

Every other signal is run by the plan-anchored rules (anchored_controller.py).

Usage (compare_controllers.py --policy group):
    controller = GroupController(traci, "baseline-v2-webster.net.xml", mode="fixed")
    controller.mode = "group"   # from 4:00 PM
    controller.step(now)
"""
from collections import defaultdict

from anchored_controller import AnchoredController, is_green

GROUP_PERIOD = 120.0       # shared period; signals run cycles of this length or half of it
TICK = 2.0
MINIMUM_GREEN = 5.0
SPLIT_LOW, SPLIT_HIGH = .7, 1.3  # a green's share stays within these multiples of its plan share
MAX_CORRECTION = 8.0       # seconds per cycle used to bring a signal back onto its grid
TRAVEL = 2                 # seconds from leaving one signal to reaching the next one's stop line
BLOCKED_TICKS = 2
SHORT = 8.0                # links holding fewer cars than this count in the offset search
LOOP_FULL = .35            # share of the loop's room in use above which entry greens are cut short
DRAIN_EXTENSION = 0.0      # while the loop is that full, a green that lets cars out of it may run this share longer


def snap(x):
    return round(x * 5) / 5  # SUMO step is 0.2 s


class GroupController:
    def __init__(self, api, network, mode="group", settings=None, group=None, adaptive=True, gate=True, guard=True):
        kwargs = {} if settings is None else {"settings": settings}
        self.anchored = AnchoredController(api, network, "fixed", **kwargs)
        self.api, self.mode = api, mode
        self.adaptive, self.gate, self.guard = adaptive, gate, guard
        a = self.anchored
        self.group = sorted(group or a.plan_locked)
        self.cycle, self.plan = {}, {}
        for key in self.group:
            phases = a.phases[key]
            total = sum(d for d, _ in phases)
            cycle = GROUP_PERIOD if total > .75 * GROUP_PERIOD else GROUP_PERIOD / 2
            lost = sum(d for d, s in phases if not is_green(s))
            green = sum(d for d, s in phases if is_green(s))
            scale = (cycle - lost) / green
            self.cycle[key] = cycle
            self.plan[key] = [snap(d * scale) if is_green(s) else d for d, s in phases]
            # put any rounding remainder on the longest green
            rest = cycle - sum(self.plan[key])
            longest = max((i for i, (d, s) in enumerate(phases) if is_green(s)), key=lambda i: self.plan[key][i])
            self.plan[key][longest] = snap(self.plan[key][longest] + rest)
        self.links = self.find_links()
        self.loop_lanes = self.find_loop_lanes()
        self.offset = self.choose_offsets()
        self.durations = {key: list(self.plan[key]) for key in self.group}
        self.phase, self.started, self.cycle_start = {}, {}, {}
        self.red_queue = {key: defaultdict(int) for key in self.group}
        self.bonus = defaultdict(float)
        self.blocked = defaultdict(int)
        self.last_tick = -1e9
        self.active_since = None
        self.own_adjustments = defaultdict(int)

    @property
    def adjustments(self):
        return {**dict(self.anchored.adjustments), **dict(self.own_adjustments)}

    # --- setup ------------------------------------------------------------------
    def find_links(self):
        """Roads of fewer than SHORT cars from one group signal to another."""
        a, topo = self.anchored, self.anchored.topology
        node_of = {topo.edges[topo.lanes[m.incoming].edge][1]: key
                   for key in self.group for m in a.movements[key] if m.incoming in topo.lanes}
        links = []
        for down in self.group:
            for lane in {m.incoming for m in a.movements[down]}:
                path = topo.approaches.get(lane, (lane,))
                capacity = topo.capacities.get(lane, SHORT)
                if capacity >= SHORT or path[0] not in topo.lanes:
                    continue
                first_edge = topo.lanes[path[0]].edge
                up = node_of.get(topo.edges[first_edge][0])
                if not up or up == down:
                    continue
                feed = [m.index for m in a.movements[up] if m.outgoing in topo.lanes and topo.lanes[m.outgoing].edge == first_edge]
                serve = [m.index for m in a.movements[down] if m.incoming == lane]
                if feed and serve:
                    links.append((up, down, feed, serve, capacity))
        return links

    def find_loop_lanes(self):
        """Approach lanes of group signals that start at another group signal and hold < SHORT cars."""
        a, topo = self.anchored, self.anchored.topology
        node_of = {topo.edges[topo.lanes[m.incoming].edge][1]: key
                   for key in self.group for m in a.movements[key] if m.incoming in topo.lanes}
        lanes = set()
        for key in self.group:
            for m in a.movements[key]:
                path = topo.approaches.get(m.incoming, (m.incoming,))
                if topo.capacities.get(m.incoming, SHORT) >= SHORT or path[0] not in topo.lanes:
                    continue
                up = node_of.get(topo.edges[topo.lanes[path[0]].edge][0])
                if up and up != key:
                    lanes.add(m.incoming)
        return lanes

    def loop_fill(self):
        a = self.anchored
        room = sum(a.topology.capacities.get(lane, 1.0) for lane in self.loop_lanes)
        return sum(a.queue.get(lane, 0) for lane in self.loop_lanes) / room if room else 0.0

    def drains(self, key, state):
        """This green lets queued cars out of the loop."""
        a = self.anchored
        return any(state[m.index] in "gG" and m.incoming in self.loop_lanes and a.queue.get(m.incoming, 0) > 0
                   and a.exit_of.get(m.outgoing) not in self.loop_lanes for m in a.movements[key])

    def entry_only(self, key, state):
        """This green lets cars into the loop from outside and lets none out of it."""
        a = self.anchored
        entry = drain = False
        for m in a.movements[key]:
            if state[m.index] not in "gG":
                continue
            inside_from = m.incoming in self.loop_lanes
            inside_to = a.exit_of.get(m.outgoing) in self.loop_lanes
            if inside_from and not inside_to and a.queue.get(m.incoming, 0) > 0:
                drain = True
            if inside_to and not inside_from:
                entry = True
        return entry and not drain

    def timeline(self, key, durations, indices):
        """1-s samples over the period: True when any of these movements is green."""
        states, t = [], 0.0
        for (d, s), dur in zip(self.anchored.phases[key], durations):
            states.append((t, t + dur, any(s[i] in "gG" for i in indices)))
            t += dur
        cycle = self.cycle[key]
        out = []
        for second in range(int(GROUP_PERIOD)):
            x = (second + .5) % cycle
            out.append(next((g for start, end, g in states if start <= x < end), False))
        return out

    def spill(self, offsets):
        """Seconds per period in which a short link is fed while its exit is red, weighted by 1/capacity."""
        cost = 0.0
        n = int(GROUP_PERIOD)
        for up, down, feed, serve, capacity in self.links:
            f = self.timeline(up, self.plan[up], feed)
            s = self.timeline(down, self.plan[down], serve)
            ou, od = int(offsets[up]), int(offsets[down])
            for t in range(n):
                if f[(t - ou) % n] and not s[(t + TRAVEL - od) % n]:
                    cost += 1.0 / capacity
        return cost

    def choose_offsets(self):
        """Coordinate descent over 1-s offsets; the longest-cycle signal is the reference (offset 0)."""
        ref = max(self.group, key=lambda k: self.cycle[k])
        offsets = {key: 0.0 for key in self.group}
        for _ in range(3):
            for key in self.group:
                if key == ref:
                    continue
                best = min(range(int(self.cycle[key])), key=lambda o: (self.spill({**offsets, key: o}), o))
                offsets[key] = float(best)
        self.plan_spill = self.spill({k: 0.0 for k in self.group})
        self.group_spill = self.spill(offsets)
        return offsets

    # --- each cycle -------------------------------------------------------------
    def new_cycle(self, key, now):
        """Re-decide this cycle's greens: splits from last cycle's red queues, plus grid correction."""
        cycle = self.cycle[key]
        phases = self.anchored.phases[key]
        greens = [i for i, (d, s) in enumerate(phases) if is_green(s)]
        plan = self.plan[key]
        late = (now - self.offset[key]) % cycle
        if late > cycle / 2:
            late -= cycle
        limit = MAX_CORRECTION if self.active_since is None or now - self.active_since > 1200 else 2 * MAX_CORRECTION
        correction = max(-limit, min(limit, late))
        total = sum(plan[i] for i in greens) - correction
        demand = {i: self.red_queue[key].get(i, 0) for i in greens}
        if self.adaptive and sum(demand.values()) > 0:
            share = {i: plan[i] * (1 + demand[i]) for i in greens}
        else:
            share = {i: plan[i] for i in greens}
        durations = self.fit(share, {i: plan[i] for i in greens}, total)
        self.durations[key] = [durations.get(i, plan[i]) for i in range(len(phases))]
        self.red_queue[key] = defaultdict(int)
        if abs(correction) >= .2:
            self.own_adjustments["grid_correction"] += 1

    @staticmethod
    def fit(share, plan, total):
        """Scale shares to the total, keeping each within SPLIT_LOW-SPLIT_HIGH of its plan and >= MINIMUM_GREEN."""
        low = {i: max(MINIMUM_GREEN, min(plan[i], SPLIT_LOW * plan[i])) for i in plan}
        high = {i: max(low[i], SPLIT_HIGH * plan[i]) for i in plan}
        fixed, free = {}, dict(share)
        for _ in range(len(plan) + 1):
            room = total - sum(fixed.values())
            weight = sum(free.values()) or 1.0
            changed = False
            for i in list(free):
                x = room * free[i] / weight
                if x < low[i] or x > high[i]:
                    fixed[i] = low[i] if x < low[i] else high[i]
                    del free[i]
                    changed = True
            if not changed:
                break
        room = total - sum(fixed.values())
        weight = sum(free.values()) or 1.0
        out = {**fixed, **{i: room * free[i] / weight for i in free}}
        return {i: snap(max(MINIMUM_GREEN, x)) for i, x in out.items()}

    # --- every step ---------------------------------------------------------------
    def step(self, now, vehicles=None):
        a = self.anchored
        active = self.mode == "group"
        a.mode = "anchored" if active else "fixed"
        a.step(now)  # other signals: plan-anchored rules (the group is plan-locked there)
        if not active:
            return
        if self.active_since is None:
            self.active_since = now
        c = a.constants
        lights = self.api.trafficlight.getAllSubscriptionResults()
        tick = now + 1e-6 >= self.last_tick + TICK
        if tick:
            self.last_tick = now
            if a.last_tick != now:
                a.observe()
        for key in self.group:
            row = lights.get(key)
            if not row:
                continue
            phase = row[c.TL_CURRENT_PHASE]
            duration, state = a.phases[key][phase]
            if self.phase.get(key) != phase:
                self.phase[key], self.started[key] = phase, now
                if phase == 0:
                    self.new_cycle(key, now)
                    self.bonus[key] = 0.0
                if is_green(state):
                    target = self.durations[key][phase] + self.bonus[key]
                    self.bonus[key] = 0.0
                    self.api.trafficlight.setPhaseDuration(key, snap(target))
                continue
            if not tick:
                continue
            # remember the largest queue each green's lanes built up while red
            for i, (d, s) in enumerate(a.phases[key]):
                if is_green(s) and i != phase:
                    lanes = a.served(key, s) - a.served(key, state)
                    q = max((a.queue.get(l, 0) for l in lanes), default=0)
                    self.red_queue[key][i] = max(self.red_queue[key][i], q)
            if self.guard and is_green(state) and now - self.started[key] >= MINIMUM_GREEN \
                    and self.loop_fill() >= LOOP_FULL and self.entry_only(key, state):
                left = max(0.0, row[c.TL_NEXT_SWITCH] - now)
                if a.next_green(key, phase) > phase:
                    self.bonus[key] += left
                self.api.trafficlight.setPhaseDuration(key, 0)
                self.own_adjustments["loop_guard"] += 1
                continue
            if (self.guard and DRAIN_EXTENSION > 0 and is_green(state) and row[c.TL_NEXT_SWITCH] - now <= TICK + .5
                    and self.loop_fill() >= LOOP_FULL and self.drains(key, state)):
                elapsed = now - self.started[key]
                limit = (1 + DRAIN_EXTENSION) * self.durations[key][phase]
                if elapsed + 2 * TICK <= limit:
                    self.api.trafficlight.setPhaseDuration(key, 2 * TICK)
                    self.own_adjustments["drain_extension"] += 1
                    continue
            if self.gate and is_green(state):
                elapsed = now - self.started[key]
                served = a.served(key, state)
                if elapsed >= MINIMUM_GREEN and a.exits_full(key, state, served):
                    self.blocked[key] += 1
                    if self.blocked[key] >= BLOCKED_TICKS:
                        self.blocked[key] = 0
                        left = max(0.0, row[c.TL_NEXT_SWITCH] - now)
                        nxt = a.next_green(key, phase)
                        if nxt > phase:  # carry the time to the next green of this cycle
                            self.bonus[key] += left
                        self.api.trafficlight.setPhaseDuration(key, 0)
                        self.own_adjustments["storage_gate"] += 1
                else:
                    self.blocked[key] = 0

    def status(self):
        import group_controller as me
        return {"controller": "group", "mode": self.mode, "group": self.group,
                "tuning": {k: getattr(me, k) for k in ("GROUP_PERIOD", "LOOP_FULL", "DRAIN_EXTENSION", "SPLIT_LOW", "SPLIT_HIGH", "MAX_CORRECTION")},
                "guard": self.guard, "gate": self.gate, "adaptive": self.adaptive,
                "cycles": self.cycle, "offsets": self.offset,
                "spill_seconds_plan": round(self.plan_spill, 1), "spill_seconds_group": round(self.group_spill, 1),
                "links": [(u[:24], d[:24], round(cap, 1)) for u, d, _, _, cap in self.links]}

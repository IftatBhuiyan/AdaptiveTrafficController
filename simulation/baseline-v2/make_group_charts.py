#!/usr/bin/env python3
"""Charts and table for controller 1 v5.2 (signals A-D as a group); see GROUP_CONTROLLER.md.

Reads results/{webster,anchored,group,ml-local,ml-neighborhood}_N.json and
results/group-versions/*/group_42.json, writes group_vehicle_hours.png,
group_versions_seed42.png and group_results.md next to this script.
All runs come from compare_controllers.py on one Linux machine (SUMO 1.27.1).
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
SEEDS = [3, 5, 7, 11, 13, 21, 42, 99]
INK = "#141414"
LINES = [("webster", "Fixed-time (Webster)", "#141414", "o"),
         ("anchored", "Controller 1 v4: A–D frozen", "#2a78d6", "o"),
         ("group", "Controller 1 v5.2: A–D as a group", "#7b3fb8", "s"),
         ("ml-local", "Learned, own intersection", "#e06c1f", "o"),
         ("ml-neighborhood", "Learned, + nearby blocks", "#1aa37a", "o")]
VERSIONS = [(RES / "webster_42.json", "Fixed-time (Webster)", "#141414"),
            (RES / "group-versions" / "v5" / "group_42.json", "v5: A–D as a group, no loop guard", "#e06c1f"),
            (RES / "group-versions" / "v5.1" / "group_42.json", "v5.1: + loop guard at 50% full", "#d6609a"),
            (RES / "group_42.json", "v5.2: loop guard at 35% full", "#7b3fb8")]


def load(path):
    return json.loads(path.read_text()) if path.exists() else None


def style(ax, title, ylabel):
    ax.set_title(title, loc="left", color=INK)
    ax.set_ylabel(ylabel, color=INK)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.grid(axis="y", color="#e5e5e5", lw=.8)
    ax.tick_params(colors=INK)
    ax.legend(frameon=False, labelcolor=INK, fontsize=9, loc="upper left")


def main():
    rows = {(p, s): load(RES / f"{p}_{s}.json") for p, *_ in LINES for s in SEEDS}
    fig, ax = plt.subplots(figsize=(10, 5.6), dpi=150)
    x = range(len(SEEDS))
    for policy, label, colour, marker in LINES:
        ys = [rows[policy, s]["vehicle_hours_in_system_4pm_on"] if rows[policy, s] else float("nan") for s in SEEDS]
        done = sum(y == y for y in ys)
        if done:
            # gaps stay gaps: a line is never drawn across an evening that has not been run
            ax.plot(list(x), ys, color=colour, marker=marker, lw=2, ms=7,
                    label=label if done == len(SEEDS) else f"{label} ({done} of {len(SEEDS)} evenings so far)")
    ax.set_xticks(list(x), [str(s) for s in SEEDS])
    ax.set_xlabel("evening (seed)", color=INK)
    style(ax, "All controllers, same Linux machine, same 8 evenings", "vehicle-hours, 4:00–6:30 PM")
    fig.tight_layout()
    fig.savefig(HERE / "group_vehicle_hours.png", facecolor="white")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 5.2), dpi=150)
    for path, label, colour in VERSIONS:
        r = load(path)
        if r:
            st = r["stuck_over_3min"]
            ax.plot([t for t, _ in st], [n for _, n in st], marker="o", lw=2, ms=5, color=colour, label=label)
    ax.axhline(100, color=INK, lw=1, ls="--")
    ax.text(0.1, 112, "gridlock line (100 cars)", color=INK, fontsize=9)
    style(ax, "Seed 42: cars stuck more than 3 minutes (controllers take over at 4:00 PM)", "cars stuck > 3 min")
    fig.tight_layout()
    fig.savefig(HERE / "group_versions_seed42.png", facecolor="white")
    plt.close(fig)

    lines = ["| Controller | " + " | ".join(map(str, SEEDS)) + " | median | gridlock at 6:30 |",
             "|---|" + "---|" * (len(SEEDS) + 2)]
    for policy, label, *_ in LINES:
        vals = [rows[policy, s]["vehicle_hours_in_system_4pm_on"] if rows[policy, s] else None for s in SEEDS]
        got = sorted(v for v in vals if v is not None)
        if not got:
            continue
        med = (got[len(got) // 2] + got[(len(got) - 1) // 2]) / 2
        locks = sum(1 for s in SEEDS if rows[policy, s] and rows[policy, s].get("gridlock_at_end"))
        lines.append(f"| {label} | " + " | ".join("" if v is None else f"{v:,.0f}" for v in vals)
                     + f" | {med:,.0f} | {locks} of {len(got)} |")
    (HERE / "group_results.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()

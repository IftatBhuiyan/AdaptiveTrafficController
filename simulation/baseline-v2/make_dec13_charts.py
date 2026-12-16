import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

FRESH = Path(__file__).resolve().parent / "results" / "fresh"
NEW = Path(__file__).resolve().parent / "results"
INK = "#141414"
LINES = {
    "webster": ("Normal traffic lights", INK, "o"),
    "group": ("Our controller", "#7b3fb8", "s"),
    "ml-local": ("Learned (own intersection)", "#d95f02", "^"),
    "ml-neighborhood": ("Learned (with nearby blocks)", "#1b9e77", "D"),
}
plt.rcParams.update({"font.size": 17, "axes.labelsize": 19, "xtick.labelsize": 16, "ytick.labelsize": 16,
                     "legend.fontsize": 16, "text.color": INK, "axes.labelcolor": INK,
                     "xtick.color": INK, "ytick.color": INK})


def load(path):
    if path.exists():
        return json.loads(path.read_text())
    return None


def style(ax, note):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.grid(axis="y", color="#e5e5e5", lw=0.8)
    ax.text(0.0, 1.03, note, transform=ax.transAxes, fontsize=18, fontweight="bold")


def ml_chart(field, ylabel, note, out, ylim):
    seeds = list(range(1001, 1004))
    fig, ax = plt.subplots(figsize=(11.5, 6.0), dpi=150)
    for policy in ("webster", "group", "ml-local", "ml-neighborhood"):
        folder = FRESH if policy in ("webster", "group") else NEW / "ml-fresh"
        xs, ys = [], []
        for i, s in enumerate(seeds, 1):
            d = load(folder / f"{policy}_{s}.json")
            if d is not None:
                xs.append(i)
                ys.append(field(d))
        name, color, marker = LINES[policy]
        ax.plot(xs, ys, color=color, marker=marker, lw=2.5, ms=8, label=name)
    ax.set_xticks(range(1, 4))
    ax.set_xlim(0.7, 3.3)
    ax.set_xlabel("Simulation (1 to 3)")
    ax.set_ylabel(ylabel)
    ax.set_ylim(*ylim)
    ax.legend(loc="upper center", frameon=True, edgecolor="#999999", ncol=2, bbox_to_anchor=(0.5, -0.2))
    style(ax, note)
    fig.tight_layout()
    fig.savefig(out, facecolor="white", bbox_inches="tight")
    plt.close(fig)


def heavy_chart(out):
    seeds = list(range(1001, 1006))
    fig, ax = plt.subplots(figsize=(11.5, 6.0), dpi=150)
    for policy in ("webster", "group"):
        xs, ys = [], []
        for i, s in enumerate(seeds, 1):
            d = load(NEW / "heavy" / f"{policy}_{s}.json")
            if d is not None:
                xs.append(i)
                ys.append(d["vehicle_hours_in_system_4pm_on"])
        name, color, marker = LINES[policy]
        ax.plot(xs, ys, color=color, marker=marker, lw=2.5, ms=8, label=name)
    ax.set_xticks(range(1, 6))
    ax.set_xlabel("Simulation with 20% more traffic (1 to 5)")
    ax.set_ylabel("Total hours all cars spent in traffic")
    ax.set_ylim(bottom=0)
    ax.legend(loc="lower right", frameon=True, edgecolor="#999999")
    style(ax, "Lower is better")
    fig.tight_layout()
    fig.savefig(out, facecolor="white", bbox_inches="tight")
    plt.close(fig)


def minutes(clock):
    h, m = clock.split(":")
    return (int(h) - 4) * 60 + int(m)


def stuck_chart(folder, seed, out, title_x):
    fig, ax = plt.subplots(figsize=(11.5, 6.0), dpi=150)
    for policy in ("webster", "group"):
        d = load(folder / f"{policy}_{seed}.json")
        if d is None:
            continue
        xs = [minutes(c) for c, _ in d["stuck_over_3min"]]
        ys = [n for _, n in d["stuck_over_3min"]]
        name, color, marker = LINES[policy]
        ax.plot(xs, ys, color=color, marker=marker, lw=2.5, ms=8, label=name)
    ax.set_xticks(range(0, 151, 15))
    ax.set_xlabel(title_x)
    ax.set_ylabel("Cars stuck for more than 3 minutes")
    ax.set_ylim(bottom=-20)
    ax.legend(loc="upper left", frameon=True, edgecolor="#999999")
    style(ax, "Lower is better")
    fig.tight_layout()
    fig.savefig(out, facecolor="white", bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    import sys
    ml_chart(lambda d: d["vehicle_hours_in_system_4pm_on"], "Total hours all cars spent in traffic",
             "Lower is better", "ml_time.png", (6000, 10000))
    ml_chart(lambda d: sum(d["ramp_per_30min_4to6pm"]), "Cars that got off the highway\n(first 2 hours)",
             "Higher is better", "ml_ramp.png", (0, 1600))
    heavy_chart("heavy_time.png")
    if len(sys.argv) > 1:
        stuck_chart(NEW / "heavy", int(sys.argv[1]), "heavy_stuck.png", "Minutes into the simulation")

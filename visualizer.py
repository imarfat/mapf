#!/usr/bin/env python3
"""View the planned schedule alongside live Gazebo poses or save a static figure."""

import argparse
import math

from planner.common import Grid, load_config, load_plan

COLORS = ("#2165AB", "#C85519", "#07836C", "#7853A3", "#9E3560", "#79601B")
INK = "#26374A"
MUTED = "#53697E"
GRID = "#DEE5EA"


def draw_map(ax, config, routes):
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle

    grid = Grid(**config["grid"])
    cell = grid.cell_size
    left, top = grid.to_world(1, 1)
    right, bottom = grid.to_world(grid.rows, grid.cols)
    ax.set_xlim(left - cell / 2, right + cell / 2)
    ax.set_ylim(bottom - cell / 2, top + cell / 2)
    ax.set_aspect("equal")
    ax.set_xlabel("World x (m)")
    ax.set_ylabel("World y (m)")
    ax.set_facecolor("#F8FAFC")
    ax.grid(color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)

    for shelf in config["shelves"]:
        r1, r2, c1, c2 = shelf["cells"]
        x, y = grid.to_world(r2, c1)
        ax.add_patch(Rectangle(
            (x - cell / 2, y - cell / 2), (c2 - c1 + 1) * cell, (r2 - r1 + 1) * cell,
            facecolor="#B6C2CD", edgecolor="#899AAA", linewidth=0.7,
        ))

    for index, route in enumerate(routes):
        color = COLORS[index % len(COLORS)]
        points = route["points"]
        xs, ys = zip(*points)
        # Dashes expose earlier routes on shared aisle centre lines.
        style = [(0, (9, 3)), (0, (6, 2)), (0, (3, 3))][index % 3]
        ax.plot(xs, ys, color=color, linestyle=style, linewidth=2, marker="o", markersize=3,
                alpha=0.9)
        for point, marker, size in [(points[0], "s", 80), (points[-1], "*", 215)]:
            ax.scatter(*point, marker=marker, s=size, color=color,
                       edgecolor="white", linewidth=1, zorder=4)

    ax.legend(handles=[
        Line2D([], [], color=INK, marker=shape, markersize=size, linestyle="", label=label)
        for shape, size, label in [("s", 7, "Start"), ("*", 12, "Goal")]
    ], loc="lower right", bbox_to_anchor=(1, 1.01), ncol=2, frameon=False,
        borderaxespad=0, handlelength=1, columnspacing=1.3)


def draw_schedule(ax, robots, plan):
    from matplotlib.patches import Patch

    makespan = plan["makespan"]
    ax.set_xlim(0, max(1.0, makespan) * 1.13)
    ax.set_ylim(len(robots) - 0.5, -0.5)
    ax.set_yticks(range(len(robots)), [robot["name"] for robot in robots])
    ax.set_xlabel("Planned elapsed time (s)")
    ax.grid(axis="x", color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)

    for index, route in enumerate(plan["routes"]):
        color = COLORS[index % len(COLORS)]
        ax.get_yticklabels()[index].set_color(color)
        previous = 0.0
        for leg in route["legs"]:
            turn_end = previous + leg["turn"]
            if turn_end > previous:
                ax.barh(index, leg["turn"], left=previous, height=0.52, color=color, alpha=0.35)
            if leg["start"] > turn_end + 1e-8:
                ax.barh(index, leg["start"] - turn_end, left=turn_end, height=0.52,
                        facecolor="white", edgecolor=MUTED, hatch="////", linewidth=0.6)
            ax.barh(index, leg["end"] - leg["start"], left=leg["start"], height=0.52,
                    color=color)
            previous = leg["end"]
        ax.annotate(f"{route['arrival']:.2f} s", (route["arrival"], index),
                    xytext=(6, 0), textcoords="offset points", va="center", color=INK,
                    bbox=dict(facecolor="white", edgecolor="none", pad=1))

    ax.axvline(makespan, color=INK, linestyle="--", linewidth=1, alpha=0.7)
    ax.legend(handles=[
        Patch(facecolor=INK, label="Drive"),
        Patch(facecolor=INK, alpha=0.35, label="Pivot"),
        Patch(facecolor="white", edgecolor=MUTED, hatch="////", label="Wait"),
    ], loc="lower right", bbox_to_anchor=(1, 1.03), ncol=3, frameon=False,
        borderaxespad=0, handlelength=1.3, columnspacing=1.4)


def show_live(plt, fig, ax, robots):
    from matplotlib.animation import FuncAnimation
    from gazebo import WorldPoses

    markers = []
    for index, robot in enumerate(robots):
        color = COLORS[index % len(COLORS)]
        marker, = ax.plot([], [], "o", markersize=12, color=color, markeredgecolor=INK, zorder=6)
        arrow = ax.quiver([0], [0], [0], [0], angles="xy", scale_units="xy", scale=1,
                          color=color, width=0.007, zorder=5, visible=False)
        label = ax.annotate(robot["name"], (0, 0), xytext=(7, 9), textcoords="offset points",
                            color=INK, weight="bold", fontsize=9, visible=False, zorder=7,
                            bbox=dict(facecolor="white", edgecolor="none", alpha=0.85, pad=1))
        markers.append((marker, arrow, label))

    poses = WorldPoses(robots)

    def update(_frame):
        _, snapshot = poses.latest()
        received = 0
        for (marker, arrow, label), pose in zip(markers, snapshot):
            for artist in (marker, arrow, label):
                artist.set_visible(pose is not None)
            if pose is None:
                continue
            received += 1
            x, y, yaw = pose
            marker.set_data([x], [y])
            label.xy = (x, y)
            arrow.set_offsets([[x, y]])
            arrow.set_UVC([0.75 * math.cos(yaw)], [0.75 * math.sin(yaw)])
        ax.set_title(f"Gazebo poses   {received}/{len(robots)}", loc="left", pad=10)

    try:
        # Keep the animation alive until the window closes.
        fig.animation = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
        plt.show()
    finally:
        poses.close()


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", metavar="FILE", help="Save a plan figure offline, e.g. plan.png.")
    options = parser.parse_args(args)
    if options.save:
        import matplotlib
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    config = load_config()
    plan = load_plan(config)
    robots = config["robots"]
    schedule_height = max(1.35, len(robots) * 0.46)
    with plt.rc_context({
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.spines.bottom": False, "axes.spines.left": False,
        "axes.titleweight": "bold", "axes.titlecolor": INK, "axes.labelcolor": MUTED,
        "xtick.color": MUTED, "ytick.color": MUTED, "xtick.major.size": 0, "ytick.major.size": 0,
    }):
        fig, (warehouse, schedule) = plt.subplots(
            2, 1, figsize=(10, 7.7 + schedule_height), constrained_layout=True,
            gridspec_kw={"height_ratios": [6, schedule_height]},
        )
        draw_map(warehouse, config, plan["routes"])
        warehouse.set_title("Planned routes", loc="left", pad=10)
        draw_schedule(schedule, robots, plan)
        schedule.set_title(f"Planned makespan   {plan['makespan']:.2f} s", loc="left", pad=10)
        if options.save:
            fig.savefig(options.save, dpi=180)
            plt.close(fig)
        else:
            show_live(plt, fig, warehouse, robots)


if __name__ == "__main__":
    main()

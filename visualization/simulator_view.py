"""Warehouse Grid and Multi-Agent Robot Movement Visualization."""

from typing import Dict, List, Optional, Set, Tuple
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.colors import ListedColormap

Position = Tuple[int, int]  # (row, col)


def animate_warehouse_simulation(
    grid_size: Tuple[int, int],
    obstacles: Set[Position],
    paths: Dict[int, List[Position]],
    goals: Optional[Dict[int, Position]] = None,
    interval_ms: int = 450,
    save_path: Optional[str] = None,
    show: bool = True,
) -> animation.FuncAnimation:
    """Animates multi-robot movement on a 2D warehouse grid."""
    rows, cols = grid_size

    # Build grid matrix: 0 = free cell, 1 = obstacle
    grid_data = [[0 for _ in range(cols)] for _ in range(rows)]
    for r, c in obstacles:
        if 0 <= r < rows and 0 <= c < cols:
            grid_data[r][c] = 1

    max_steps = max((len(p) for p in paths.values() if p), default=1)

    fig, ax = plt.subplots(figsize=(7, 7))
    cmap = ListedColormap(["#F8F9FA", "#343A40"])
    ax.imshow(grid_data, cmap=cmap, origin="upper", vmin=0, vmax=1)

    # Draw grid lines
    ax.set_xticks([x - 0.5 for x in range(cols + 1)], minor=True)
    ax.set_yticks([y - 0.5 for y in range(rows + 1)], minor=True)
    ax.grid(which="minor", color="#DEE2E6", linestyle="-", linewidth=1)
    ax.tick_params(which="minor", bottom=False, left=False)
    ax.set_xticks(range(cols))
    ax.set_yticks(range(rows))
    ax.set_xlabel("Column")
    ax.set_ylabel("Row")

    robot_colors = ["#2E86AB", "#E63946", "#2A9D8F", "#F4A261", "#9B5DE5", "#F15BB5"]
    robot_ids = sorted(paths.keys())

    # Plot goal markers if provided
    if goals:
        for idx, rid in enumerate(robot_ids):
            if rid in goals:
                gr, gc = goals[rid]
                color = robot_colors[idx % len(robot_colors)]
                ax.scatter(
                    gc,
                    gr,
                    marker="*",
                    s=240,
                    color=color,
                    edgecolors="black",
                    linewidths=0.6,
                    zorder=2,
                    label=f"Goal R{rid}",
                )

    # Initialize robot markers and path trails
    robot_scatters = {}
    robot_labels = {}
    robot_trails = {}

    for idx, rid in enumerate(robot_ids):
        color = robot_colors[idx % len(robot_colors)]
        trail, = ax.plot([], [], color=color, linewidth=2.2, alpha=0.55, zorder=3)
        scat = ax.scatter([], [], s=280, color=color, edgecolors="black", linewidths=1.0, zorder=4)
        label = ax.text(0, 0, f"R{rid}", color="white", fontsize=8, fontweight="bold",
                        ha="center", va="center", zorder=5)
        robot_trails[rid] = trail
        robot_scatters[rid] = scat
        robot_labels[rid] = label

    title_text = ax.set_title("Warehouse Simulation — Timestep: 0", fontsize=13, fontweight="bold")
    if goals:
        ax.legend(loc="upper right", bbox_to_anchor=(1.22, 1.0), fontsize=8)

    def update(frame: int):
        title_text.set_text(f"Warehouse Simulation — Timestep: {frame}")
        artists = [title_text]

        for rid in robot_ids:
            path = paths.get(rid, [])
            if not path:
                continue

            step = min(frame, len(path) - 1)
            curr_r, curr_c = path[step]
            trail_points = path[: step + 1]

            robot_scatters[rid].set_offsets([[curr_c, curr_r]])
            robot_labels[rid].set_position((curr_c, curr_r))
            robot_trails[rid].set_data(
                [p[1] for p in trail_points],
                [p[0] for p in trail_points],
            )
            artists.extend([robot_scatters[rid], robot_labels[rid], robot_trails[rid]])

        return artists

    anim = animation.FuncAnimation(
        fig,
        update,
        frames=max_steps,
        interval=interval_ms,
        blit=False,
        repeat=True,
    )

    plt.tight_layout()

    if save_path:
        anim.save(save_path, writer="pillow", fps=max(1, int(1000 / interval_ms)))
        print(f"Animation saved to: {save_path}")

    if show:
        plt.show()
    else:
        plt.close(fig)

    return anim


if __name__ == "__main__":
    # Sample warehouse grid and robot paths for standalone testing
    sample_grid = (8, 8)
    sample_obstacles: Set[Position] = {
        (2, 2), (2, 3), (2, 4),
        (5, 2), (5, 3), (5, 4),
        (3, 6), (4, 6),
    }
    sample_paths: Dict[int, List[Position]] = {
        1: [(0, 0), (0, 1), (0, 2), (1, 2), (1, 3), (1, 4), (1, 5), (2, 5), (3, 5), (4, 5), (5, 5), (6, 5), (7, 5)],
        2: [(7, 0), (6, 0), (6, 1), (5, 1), (4, 1), (3, 1), (2, 1), (1, 1), (1, 2), (1, 3), (0, 3), (0, 4), (0, 5)],
        3: [(7, 7), (6, 7), (5, 7), (5, 6), (5, 5), (4, 5), (3, 5), (3, 4), (3, 3), (3, 2), (3, 1), (3, 0), (2, 0)],
    }
    sample_goals: Dict[int, Position] = {
        1: (7, 5),
        2: (0, 5),
        3: (2, 0),
    }

    animate_warehouse_simulation(
        grid_size=sample_grid,
        obstacles=sample_obstacles,
        paths=sample_paths,
        goals=sample_goals,
        interval_ms=450,
        save_path=None,
        show=True,
    )
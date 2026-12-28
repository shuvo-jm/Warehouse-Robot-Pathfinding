"""Performance Comparison Charts for Warehouse Robot Pathfinding."""

import os
from typing import Dict, List
import matplotlib.pyplot as plt

from evaluation.metrics import ExperimentMetrics


def plot_metric_comparison(
    metrics_list: List[ExperimentMetrics],
    output_dir: str = "results",
    show: bool = False,
) -> List[str]:
    """Generates and saves comparison bar charts grouped by algorithm."""
    if not metrics_list:
        print("No metrics data available to plot.")
        return []

    os.makedirs(output_dir, exist_ok=True)
    saved_files: List[str] = []

    # Group metrics by algorithm
    grouped: Dict[str, List[ExperimentMetrics]] = {}
    for m in metrics_list:
        grouped.setdefault(m.algorithm, []).append(m)

    algorithms = list(grouped.keys())

    def avg(items: List[ExperimentMetrics], attr: str) -> float:
        vals = [getattr(x, attr) for x in items if getattr(x, attr) is not None]
        return sum(vals) / len(vals) if vals else 0.0

    # Define charts matching ExperimentMetrics fields
    chart_specs = [
        ("travel_distance", "Average Travel Distance", "Steps"),
        ("waiting_steps", "Average Waiting Steps", "Steps"),
        ("explored_nodes", "Average Explored Nodes", "Nodes"),
        ("planning_time_ms", "Average Planning Time", "Time (ms)"),
        ("task_completion_time", "Average Task Completion Time", "Timesteps"),
    ]

    for attr, title, ylabel in chart_specs:
        values = [avg(grouped[algo], attr) for algo in algorithms]

        fig, ax = plt.subplots(figsize=(7, 4.5))
        bars = ax.bar(algorithms, values, color=["#2E86AB", "#F6AE2D", "#55A630"][: len(algorithms)])
        ax.set_title(title, fontsize=13, fontweight="bold")
        ax.set_ylabel(ylabel)
        ax.set_xlabel("Algorithm")
        ax.grid(axis="y", linestyle="--", alpha=0.5)

        for bar, val in zip(bars, values):
            ax.text(
                bar.get_x() + bar.get_width() / 2,
                bar.get_height(),
                f"{val:.1f}",
                ha="center",
                va="bottom",
                fontsize=9,
            )

        plt.tight_layout()
        file_path = os.path.join(output_dir, f"{attr}_comparison.png")
        fig.savefig(file_path, dpi=150)
        saved_files.append(file_path)

        if show:
            plt.show()
        plt.close(fig)

    # Collision comparison (Vertex vs Swap)
    vertex_vals = [avg(grouped[algo], "vertex_collisions") for algo in algorithms]
    swap_vals = [avg(grouped[algo], "swap_collisions") for algo in algorithms]

    x = list(range(len(algorithms)))
    width = 0.35

    fig, ax = plt.subplots(figsize=(7.5, 4.5))
    b1 = ax.bar([i - width / 2 for i in x], vertex_vals, width, label="Vertex Collisions", color="#E63946")
    b2 = ax.bar([i + width / 2 for i in x], swap_vals, width, label="Swap Collisions", color="#F4A261")

    ax.set_title("Average Collisions by Algorithm", fontsize=13, fontweight="bold")
    ax.set_ylabel("Collisions")
    ax.set_xlabel("Algorithm")
    ax.set_xticks(x)
    ax.set_xticklabels(algorithms)
    ax.legend()
    ax.grid(axis="y", linestyle="--", alpha=0.5)

    for bar in list(b1) + list(b2):
        val = bar.get_height()
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            val,
            f"{val:.1f}",
            ha="center",
            va="bottom",
            fontsize=8,
        )

    plt.tight_layout()
    col_path = os.path.join(output_dir, "collisions_comparison.png")
    fig.savefig(col_path, dpi=150)
    saved_files.append(col_path)

    if show:
        plt.show()
    plt.close(fig)

    return saved_files


if __name__ == "__main__":
    # Sample dummy data for standalone testing
    sample_data = [
        ExperimentMetrics(
            scenario_id="warehouse_small",
            seed=42,
            robot_count=4,
            algorithm="A*",
            travel_distance=42,
            waiting_steps=4,
            explored_nodes=120,
            planning_time_ms=14.5,
            vertex_collisions=1,
            swap_collisions=0,
            task_completion_time=18,
            success=True,
        ),
        ExperimentMetrics(
            scenario_id="warehouse_small",
            seed=42,
            robot_count=4,
            algorithm="Dijkstra",
            travel_distance=42,
            waiting_steps=5,
            explored_nodes=310,
            planning_time_ms=28.2,
            vertex_collisions=2,
            swap_collisions=1,
            task_completion_time=20,
            success=True,
        ),
        ExperimentMetrics(
            scenario_id="warehouse_small",
            seed=42,
            robot_count=4,
            algorithm="Cooperative A*",
            travel_distance=45,
            waiting_steps=6,
            explored_nodes=165,
            planning_time_ms=19.8,
            vertex_collisions=0,
            swap_collisions=0,
            task_completion_time=19,
            success=True,
        ),
    ]

    files = plot_metric_comparison(sample_data, output_dir="results", show=False)
    print("Generated charts:")
    for f in files:
        print(" -", f)
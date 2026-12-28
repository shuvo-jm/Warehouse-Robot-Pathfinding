"""Performance Comparison Charts for Warehouse Robot Pathfinding."""

import csv
import os
from typing import Dict, List

import matplotlib.pyplot as plt

from evaluation.metrics import ExperimentMetrics


def load_metrics_from_csv(csv_path: str) -> List[ExperimentMetrics]:
    """Loads experiment metrics from a benchmark CSV file."""

    if not os.path.exists(csv_path):
        raise FileNotFoundError(f"Benchmark results not found: {csv_path}")

    metrics_list = []

    with open(csv_path, "r", newline="", encoding="utf-8") as file:
        reader = csv.DictReader(file)

        for row in reader:
            metrics_list.append(
                ExperimentMetrics(
                    scenario_id=row["scenario_id"],
                    seed=int(row["seed"]),
                    robot_count=int(row["robot_count"]),
                    algorithm=row["algorithm"],
                    travel_distance=int(row["travel_distance"]) if row["travel_distance"] else None,
                    waiting_steps=int(row["waiting_steps"]) if row["waiting_steps"] else None,
                    explored_nodes=int(row["explored_nodes"]),
                    planning_time_ms=float(row["planning_time_ms"]),
                    vertex_collisions=int(row["vertex_collisions"]) if row["vertex_collisions"] else None,
                    swap_collisions=int(row["swap_collisions"]) if row["swap_collisions"] else None,
                    task_completion_time=int(row["task_completion_time"]) if row["task_completion_time"] else None,
                    success=row["success"].strip().lower() == "true",
                    failure_reason=row.get("failure_reason") or None,
                    pickup_service_steps=int(row.get("pickup_service_steps") or 0),
                    unloading_service_steps=int(row.get("unloading_service_steps") or 0),
                )
            )

    if not metrics_list:
        raise ValueError("The benchmark CSV contains no experiment results.")

    return metrics_list


def plot_metric_comparison(
    metrics_list: List[ExperimentMetrics],
    output_dir: str = "results",
    show: bool = False,
) -> List[str]:
    """Generates comparison charts from experiment metrics."""

    if not metrics_list:
        print("No metrics data available to plot.")
        return []

    os.makedirs(output_dir, exist_ok=True)
    saved_files = []
    grouped: Dict[str, List[ExperimentMetrics]] = {}

    for metric in metrics_list:
        grouped.setdefault(metric.algorithm, []).append(metric)

    algorithms = list(grouped.keys())

    def avg(items, attr):
        values = [
            getattr(item, attr)
            for item in items
            if getattr(item, attr) is not None
        ]
        return sum(values) / len(values) if values else 0.0

    chart_specs = [
        ("travel_distance", "Average Travel Distance", "Steps"),
        ("waiting_steps", "Average Waiting Steps", "Steps"),
        ("explored_nodes", "Average Explored Nodes", "Nodes"),
        ("planning_time_ms", "Average Planning Time", "Time (ms)"),
        ("task_completion_time", "Average Task Completion Time", "Timesteps"),
    ]

    for attr, title, ylabel in chart_specs:
        values = [avg(grouped[algorithm], attr) for algorithm in algorithms]

        fig, ax = plt.subplots(figsize=(7, 4.5))
        bars = ax.bar(algorithms, values)

        ax.set_title(title)
        ax.set_ylabel(ylabel)
        ax.set_xlabel("Algorithm")
        ax.grid(axis="y", linestyle="--", alpha=0.5)

        for bar, value in zip(bars, values):
            ax.text(
                bar.get_x() + bar.get_width() / 2,
                bar.get_height(),
                f"{value:.2f}",
                ha="center",
                va="bottom",
            )

        plt.tight_layout()
        file_path = os.path.join(output_dir, f"{attr}_comparison.png")
        fig.savefig(file_path, dpi=150)
        saved_files.append(file_path)

        if show:
            plt.show()

        plt.close(fig)

    vertex_values = [
        avg(grouped[algorithm], "vertex_collisions")
        for algorithm in algorithms
    ]
    swap_values = [
        avg(grouped[algorithm], "swap_collisions")
        for algorithm in algorithms
    ]

    x = list(range(len(algorithms)))
    width = 0.35

    fig, ax = plt.subplots(figsize=(7.5, 4.5))

    bars1 = ax.bar(
        [i - width / 2 for i in x],
        vertex_values,
        width,
        label="Vertex Collisions",
    )
    bars2 = ax.bar(
        [i + width / 2 for i in x],
        swap_values,
        width,
        label="Swap Collisions",
    )

    ax.set_title("Average Collisions by Algorithm")
    ax.set_ylabel("Collisions")
    ax.set_xlabel("Algorithm")
    ax.set_xticks(x)
    ax.set_xticklabels(algorithms)
    ax.legend()
    ax.grid(axis="y", linestyle="--", alpha=0.5)

    for bar in list(bars1) + list(bars2):
        value = bar.get_height()
        ax.text(
            bar.get_x() + bar.get_width() / 2,
            value,
            f"{value:.2f}",
            ha="center",
            va="bottom",
        )

    plt.tight_layout()
    collision_path = os.path.join(output_dir, "collisions_comparison.png")
    fig.savefig(collision_path, dpi=150)
    saved_files.append(collision_path)

    if show:
        plt.show()

    plt.close(fig)

    return saved_files

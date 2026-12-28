"""User Interface for Warehouse Robot Pathfinding Visualization."""

from typing import Dict, List, Set, Tuple

from evaluation.metrics import ExperimentMetrics
from visualization.charts import plot_metric_comparison
from visualization.simulator_view import animate_warehouse_simulation

Position = Tuple[int, int]


def get_sample_metrics() -> List[ExperimentMetrics]:
    """Returns sample benchmark metrics for standalone testing."""
    return [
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


def get_sample_simulation_data():
    """Returns sample grid, obstacles, paths, and goals for standalone testing."""
    grid_size = (8, 8)
    obstacles: Set[Position] = {
        (2, 2), (2, 3), (2, 4),
        (5, 2), (5, 3), (5, 4),
        (3, 6), (4, 6),
    }
    paths: Dict[int, List[Position]] = {
        1: [(0, 0), (0, 1), (0, 2), (1, 2), (1, 3), (1, 4), (1, 5), (2, 5), (3, 5), (4, 5), (5, 5), (6, 5), (7, 5)],
        2: [(7, 0), (6, 0), (6, 1), (5, 1), (4, 1), (3, 1), (2, 1), (1, 1), (1, 2), (1, 3), (0, 3), (0, 4), (0, 5)],
        3: [(7, 7), (6, 7), (5, 7), (5, 6), (5, 5), (4, 5), (3, 5), (3, 4), (3, 3), (3, 2), (3, 1), (3, 0), (2, 0)],
    }
    goals: Dict[int, Position] = {
        1: (7, 5),
        2: (0, 5),
        3: (2, 0),
    }
    return grid_size, obstacles, paths, goals


def run_interface() -> None:
    """Runs a simple command-line menu for visualization tasks."""
    while True:
        print("\n=== Warehouse Robot Pathfinding — Visualization Interface ===")
        print("1. Run Warehouse Simulation Animation (Sample Data)")
        print("2. Generate Performance Comparison Charts (Sample Data)")
        print("3. Exit")

        choice = input("Select an option (1-3): ").strip()

        if choice == "1":
            grid_size, obstacles, paths, goals = get_sample_simulation_data()
            print("Launching simulation animation...")
            animate_warehouse_simulation(
                grid_size=grid_size,
                obstacles=obstacles,
                paths=paths,
                goals=goals,
                interval_ms=450,
                show=True,
            )
        elif choice == "2":
            metrics = get_sample_metrics()
            saved_files = plot_metric_comparison(metrics, output_dir="results", show=False)
            print("Generated charts:")
            for f in saved_files:
                print(f" - {f}")
        elif choice == "3":
            print("Exiting interface.")
            break
        else:
            print("Invalid choice. Please enter 1, 2, or 3.")


if __name__ == "__main__":
    run_interface()
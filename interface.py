"""User Interface for Warehouse Robot Pathfinding Visualization."""

import os

from visualization.charts import (
    load_metrics_from_csv,
    plot_metric_comparison,
)
from visualization.simulator_view import animate_warehouse_simulation


def get_sample_simulation_data():
    """Returns sample grid, obstacles, paths, and goals for animation."""

    grid_size = (8, 8)

    obstacles = {
        (2, 2), (2, 3), (2, 4),
        (5, 2), (5, 3), (5, 4),
        (3, 6), (4, 6),
    }

    paths = {
        1: [(0, 0), (0, 1), (0, 2), (1, 2), (1, 3), (1, 4),
            (1, 5), (2, 5), (3, 5), (4, 5), (5, 5), (6, 5), (7, 5)],
        2: [(7, 0), (6, 0), (6, 1), (5, 1), (4, 1), (3, 1),
            (2, 1), (1, 1), (1, 2), (1, 3), (0, 3), (0, 4), (0, 5)],
        3: [(7, 7), (6, 7), (5, 7), (5, 6), (5, 5), (4, 5),
            (3, 5), (3, 4), (3, 3), (3, 2), (3, 1), (3, 0), (2, 0)],
    }

    goals = {
        1: (7, 5),
        2: (0, 5),
        3: (2, 0),
    }

    return grid_size, obstacles, paths, goals


def run_interface():
    """Runs the project visualization interface."""

    while True:
        print("\n=== Warehouse Robot Pathfinding ===")
        print("1. Run Warehouse Simulation Animation (Sample Data)")
        print("2. Generate Algorithm Comparison Charts (Actual Results)")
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
            csv_path = os.path.join("results", "experiment_results_v2.csv")

            try:
                metrics = load_metrics_from_csv(csv_path)
                saved_files = plot_metric_comparison(
                    metrics,
                    output_dir="results",
                    show=False,
                )

                print(f"\nLoaded {len(metrics)} actual experiment results.")
                print("Generated comparison charts:")

                for file_path in saved_files:
                    print(f" - {file_path}")

            except (FileNotFoundError, ValueError) as error:
                print(f"Unable to generate charts: {error}")

        elif choice == "3":
            print("Exiting interface.")
            break

        else:
            print("Invalid choice. Please enter 1, 2, or 3.")


if __name__ == "__main__":
    run_interface()

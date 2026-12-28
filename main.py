
"""Main entry point for the Warehouse Robot Pathfinding project."""

import argparse

from interface import run_interface
from experiments.experiments_runner import ExperimentRunner


def main():
    parser = argparse.ArgumentParser(
        description="Warehouse Robot Pathfinding System"
    )

    parser.add_argument(
        "--ui",
        action="store_true",
        help="Open the interactive project interface.",
    )

    parser.add_argument(
        "--benchmark",
        action="store_true",
        help="Run the complete performance benchmark.",
    )

    parser.add_argument(
        "--quick-benchmark",
        action="store_true",
        help="Run a small benchmark for verification.",
    )

    args = parser.parse_args()

    if args.ui:
        run_interface()

    elif args.quick_benchmark:
        runner = ExperimentRunner()
        runner.run_experiments(
            robot_counts=[3],
            seeds=[1, 2],
            algorithms=["Dijkstra", "A*", "Cooperative A*"],
        )

    elif args.benchmark:
        runner = ExperimentRunner()
        runner.run_experiments()

    else:
        parser.print_help()


if __name__ == "__main__":
    main()

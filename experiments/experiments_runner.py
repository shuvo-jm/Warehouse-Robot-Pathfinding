"""Experiment Runner for Intelligent Warehouse Robot Path Planning.

Responsible for:
1. Orchestrating the 480 benchmark experiments:
   - 4 fleet sizes: [3, 5, 8, 10] robots
   - 40 fixed seeds: 1 to 40
   - 3 algorithms: [A*, Dijkstra, Cooperative A*]
2. Enforcing Fairness Guarantees:
   - Generates each scenario EXACTLY ONCE per (robot_count, seed).
   - Feeds the identical scenario and warehouse map to all three algorithms.
   - Resets planner and simulator state prior to each run.
3. Preserving Unbiased Records:
   - Records both successful and failed attempts (never silently discards failures).
   - Never replaces failed runs with zero values.
4. Data Persistence & Resumption:
   - Exports results to CSV with all 13 required metrics.
   - Supports resuming incomplete experiment batches by skipping already completed runs.
5. Progress Reporting:
   - Displays real-time terminal progress with detailed performance summaries.
"""

import csv
import os
import time
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

from algorithms.astar import AStarPlanner
from algorithms.cooperative_astar import CooperativeAStarPlanner
from algorithms.dijkstra import DijkstraPlanner
import config
from evaluation.metrics import ExperimentMetrics
from scenario.map_generator import WarehouseMap
from scenario.task_generator import Scenario, TaskGenerator
from simulation.simulator import WarehouseSimulator, assemble_mission_path

CSV_FIELDNAMES = [
    "scenario_id",
    "seed",
    "robot_count",
    "algorithm",
    "travel_distance",
    "waiting_steps",
    "pickup_service_steps",
    "unloading_service_steps",
    "explored_nodes",
    "planning_time_ms",
    "vertex_collisions",
    "swap_collisions",
    "task_completion_time",
    "success",
    "failure_reason",
]


class ExperimentRunner:
    """Orchestrates multi-agent path planning benchmarks across seeds and algorithms."""

    def __init__(
        self,
        output_csv_path: str = "results/experiment_results_v2.csv",
        warehouse_map: Optional[WarehouseMap] = None,
        max_horizon: int = 150,
    ):
        self.output_csv_path = Path(output_csv_path)
        self.map = warehouse_map if warehouse_map is not None else WarehouseMap()
        self.task_generator = TaskGenerator(self.map)
        self.simulator = WarehouseSimulator()
        self.max_horizon = max_horizon
        self.results: List[ExperimentMetrics] = []

        # Ensure output directory exists
        self.output_csv_path.parent.mkdir(parents=True, exist_ok=True)

    def load_completed_keys(self) -> Set[Tuple[int, int, str]]:
        """Reads the existing CSV to identify already completed (robot_count, seed, algorithm) runs."""
        completed: Set[Tuple[int, int, str]] = set()
        if not self.output_csv_path.exists():
            return completed

        try:
            with open(self.output_csv_path, mode="r", newline="", encoding="utf-8") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    try:
                        rc = int(row["robot_count"])
                        sd = int(row["seed"])
                        alg = row["algorithm"]
                        completed.add((rc, sd, alg))
                    except (KeyError, ValueError):
                        continue
        except Exception:
            pass

        return completed

    def append_result_to_csv(self, metric: ExperimentMetrics) -> None:
        """Appends a single experiment result row to the CSV file."""
        file_exists = self.output_csv_path.exists() and self.output_csv_path.stat().st_size > 0

        with open(self.output_csv_path, mode="a", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDNAMES)
            if not file_exists:
                writer.writeheader()

            writer.writerow({
                "scenario_id": metric.scenario_id,
                "seed": metric.seed,
                "robot_count": metric.robot_count,
                "algorithm": metric.algorithm,
                "travel_distance": "" if metric.travel_distance is None else metric.travel_distance,
                "waiting_steps": "" if metric.waiting_steps is None else metric.waiting_steps,
                "pickup_service_steps": "" if metric.pickup_service_steps is None else metric.pickup_service_steps,
                "unloading_service_steps": "" if metric.unloading_service_steps is None else metric.unloading_service_steps,
                "explored_nodes": metric.explored_nodes,
                "planning_time_ms": f"{metric.planning_time_ms:.3f}",
                "vertex_collisions": "" if metric.vertex_collisions is None else metric.vertex_collisions,
                "swap_collisions": "" if metric.swap_collisions is None else metric.swap_collisions,
                "task_completion_time": "" if metric.task_completion_time is None else metric.task_completion_time,
                "success": metric.success,
                "failure_reason": metric.failure_reason if metric.failure_reason else "",
            })

    def run_single_experiment(
        self,
        scenario: Scenario,
        algorithm_name: str,
    ) -> ExperimentMetrics:
        """Executes one algorithm on the provided scenario and extracts performance metrics.

        Fairness Guarantee:
        - For A* and Dijkstra: each robot plans its path independently (Start -> Pickup -> Dispatch).
          Trajectories are combined into WarehouseSimulator to detect vertex and swap conflicts.
        - For Cooperative A*: plans with ReservationTable to prevent conflicts, then simulates execution.
        """
        scenario_id = f"rc{scenario.robot_count}_seed{scenario.seed}"

        # ----------------------------------------------------
        # Algorithm 1 & 2: Independent Single-Agent Planners
        # ----------------------------------------------------
        if algorithm_name in ("A*", "Dijkstra"):
            planner = (
                AStarPlanner(self.map)
                if algorithm_name == "A*"
                else DijkstraPlanner(self.map)
            )

            total_explored_nodes = 0
            total_planning_time_ms = 0.0
            planned_paths: Dict[int, List[Tuple[int, int]]] = {}
            target_positions: Dict[int, Tuple[int, int]] = {}
            all_robots_succeeded = True
            failure_reason = None
            planning_started = time.perf_counter()

            for task in scenario.tasks:
                target_positions[task.robot_id] = task.dispatch_pos

                # Leg 1: Start to Pickup
                leg1 = planner.plan_path(task.start_pos, task.pickup_pos, grid=self.map)
                # Leg 2: Pickup to Dispatch
                leg2 = planner.plan_path(task.pickup_pos, task.dispatch_pos, grid=self.map)

                total_explored_nodes += leg1.explored_nodes + leg2.explored_nodes

                if leg1.success and leg2.success:
                    planned_paths[task.robot_id] = assemble_mission_path(
                        leg1.path, leg2.path
                    )
                else:
                    all_robots_succeeded = False
                    failure_reason = f"Robot {task.robot_id} pathfinding failed."
                    planned_paths[task.robot_id] = []

            # Measure the complete planning phase, excluding simulation.
            total_planning_time_ms = (
                time.perf_counter() - planning_started
            ) * 1000.0

            # Simulate the combined paths
            sim_res = self.simulator.simulate_paths(
                planned_paths,
                target_positions=target_positions,
                tasks=scenario.tasks,
                grid=self.map,
            )

            # Determine task success: must have found paths and reached targets
            overall_success = (
                all_robots_succeeded
                and all(sim_res.task_completion_status.values())
                and bool(sim_res.cargo_items)
                and all(not item.failed for item in sim_res.cargo_items.values())
            )
            if not overall_success and failure_reason is None:
                failure_reason = "One or more cargo services were incomplete."

            return ExperimentMetrics(
                scenario_id=scenario_id,
                seed=scenario.seed,
                robot_count=scenario.robot_count,
                algorithm=algorithm_name,
                travel_distance=sim_res.total_travel_distance if overall_success else None,
                waiting_steps=sim_res.total_waiting_steps if overall_success else None,
                explored_nodes=total_explored_nodes,
                planning_time_ms=round(total_planning_time_ms, 3),
                vertex_collisions=sim_res.vertex_collisions if overall_success else None,
                swap_collisions=sim_res.swap_collisions if overall_success else None,
                task_completion_time=sim_res.makespan if overall_success else None,
                success=overall_success,
                failure_reason=failure_reason,
                pickup_service_steps=sim_res.total_pickup_service_steps if overall_success else None,
                unloading_service_steps=sim_res.total_unloading_service_steps if overall_success else None,
            )

        # ----------------------------------------------------
        # Algorithm 3: Cooperative A* (Space-Time Planner)
        # ----------------------------------------------------
        elif algorithm_name == "Cooperative A*":
            ca_planner = CooperativeAStarPlanner(
                warehouse_map=self.map, max_horizon=self.max_horizon
            )

            plan_result = ca_planner.plan_fleet(scenario, grid=self.map)

            if not plan_result.success:
                return ExperimentMetrics(
                    scenario_id=scenario_id,
                    seed=scenario.seed,
                    robot_count=scenario.robot_count,
                    algorithm=algorithm_name,
                    travel_distance=None,
                    waiting_steps=None,
                    explored_nodes=plan_result.total_explored_nodes,
                    planning_time_ms=round(plan_result.total_planning_time_ms, 3),
                    vertex_collisions=None,
                    swap_collisions=None,
                    task_completion_time=None,
                    success=False,
                    failure_reason=plan_result.failure_reason,
                    pickup_service_steps=None,
                    unloading_service_steps=None,
                )

            # Target positions for completion check
            targets = {t.robot_id: t.dispatch_pos for t in scenario.tasks}
            sim_res = self.simulator.simulate_paths(
                plan_result.paths,
                target_positions=targets,
                tasks=scenario.tasks,
                grid=self.map,
            )

            overall_success = (
                bool(scenario.tasks)
                and all(
                    sim_res.task_completion_status.get(task.robot_id, False)
                    for task in scenario.tasks
                )
                and bool(sim_res.cargo_items)
                and all(not item.failed for item in sim_res.cargo_items.values())
            )

            failure_reason = (
                None if overall_success
                else "One or more robots did not complete pickup and unloading service."
            )

            return ExperimentMetrics(
                scenario_id=scenario_id,
                seed=scenario.seed,
                robot_count=scenario.robot_count,
                algorithm=algorithm_name,
                travel_distance=sim_res.total_travel_distance if overall_success else None,
                waiting_steps=sim_res.total_waiting_steps if overall_success else None,
                explored_nodes=plan_result.total_explored_nodes,
                planning_time_ms=round(plan_result.total_planning_time_ms, 3),
                vertex_collisions=sim_res.vertex_collisions if overall_success else None,
                swap_collisions=sim_res.swap_collisions if overall_success else None,
                task_completion_time=sim_res.makespan if overall_success else None,
                success=overall_success,
                failure_reason=failure_reason,
                pickup_service_steps=sim_res.total_pickup_service_steps if overall_success else None,
                unloading_service_steps=sim_res.total_unloading_service_steps if overall_success else None,
            )

        else:
            raise ValueError(f"Unknown algorithm: {algorithm_name}")

    def run_experiments(
        self,
        robot_counts: Optional[List[int]] = None,
        seeds: Optional[List[int]] = None,
        algorithms: Optional[List[str]] = None,
        resume: bool = True,
    ) -> List[ExperimentMetrics]:
        """Runs benchmarks across the specified configurations.

        Fairness Enforcement:
        For every (robot_count, seed), the exact same Scenario is generated once,
        and all algorithms are tested on that identical mission set.
        """
        active_robot_counts = robot_counts if robot_counts is not None else config.ROBOT_FLEET_SIZES
        active_seeds = seeds if seeds is not None else config.SCENARIO_SEEDS
        active_algorithms = algorithms if algorithms is not None else config.ALGORITHMS

        completed_keys = self.load_completed_keys() if resume else set()
        total_runs = len(active_robot_counts) * len(active_seeds) * len(active_algorithms)

        print("=" * 70)
        print("           WAREHOUSE ROBOT BENCHMARK EXPERIMENT RUNNER")
        print("=" * 70)
        print(f" Target Robot Counts : {active_robot_counts}")
        print(f" Target Seeds        : {len(active_seeds)} seeds ({min(active_seeds)} to {max(active_seeds)})")
        print(f" Algorithms Tested   : {', '.join(active_algorithms)}")
        print(f" Total Planned Runs  : {total_runs}")
        print(f" Output CSV Path     : {self.output_csv_path}")
        if completed_keys:
            print(f" Resuming Mode       : {len(completed_keys)} previously completed runs detected.")
        print("=" * 70)

        run_index = 0
        current_results: List[ExperimentMetrics] = []

        for rc in active_robot_counts:
            for seed in active_seeds:
                # 1. FAIRNESS: Generate scenario EXACTLY ONCE for this (rc, seed)
                scenario = self.task_generator.generate_scenario(seed=seed, robot_count=rc)

                # 2. Run all algorithms on this identical scenario
                for alg in active_algorithms:
                    run_index += 1
                    key = (rc, seed, alg)

                    if resume and key in completed_keys:
                        print(f"[{run_index:3d}/{total_runs}] (Robots={rc:2d}, Seed={seed:2d}, Alg={alg:<14}) -> SKIPPED (Already completed)")
                        continue

                    # Execute experiment run
                    metric = self.run_single_experiment(scenario, algorithm_name=alg)
                    current_results.append(metric)
                    self.results.append(metric)

                    # Persist immediately to disk
                    self.append_result_to_csv(metric)
                    completed_keys.add(key)

                    # Display real-time progress
                    status_str = "SUCCESS" if metric.success else "FAILED"
                    def show(value):
                        return "N/A" if value is None else str(value)

                    collision_str = (
                        f"Collisions=(V:{show(metric.vertex_collisions)}, "
                        f"S:{show(metric.swap_collisions)})"
                    )
                    print(
                        f"[{run_index:3d}/{total_runs}] "
                        f"(Robots={rc:2d}, Seed={seed:2d}, Alg={alg:<14}) -> "
                        f"{status_str} | Dist={show(metric.travel_distance)} | "
                        f"Waits={show(metric.waiting_steps)} | "
                        f"Pickup={show(metric.pickup_service_steps)} | "
                        f"Unload={show(metric.unloading_service_steps)} | "
                        f"States={metric.explored_nodes:4d} | "
                        f"Time={metric.planning_time_ms:6.2f}ms | "
                        f"Makespan={show(metric.task_completion_time)} | {collision_str}"
                    )

        print("=" * 70)
        print(f"Experiment execution finished. Results saved to: {self.output_csv_path}")
        print("=" * 70)

        return current_results
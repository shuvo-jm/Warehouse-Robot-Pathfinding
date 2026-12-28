"""Multi-Robot Path Simulator for Warehouse Operations.

Responsible for:
1. Simulating synchronized multi-robot movement across discrete timesteps (t = 0, 1, 2, ...).
2. Supporting 4-directional motion (Up, Down, Left, Right) and stationary Wait (0, 0) actions.
3. Storing each robot's position at every single timestep (full simulation history).
4. Supporting end-to-end pickup and delivery tasks (Start -> Pickup -> Dispatch).
5. Feeding synchronized paths to CollisionDetector to record vertex and swap collisions
   without modifying the original planned paths.
6. Tracking waiting steps, makespan, total travel distance, and task completion status.
"""

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import config
from scenario.task_generator import RobotTask
from simulation.collision_detector import CollisionDetector, CollisionRecord


def assemble_mission_path(
    leg1_path: List[Tuple[int, int]],
    leg2_path: List[Tuple[int, int]],
    pickup_duration: Optional[int] = None,
    unloading_duration: Optional[int] = None,
) -> List[Tuple[int, int]]:
    """Combines Leg 1 (Start->Pickup) and Leg 2 (Pickup->Dispatch) with service stops.

    Inserts stationary dwell steps at pickup_pos for cargo loading and at dispatch_pos
    for cargo unloading so simulation timing and collision detection include service work.
    """
    if not leg1_path or not leg2_path:
        return []

    p_dur = config.PICKUP_SERVICE_DURATION if pickup_duration is None else max(0, pickup_duration)
    u_dur = config.UNLOADING_SERVICE_DURATION if unloading_duration is None else max(0, unloading_duration)

    pickup_cell = leg1_path[-1]
    dispatch_cell = leg2_path[-1]

    return (
        list(leg1_path)
        + [pickup_cell] * p_dur
        + list(leg2_path[1:])
        + [dispatch_cell] * u_dur
    )


@dataclass
class SimulationResult:
    """Overall outcome and metrics of a multi-robot simulation run.

    Attributes:
        makespan: Timestep when the last active robot finishes its mission.
        total_travel_distance: Total movement steps (excluding stationary waits) across all robots.
        total_waiting_steps: Total stationary wait actions taken by robots during execution.
        vertex_collisions: Total vertex collisions detected.
        swap_collisions: Total swap collisions detected.
        collision_records: Detailed list of every collision event.
        robot_paths: Synchronized position trajectories for each robot.
        robot_waiting_steps: Mapping of robot_id to their individual wait step count.
        task_completion_status: Mapping of robot_id to whether it reached its final destination.
        task_completion_times: Mapping of robot_id to the timestep it completed its mission.
        history: Step-by-step global snapshot list where history[t] = {robot_id: (x, y)}.
    """

    makespan: int
    total_travel_distance: int
    vertex_collisions: int
    swap_collisions: int
    robot_paths: Dict[int, List[Tuple[int, int]]]
    total_waiting_steps: int = 0
    total_pickup_service_steps: int = 0
    total_unloading_service_steps: int = 0
    collision_records: List[CollisionRecord] = field(default_factory=list)
    robot_waiting_steps: Dict[int, int] = field(default_factory=dict)
    task_completion_status: Dict[int, bool] = field(default_factory=dict)
    task_completion_times: Dict[int, Optional[int]] = field(default_factory=dict)
    history: List[Dict[int, Tuple[int, int]]] = field(default_factory=list)
    cargo_items: Dict[str, Any] = field(default_factory=dict)
    cargo_history: List[Dict[str, Dict[str, Any]]] = field(default_factory=list)
    order_metrics_history: List[Dict[str, int]] = field(default_factory=list)
    order_summary: Dict[str, int] = field(default_factory=dict)


class WarehouseSimulator:
    """Simulates simultaneous execution of multiple robot trajectories."""

    def __init__(self):
        pass

    def simulate_paths(
        self,
        paths: Dict[int, List[Tuple[int, int]]],
        target_positions: Optional[Dict[int, Tuple[int, int]]] = None,
        tasks: Optional[List[RobotTask]] = None,
        grid=None,
        pickup_duration: Optional[int] = None,
        unloading_duration: Optional[int] = None,
    ) -> SimulationResult:
        """Executes a set of pre-planned trajectories synchronously across timesteps.

        Args:
            paths: Mapping of robot_id -> list of (x, y) coordinates.
            target_positions: Optional mapping of robot_id -> expected final destination (x, y).

        Returns:
            Comprehensive SimulationResult tracking collisions, distances, waits, and states.
        """
        if not paths:
            return SimulationResult(
                makespan=0,
                total_travel_distance=0,
                total_waiting_steps=0,
                total_pickup_service_steps=0,
                total_unloading_service_steps=0,
                vertex_collisions=0,
                swap_collisions=0,
                collision_records=[],
                robot_paths={},
                robot_waiting_steps={},
                task_completion_status={},
                task_completion_times={},
                history=[],
            )

        # 1. Calculate individual metrics before padding
        travel_distances: Dict[int, int] = {}
        waiting_steps: Dict[int, int] = {}
        completion_status: Dict[int, bool] = {}
        completion_times: Dict[int, Optional[int]] = {}

        for r_id, path in paths.items():
            if not path:
                travel_distances[r_id] = 0
                waiting_steps[r_id] = 0
                completion_status[r_id] = False
                completion_times[r_id] = None
                continue

            # Travel distance: steps where position actually changes
            dist = 0
            waits = 0
            for i in range(len(path) - 1):
                if path[i] != path[i + 1]:
                    dist += 1
                else:
                    waits += 1

            travel_distances[r_id] = dist
            waiting_steps[r_id] = waits
            completion_times[r_id] = len(path) - 1

            # Check target reached
            expected_target = target_positions.get(r_id) if target_positions else None
            if expected_target is not None:
                completion_status[r_id] = (path[-1] == expected_target)
            else:
                completion_status[r_id] = len(path) > 0

        # 2. Synchronize and pad trajectories so finished robots stay at goal
        padded_paths = CollisionDetector.pad_trajectories(paths)
        total_timesteps = max((len(p) for p in padded_paths.values()), default=0)
        makespan = max(0, total_timesteps - 1)

        # 3. Build step-by-step global snapshot history
        history: List[Dict[int, Tuple[int, int]]] = []
        for t in range(total_timesteps):
            snapshot: Dict[int, Tuple[int, int]] = {}
            for r_id, p in padded_paths.items():
                if p:
                    snapshot[r_id] = p[t]
            history.append(snapshot)

        # 4. Detect vertex and swap collisions
        collision_records = CollisionDetector.detect_collisions(paths)
        vertex_count = sum(1 for c in collision_records if c.collision_type == "VERTEX")
        swap_count = sum(1 for c in collision_records if c.collision_type == "SWAP")

        # 5. Track cargo order fulfillment lifecycle if tasks are provided
        cargo_items: Dict[str, Any] = {}
        cargo_history: List[Dict[str, Dict[str, Any]]] = []
        order_metrics_history: List[Dict[str, int]] = []
        order_summary: Dict[str, int] = {
            "total_orders": 0,
            "pending_pickups": 0,
            "active_deliveries": 0,
            "delivered_orders": 0,
            "failed_orders": 0,
        }
        if tasks:
            from simulation.cargo import CargoTracker
            tracker = CargoTracker(
                tasks,
                warehouse_map=grid,
                pickup_duration=pickup_duration,
                unloading_duration=unloading_duration,
            )
            tracker.bind_trajectories(paths)
            cargo_history = tracker.build_history(history)
            cargo_items = {c_id: item for c_id, item in tracker.cargo_items.items()}
            order_metrics_history = [
                tracker.get_order_metrics_at(t) for t in range(total_timesteps)
            ]
            if order_metrics_history:
                order_summary = order_metrics_history[-1]
            else:
                order_summary = tracker.get_order_metrics_at(0)

        # Separate cargo service dwell from ordinary traffic/coordination waits.
        pickup_service_by_robot: Dict[int, int] = {}
        unloading_service_by_robot: Dict[int, int] = {}

        for item in cargo_items.values():
            robot_id = item.assigned_robot_id

            if (
                item.pickup_start_timestep is not None
                and item.pickup_completion_timestep is not None
            ):
                pickup_steps = max(
                    0,
                    item.pickup_completion_timestep - item.pickup_start_timestep,
                )
                pickup_service_by_robot[robot_id] = (
                    pickup_service_by_robot.get(robot_id, 0) + pickup_steps
                )

            if (
                item.unloading_start_timestep is not None
                and item.delivery_completion_timestep is not None
            ):
                unloading_steps = max(
                    0,
                    item.delivery_completion_timestep - item.unloading_start_timestep,
                )
                unloading_service_by_robot[robot_id] = (
                    unloading_service_by_robot.get(robot_id, 0) + unloading_steps
                )

        total_pickup_service_steps = sum(pickup_service_by_robot.values())
        total_unloading_service_steps = sum(unloading_service_by_robot.values())

        for robot_id in waiting_steps:
            service_steps = (
                pickup_service_by_robot.get(robot_id, 0)
                + unloading_service_by_robot.get(robot_id, 0)
            )
            waiting_steps[robot_id] = max(0, waiting_steps[robot_id] - service_steps)

        return SimulationResult(
            makespan=makespan,
            total_travel_distance=sum(travel_distances.values()),
            total_waiting_steps=sum(waiting_steps.values()),
            total_pickup_service_steps=total_pickup_service_steps,
            total_unloading_service_steps=total_unloading_service_steps,
            vertex_collisions=vertex_count,
            swap_collisions=swap_count,
            collision_records=collision_records,
            robot_paths=padded_paths,
            robot_waiting_steps=waiting_steps,
            task_completion_status=completion_status,
            task_completion_times=completion_times,
            history=history,
            cargo_items=cargo_items,
            cargo_history=cargo_history,
            order_metrics_history=order_metrics_history,
            order_summary=order_summary,
        )

    def simulate_tasks(
        self,
        tasks: List[RobotTask],
        planner,
        grid=None,
        pickup_duration: Optional[int] = None,
        unloading_duration: Optional[int] = None,
    ) -> SimulationResult:
        """Plans and simulates end-to-end pickup and delivery tasks for multiple robots.

        For each robot:
          Leg 1: start_pos -> pickup_pos (+ pickup_duration dwell)
          Leg 2: pickup_pos -> dispatch_pos (+ unloading_duration dwell)
        Concatenates legs and service stops into a full trajectory and simulates execution.
        """
        planned_paths: Dict[int, List[Tuple[int, int]]] = {}
        target_positions: Dict[int, Tuple[int, int]] = {}

        for task in tasks:
            r_id = task.robot_id
            target_positions[r_id] = task.dispatch_pos

            # Plan Leg 1: Start to Pickup
            leg1 = planner.plan_path(task.start_pos, task.pickup_pos, grid=grid)
            # Plan Leg 2: Pickup to Dispatch
            leg2 = planner.plan_path(task.pickup_pos, task.dispatch_pos, grid=grid)

            if leg1.success and leg2.success:
                planned_paths[r_id] = assemble_mission_path(
                    leg1.path,
                    leg2.path,
                    pickup_duration=pickup_duration,
                    unloading_duration=unloading_duration,
                )
            else:
                planned_paths[r_id] = []

        return self.simulate_paths(
            planned_paths,
            target_positions=target_positions,
            tasks=tasks,
            grid=grid,
            pickup_duration=pickup_duration,
            unloading_duration=unloading_duration,
        )

    def run(self, paths: Dict[int, List[Tuple[int, int]]]) -> SimulationResult:
        """Alias for simulate_paths for backwards compatibility."""
        return self.simulate_paths(paths)
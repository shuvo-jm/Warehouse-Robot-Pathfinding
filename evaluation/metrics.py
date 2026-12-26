"""Performance Metrics Collector for Multi-Agent Path Planning Experiments.

Movement, ordinary waiting, and cargo service dwell are reported separately.
"""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


@dataclass
class ExperimentMetrics:
    """Holds all benchmark metrics for a single experimental run."""

    scenario_id: str
    seed: int
    robot_count: int
    algorithm: str
    travel_distance: Optional[int]
    waiting_steps: Optional[int]
    explored_nodes: int
    planning_time_ms: float
    vertex_collisions: Optional[int]
    swap_collisions: Optional[int]
    task_completion_time: Optional[int]
    success: bool
    failure_reason: Optional[str] = None
    pickup_service_steps: int = 0
    unloading_service_steps: int = 0


class MetricsCalculator:
    """Computes benchmark metrics from planning and simulation results."""

    @staticmethod
    def calculate_travel_distance(paths: Dict[int, List[Tuple[int, int]]]) -> int:
        """Counts transitions where a robot changes position."""
        return sum(
            sum(1 for i in range(len(path) - 1) if path[i] != path[i + 1])
            for path in paths.values()
        )

    @staticmethod
    def calculate_waiting_steps(
        paths: Dict[int, List[Tuple[int, int]]],
        pickup_service_steps: int = 0,
        unloading_service_steps: int = 0,
    ) -> int:
        """Counts stationary transitions excluding known cargo service dwell."""
        stationary_steps = sum(
            sum(1 for i in range(len(path) - 1) if path[i] == path[i + 1])
            for path in paths.values()
        )
        service_steps = max(0, pickup_service_steps) + max(0, unloading_service_steps)
        return max(0, stationary_steps - service_steps)

    @staticmethod
    def calculate_service_steps(cargo_items: Dict[str, object]) -> Tuple[int, int]:
        """Returns total pickup and unloading service transitions from cargo timestamps."""
        pickup_total = 0
        unloading_total = 0

        for item in cargo_items.values():
            pickup_start = getattr(item, "pickup_start_timestep", None)
            pickup_end = getattr(item, "pickup_completion_timestep", None)
            unload_start = getattr(item, "unloading_start_timestep", None)
            unload_end = getattr(item, "delivery_completion_timestep", None)

            if pickup_start is not None and pickup_end is not None:
                pickup_total += max(0, pickup_end - pickup_start)

            if unload_start is not None and unload_end is not None:
                unloading_total += max(0, unload_end - unload_start)

        return pickup_total, unloading_total

    @staticmethod
    def calculate_completion_time(paths: Dict[int, List[Tuple[int, int]]]) -> int:
        """Returns the maximum final timestep among non-empty paths."""
        non_empty_paths = [path for path in paths.values() if path]
        if not non_empty_paths:
            return 0
        return max(len(path) - 1 for path in non_empty_paths)

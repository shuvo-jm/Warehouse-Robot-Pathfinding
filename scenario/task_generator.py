"""Task and Scenario Generator for Warehouse Robot Path Planning.

Responsible for:
1. Generating fixed-seed start, pickup, and dispatch tasks for robot fleets (3, 5, 8, 10 robots).
2. Assigning unique starting positions on the bottom row (y = 0).
3. Assigning pickup positions directly adjacent to shelf blocks.
4. Assigning unique dispatch positions on the top row (y = height - 1).
5. Ensuring all selected cells are free (walkable) and mutually reachable.
6. Ensuring 100% deterministic reproducibility given the same seed.
"""

from collections import deque
from dataclasses import dataclass
import random
from typing import Dict, List, Set, Tuple

import config
from scenario.map_generator import WarehouseMap

# Supported robot fleet configurations
SUPPORTED_ROBOT_COUNTS: Tuple[int, ...] = (3, 5, 8, 10)


@dataclass(frozen=True)
class RobotTask:
    """Represents an individual warehouse robot's mission.

    Attributes:
        robot_id: Unique integer identifier for the robot (0, 1, ...).
        start_pos: Coordinates (x, y) on the bottom row where the robot starts.
        pickup_pos: Coordinates (x, y) beside a shelf where items are retrieved.
        dispatch_pos: Coordinates (x, y) on the top row where items are delivered.
    """

    robot_id: int
    start_pos: Tuple[int, int]
    pickup_pos: Tuple[int, int]
    dispatch_pos: Tuple[int, int]

    @property
    def start(self) -> Tuple[int, int]:
        """Backwards-compatible alias for start_pos."""
        return self.start_pos

    @property
    def pickup(self) -> Tuple[int, int]:
        """Convenient alias for pickup_pos."""
        return self.pickup_pos

    @property
    def dispatch(self) -> Tuple[int, int]:
        """Convenient alias for dispatch_pos."""
        return self.dispatch_pos

    @property
    def goal(self) -> Tuple[int, int]:
        """Backwards-compatible alias for dispatch_pos."""
        return self.dispatch_pos


@dataclass
class Scenario:
    """Represents a multi-robot task scenario with a specific seed and robot count."""

    seed: int
    robot_count: int
    tasks: List[RobotTask]


def is_cell_beside_shelf(grid: WarehouseMap, cell: Tuple[int, int]) -> bool:
    """Checks if a walkable cell is directly adjacent (4-connected) to at least one shelf obstacle."""
    if not grid.is_walkable(cell):
        return False
    x, y = cell
    for dx, dy in config.MOVE_DIRECTIONS:
        adj = (x + dx, y + dy)
        if adj in grid.obstacles:
            return True
    return False


def get_pickup_candidate_cells(grid: WarehouseMap) -> List[Tuple[int, int]]:
    """Returns a deterministically sorted list of all walkable cells adjacent to shelves."""
    candidates = [cell for cell in grid.walkable_cells if is_cell_beside_shelf(grid, cell)]
    return sorted(candidates)


def check_reachability(grid: WarehouseMap, start: Tuple[int, int], target: Tuple[int, int]) -> bool:
    """Performs a Breadth-First Search (BFS) to guarantee target is reachable from start."""
    if not grid.is_walkable(start) or not grid.is_walkable(target):
        return False
    if start == target:
        return True

    visited: Set[Tuple[int, int]] = {start}
    queue: deque[Tuple[int, int]] = deque([start])

    while queue:
        current = queue.popleft()
        if current == target:
            return True
        for neighbor in grid.get_neighbors(current):
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append(neighbor)
    return False


def generate_robot_tasks(
    grid: WarehouseMap,
    robot_count: int,
    seed: int,
) -> List[RobotTask]:
    """Generates deterministic, validated tasks for a multi-robot fleet.

    Args:
        grid: WarehouseMap instance representing the warehouse floor and obstacles.
        robot_count: Number of robots (must be 3, 5, 8, or 10).
        seed: Random seed for 100% reproducible scenario generation.

    Returns:
        List of RobotTask objects with unique starts on bottom row, valid pickups beside
        shelves, and unique dispatches on top row.

    Raises:
        ValueError: If robot_count is not in (3, 5, 8, 10), or if grid lacks sufficient cells.
        RuntimeError: If any generated position is unreachable.
    """
    if robot_count not in SUPPORTED_ROBOT_COUNTS:
        raise ValueError(
            f"Invalid robot_count: {robot_count}. "
            f"Supported robot configurations are: {list(SUPPORTED_ROBOT_COUNTS)}."
        )

    if grid is None:
        grid = WarehouseMap()

    rng = random.Random(seed)

    # 1. Identify and sort candidate cells for determinism
    bottom_row_y = 0
    top_row_y = grid.height - 1

    bottom_row_cells = sorted(
        [cell for cell in grid.walkable_cells if cell[1] == bottom_row_y]
    )
    top_row_cells = sorted(
        [cell for cell in grid.walkable_cells if cell[1] == top_row_y]
    )
    pickup_cells = get_pickup_candidate_cells(grid)

    # 2. Validate cell availability
    if len(bottom_row_cells) < robot_count:
        raise ValueError(
            f"Not enough free cells on bottom row (available: {len(bottom_row_cells)}, needed: {robot_count})."
        )
    if len(top_row_cells) < robot_count:
        raise ValueError(
            f"Not enough free cells on top row (available: {len(top_row_cells)}, needed: {robot_count})."
        )
    if len(pickup_cells) < robot_count:
        raise ValueError(
            f"Not enough free pickup cells beside shelves (available: {len(pickup_cells)}, needed: {robot_count})."
        )

    # 3. Sample unique positions without replacement
    sampled_starts = rng.sample(bottom_row_cells, robot_count)
    sampled_dispatches = rng.sample(top_row_cells, robot_count)
    sampled_pickups = rng.sample(pickup_cells, robot_count)

    # 4. Construct and validate each robot's task
    tasks: List[RobotTask] = []
    for i in range(robot_count):
        start = sampled_starts[i]
        pickup = sampled_pickups[i]
        dispatch = sampled_dispatches[i]

        # Verify walkability
        if not grid.is_walkable(start):
            raise ValueError(f"Start cell {start} is not walkable.")
        if not grid.is_walkable(pickup):
            raise ValueError(f"Pickup cell {pickup} is not walkable.")
        if not grid.is_walkable(dispatch):
            raise ValueError(f"Dispatch cell {dispatch} is not walkable.")

        # Verify pickup is adjacent to a shelf
        if not is_cell_beside_shelf(grid, pickup):
            raise ValueError(f"Pickup cell {pickup} is not beside any shelf.")

        # Verify reachability: start -> pickup and pickup -> dispatch
        if not check_reachability(grid, start, pickup):
            raise RuntimeError(f"Pickup position {pickup} is unreachable from start {start}.")
        if not check_reachability(grid, pickup, dispatch):
            raise RuntimeError(f"Dispatch position {dispatch} is unreachable from pickup {pickup}.")

        tasks.append(
            RobotTask(
                robot_id=i,
                start_pos=start,
                pickup_pos=pickup,
                dispatch_pos=dispatch,
            )
        )

    return tasks


class TaskGenerator:
    """Generates reproducible multi-robot scenarios using pseudo-random seeds."""

    def __init__(self, warehouse_map: WarehouseMap):
        self.map = warehouse_map

    def generate_scenario(self, seed: int, robot_count: int) -> Scenario:
        """Generates a reproducible scenario with unique starts, pickups, and dispatches."""
        tasks = generate_robot_tasks(self.map, robot_count=robot_count, seed=seed)
        return Scenario(seed=seed, robot_count=robot_count, tasks=tasks)
from dataclasses import dataclass
import heapq
import itertools
import time
from typing import Dict, List, Optional, Set, Tuple

from scenario.map_generator import WarehouseMap


@dataclass
class SearchResult:
    path: List[Tuple[int, int]]
    path_length: int = 0
    explored_nodes: int = 0
    planning_time_ms: float = 0.0
    success: bool = False
    failure_reason: Optional[str] = None

    def __post_init__(self):
        # Automatically compute path_length if path is present and length was 0
        if self.success and self.path and self.path_length == 0:
            self.path_length = max(0, len(self.path) - 1)


def manhattan_distance(a: Tuple[int, int], b: Tuple[int, int]) -> int:
    """Computes the L1 Manhattan distance between two 2D coordinates."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar_search(
    grid: WarehouseMap,
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> SearchResult:
    
    start_timer = time.perf_counter()

    # 1. Validate start position
    if not hasattr(grid, "in_bounds") or not grid.in_bounds(start):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=False,
            failure_reason=f"Start position {start} is outside the grid boundaries.",
        )

    if not grid.is_walkable(start):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=False,
            failure_reason=f"Start position {start} is inside an obstacle.",
        )

    # 2. Validate goal position
    if not grid.in_bounds(goal):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=False,
            failure_reason=f"Goal position {goal} is outside the grid boundaries.",
        )

    if not grid.is_walkable(goal):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=False,
            failure_reason=f"Goal position {goal} is inside an obstacle.",
        )

    # 3. Handle trivial case: start == goal
    if start == goal:
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[start],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=True,
            failure_reason=None,
        )

    # 4. Initialize A* data structures
    counter = itertools.count()
    h_start = manhattan_distance(start, goal)
    open_heap: List[Tuple[int, int, int, Tuple[int, int]]] = [
        (h_start, h_start, next(counter), start)
    ]

    # g_score maps cell -> lowest known path cost from start
    g_score: Dict[Tuple[int, int], int] = {start: 0}

    # came_from maps cell -> preceding cell along the optimal path
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}

    # closed_set tracks expanded nodes to avoid re-evaluation
    closed_set: Set[Tuple[int, int]] = set()

    explored_nodes = 0

    # 5. Search loop
    while open_heap:
        f, h, _, current = heapq.heappop(open_heap)

        if current in closed_set:
            continue

        closed_set.add(current)
        explored_nodes += 1

        # Goal reached
        if current == goal:
            # Reconstruct path backwards from goal to start
            path = []
            curr = goal
            while curr in came_from:
                path.append(curr)
                curr = came_from[curr]
            path.append(start)
            path.reverse()

            elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
            return SearchResult(
                path=path,
                path_length=len(path) - 1,
                explored_nodes=explored_nodes,
                planning_time_ms=round(elapsed_ms, 3),
                success=True,
                failure_reason=None,
            )

        # Retrieve 4-connected walkable neighbors
        if hasattr(grid, "get_neighbors"):
            neighbors = grid.get_neighbors(current)
        else:
            # Fallback 4-direction check
            neighbors = []
            for dx, dy in [(0, 1), (0, -1), (-1, 0), (1, 0)]:
                nxt = (current[0] + dx, current[1] + dy)
                if grid.in_bounds(nxt) and grid.is_walkable(nxt):
                    neighbors.append(nxt)

        tentative_g = g_score[current] + 1

        for neighbor in neighbors:
            if not grid.is_walkable(neighbor):
                continue
            if neighbor in closed_set:
                continue

            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                h_neighbor = manhattan_distance(neighbor, goal)
                f_neighbor = tentative_g + h_neighbor
                heapq.heappush(
                    open_heap,
                    (f_neighbor, h_neighbor, next(counter), neighbor),
                )

    # 6. Open set exhausted without finding goal: unreachable
    elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
    return SearchResult(
        path=[],
        path_length=0,
        explored_nodes=explored_nodes,
        planning_time_ms=round(elapsed_ms, 3),
        success=False,
        failure_reason=f"Goal position {goal} is unreachable from start {start}.",
    )


class AStarPlanner:
    """Standard 2D A* Path Planner class wrapper."""

    def __init__(self, warehouse_map: Optional[WarehouseMap] = None):
        self.map = warehouse_map

    @staticmethod
    def heuristic(a: Tuple[int, int], b: Tuple[int, int]) -> int:
        """Computes Manhattan distance heuristic between two cells."""
        return manhattan_distance(a, b)

    def plan_path(
        self,
        start: Tuple[int, int],
        goal: Tuple[int, int],
        grid: Optional[WarehouseMap] = None,
    ) -> SearchResult:
        """Plans a path from start to goal using A* search."""
        active_grid = grid if grid is not None else self.map
        if active_grid is None:
            active_grid = WarehouseMap()
        return astar_search(active_grid, start, goal)

    plan = plan_path
"""Dijkstra's Algorithm (Static 2D Grid).

Responsible for:
1. Finding the optimal shortest path using Uniform-Cost Search (no heuristic: h(n) = 0).
2. Serving as the uninformed search baseline against informed A* search.
3. Using a min-priority queue (heapq) ordered strictly by path cost g(n).
4. Supporting 4-connected grid movement (Up, Down, Left, Right).
5. Avoiding shelf obstacles and respecting boundaries.
6. Tracking explored nodes and measuring execution time in milliseconds.
7. Safely handling unreachable destinations and edge cases.
8. Returning the identical SearchResult data structure as A*.
"""

import heapq
import itertools
import time
from typing import Dict, List, Optional, Set, Tuple

from algorithms.astar import SearchResult
from scenario.map_generator import WarehouseMap


def dijkstra_search(
    grid: WarehouseMap,
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> SearchResult:
    """Executes Dijkstra's algorithm (uniform-cost search) from start to goal.

    Args:
        grid: Grid or WarehouseMap object supporting in_bounds, is_walkable, and get_neighbors.
        start: Starting (x, y) coordinate.
        goal: Target (x, y) coordinate.

    Returns:
        SearchResult containing the optimal path, length, explored nodes, and planning time.
    """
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

    # 4. Initialize Dijkstra data structures
    # Priority queue entries: (cost, tie_breaker_counter, current_cell)
    # Unlike A*, priority is purely path cost g(n) without any heuristic guidance.
    counter = itertools.count()
    open_heap: List[Tuple[int, int, Tuple[int, int]]] = [(0, next(counter), start)]

    # g_score maps cell -> lowest known path cost from start
    g_score: Dict[Tuple[int, int], int] = {start: 0}

    # came_from maps cell -> predecessor cell along optimal path
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}

    # closed_set tracks expanded nodes
    closed_set: Set[Tuple[int, int]] = set()

    explored_nodes = 0

    # 5. Search loop
    while open_heap:
        cost, _, current = heapq.heappop(open_heap)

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
            neighbors = []
            for dx, dy in [(0, 1), (0, -1), (-1, 0), (1, 0)]:
                nxt = (current[0] + dx, current[1] + dy)
                if grid.in_bounds(nxt) and grid.is_walkable(nxt):
                    neighbors.append(nxt)

        tentative_g = cost + 1

        for neighbor in neighbors:
            if not grid.is_walkable(neighbor):
                continue
            if neighbor in closed_set:
                continue

            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                heapq.heappush(open_heap, (tentative_g, next(counter), neighbor))

    # 6. Open set exhausted without finding goal
    elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
    return SearchResult(
        path=[],
        path_length=0,
        explored_nodes=explored_nodes,
        planning_time_ms=round(elapsed_ms, 3),
        success=False,
        failure_reason=f"Goal position {goal} is unreachable from start {start}.",
    )


class DijkstraPlanner:
    """Standard 2D Dijkstra Path Planner class wrapper."""

    def __init__(self, warehouse_map: Optional[WarehouseMap] = None):
        self.map = warehouse_map

    def plan_path(
        self,
        start: Tuple[int, int],
        goal: Tuple[int, int],
        grid: Optional[WarehouseMap] = None,
    ) -> SearchResult:
        """Plans an optimal path from start to goal using Dijkstra's algorithm."""
        active_grid = grid if grid is not None else self.map
        if active_grid is None:
            active_grid = WarehouseMap()
        return dijkstra_search(active_grid, start, goal)

    plan = plan_path

from collections import deque
import unittest
from typing import List, Set, Tuple

from algorithms.astar import AStarPlanner, astar_search, manhattan_distance
from scenario.map_generator import WarehouseMap


class MockGrid:
    """A lightweight 2D grid for unit testing with custom dimensions and obstacles."""

    def __init__(self, width: int, height: int, obstacles: Set[Tuple[int, int]] = None):
        self.width = width
        self.height = height
        self.obstacles: Set[Tuple[int, int]] = set(obstacles or [])

    def in_bounds(self, cell: Tuple[int, int]) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def is_walkable(self, cell: Tuple[int, int]) -> bool:
        return self.in_bounds(cell) and cell not in self.obstacles

    def get_neighbors(self, cell: Tuple[int, int]) -> List[Tuple[int, int]]:
        x, y = cell
        neighbors = []
        for dx, dy in [(0, 1), (0, -1), (-1, 0), (1, 0)]:
            nxt = (x + dx, y + dy)
            if self.is_walkable(nxt):
                neighbors.append(nxt)
        return neighbors


def bfs_shortest_distance(grid, start: Tuple[int, int], goal: Tuple[int, int]) -> int:
    """Ground truth BFS solver to verify A* optimality on unweighted graphs."""
    if start == goal:
        return 0
    visited = {start}
    queue = deque([(start, 0)])
    while queue:
        curr, dist = queue.popleft()
        if curr == goal:
            return dist
        for nxt in grid.get_neighbors(curr):
            if nxt not in visited:
                visited.add(nxt)
                queue.append((nxt, dist + 1))
    return -1


class TestAStarSearch(unittest.TestCase):
    """Test suite for A* search requirements."""

    def setUp(self):
        self.planner = AStarPlanner()
        self.warehouse = WarehouseMap()

    def test_1_small_5x5_grid(self):
        """Requirement 1: Start with a small 5x5 test grid."""
        grid = MockGrid(5, 5)
        start = (0, 0)
        goal = (4, 4)

        result = astar_search(grid, start, goal)

        self.assertTrue(result.success)
        self.assertEqual(result.path_length, 8)  
        self.assertEqual(len(result.path), 9)   
        self.assertEqual(result.path[0], start)
        self.assertEqual(result.path[-1], goal)
        self.assertGreater(result.explored_nodes, 0)
        self.assertGreaterEqual(result.planning_time_ms, 0.0)
        self.assertIsNone(result.failure_reason)

    def test_2_obstacle_avoidance(self):
        """Requirement 2: Navigate around obstacles without colliding."""
       
        obstacles = {(2, 0), (2, 1), (2, 2), (2, 3)}
        grid = MockGrid(5, 5, obstacles=obstacles)

        start = (0, 0)
        goal = (4, 0)

        result = astar_search(grid, start, goal)

        self.assertTrue(result.success)
        self.assertNotIn((2, 0), result.path)
        self.assertNotIn((2, 1), result.path)
        self.assertNotIn((2, 2), result.path)
        self.assertNotIn((2, 3), result.path)

        # Expected path must go through (2, 4): detour length = 4 up + 4 down + 4 right = 12
        self.assertEqual(result.path_length, 12)
        self.assertIn((2, 4), result.path)

    def test_3_start_equals_goal(self):
        """Requirement 3: Start equals goal returns success with path of length 0."""
        grid = MockGrid(5, 5)
        pos = (2, 2)

        result = astar_search(grid, pos, pos)

        self.assertTrue(result.success)
        self.assertEqual(result.path, [pos])
        self.assertEqual(result.path_length, 0)
        self.assertEqual(result.explored_nodes, 0)
        self.assertIsNone(result.failure_reason)

    def test_4_unreachable_destination(self):
        """Requirement 4: Handle unreachable destinations safely."""
        # Case A: Goal completely boxed in by obstacles
        boxed_obstacles = {(3, 4), (4, 3)}  # Wall around (4, 4) in 5x5 grid
        grid = MockGrid(5, 5, obstacles=boxed_obstacles)
        result_boxed = astar_search(grid, (0, 0), (4, 4))

        self.assertFalse(result_boxed.success)
        self.assertEqual(result_boxed.path, [])
        self.assertEqual(result_boxed.path_length, 0)
        self.assertIsNotNone(result_boxed.failure_reason)
        self.assertIn("unreachable", result_boxed.failure_reason.lower())

        # Case B: Start is inside an obstacle
        obs_grid = MockGrid(5, 5, obstacles={(1, 1)})
        result_start_obs = astar_search(obs_grid, (1, 1), (4, 4))
        self.assertFalse(result_start_obs.success)
        self.assertIn("obstacle", result_start_obs.failure_reason.lower())

        # Case C: Goal is outside grid boundaries
        result_out_of_bounds = astar_search(grid, (0, 0), (10, 10))
        self.assertFalse(result_out_of_bounds.success)
        self.assertIn("boundaries", result_out_of_bounds.failure_reason.lower())

    def test_5_path_validity(self):
        """Requirement 5: Test path continuity, bounds, and step-by-step validity."""
        # 10x10 maze-like obstacle layout
        obstacles = {(i, 3) for i in range(1, 9)} | {(i, 7) for i in range(0, 8)}
        grid = MockGrid(10, 10, obstacles=obstacles)

        start = (0, 0)
        goal = (9, 9)

        result = astar_search(grid, start, goal)
        self.assertTrue(result.success)

        path = result.path
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)

        for i in range(len(path) - 1):
            curr = path[i]
            nxt = path[i + 1]

            # In bounds and walkable
            self.assertTrue(grid.is_walkable(curr))
            self.assertTrue(grid.is_walkable(nxt))

            # Exactly 4-connected step (distance is 1)
            step_distance = manhattan_distance(curr, nxt)
            self.assertEqual(step_distance, 1, f"Invalid jump from {curr} to {nxt}")

    def test_6_actual_warehouse_grid(self):
        """Requirement 6: Test on the actual 24x14 warehouse grid with 8 shelf blocks."""
        # Start at bottom row aisle (0, 0) and goal at top row dispatch (23, 13)
        start = (0, 0)
        goal = (23, 13)

        result = self.planner.plan_path(start, goal, grid=self.warehouse)

        self.assertTrue(result.success)
        self.assertEqual(result.path[0], start)
        self.assertEqual(result.path[-1], goal)

        # None of the cells in the path can be a shelf obstacle
        for cell in result.path:
            self.assertNotIn(cell, self.warehouse.obstacles)

        # Verify optimality by comparing with ground-truth BFS distance
        bfs_dist = bfs_shortest_distance(self.warehouse, start, goal)
        self.assertEqual(result.path_length, bfs_dist)

        # Verify path to a shelf pickup position
        pickup = (1, 10)  # Valid walkable pickup cell beside RACK-01
        self.assertTrue(self.warehouse.is_walkable(pickup))
        result_pickup = self.planner.plan_path(start, pickup, grid=self.warehouse)
        self.assertTrue(result_pickup.success)
        self.assertEqual(result_pickup.path[-1], pickup)


if __name__ == "__main__":
    unittest.main()
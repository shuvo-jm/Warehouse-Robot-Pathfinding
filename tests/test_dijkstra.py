"""Comparative Unit Tests for Dijkstra's Algorithm vs A* Search."""

import unittest
from typing import List, Set, Tuple

from algorithms.astar import AStarPlanner, astar_search, manhattan_distance
from algorithms.dijkstra import DijkstraPlanner, dijkstra_search
from scenario.map_generator import WarehouseMap


class MockGrid:
    """A lightweight 2D grid for algorithm comparison tests."""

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


class TestDijkstraSearch(unittest.TestCase):
    """Test suite comparing Dijkstra's Algorithm with A* Search."""

    def setUp(self):
        self.warehouse = WarehouseMap()
        self.astar = AStarPlanner(self.warehouse)
        self.dijkstra = DijkstraPlanner(self.warehouse)

    def test_1_small_5x5_grid(self):
        """Verify Dijkstra on a small 5x5 grid with obstacle."""
        obstacles = {(2, 0), (2, 1), (2, 2), (2, 3)}
        grid = MockGrid(5, 5, obstacles=obstacles)
        start = (0, 0)
        goal = (4, 0)

        result_dijkstra = dijkstra_search(grid, start, goal)
        result_astar = astar_search(grid, start, goal)

        self.assertTrue(result_dijkstra.success)
        self.assertTrue(result_astar.success)

        # Both must find an optimal path of length 12
        self.assertEqual(result_dijkstra.path_length, 12)
        self.assertEqual(result_dijkstra.path_length, result_astar.path_length)

    def test_2_start_equals_goal(self):
        """Verify trivial start == goal case."""
        grid = MockGrid(5, 5)
        pos = (1, 3)

        result = dijkstra_search(grid, pos, pos)
        self.assertTrue(result.success)
        self.assertEqual(result.path, [pos])
        self.assertEqual(result.path_length, 0)
        self.assertEqual(result.explored_nodes, 0)

    def test_3_unreachable_destination(self):
        """Verify unreachable destination handled safely."""
        obstacles = {(3, 4), (4, 3)}  # Wall boxing (4, 4) in 5x5 grid
        grid = MockGrid(5, 5, obstacles=obstacles)

        result = dijkstra_search(grid, (0, 0), (4, 4))
        self.assertFalse(result.success)
        self.assertEqual(result.path, [])
        self.assertIn("unreachable", result.failure_reason.lower())

    def test_4_identical_optimal_path_lengths_on_warehouse(self):
        """Requirement 1, 2, 4: Compare A* and Dijkstra on identical warehouse pairs.
        
        Verifies that for multiple distinct (start, goal) pairs:
        - Both algorithms find paths successfully.
        - Optimal path lengths are strictly identical.
        """
        test_pairs = [
            ((0, 0), (23, 13)),   # Bottom-left to top-right
            ((12, 0), (12, 13)),  # Center aisle crossing
            ((0, 6), (23, 6)),    # Middle horizontal cross-aisle
            ((2, 0), (1, 2)),     # Start to valid pickup beside RACK-09
            ((18, 0), (17, 10)),  # Start to valid pickup beside RACK-04
            ((5, 1), (20, 12)),   # Arbitrary cross-warehouse route
        ]

        for start, goal in test_pairs:
            with self.subTest(start=start, goal=goal):
                res_astar = self.astar.plan_path(start, goal)
                res_dijkstra = self.dijkstra.plan_path(start, goal)

                self.assertTrue(res_astar.success)
                self.assertTrue(res_dijkstra.success)

                # Optimality check: path lengths must be identical
                self.assertEqual(
                    res_dijkstra.path_length,
                    res_astar.path_length,
                    f"Path length mismatch between Dijkstra ({res_dijkstra.path_length}) "
                    f"and A* ({res_astar.path_length}) for {start} -> {goal}",
                )

    def test_5_path_validity(self):
        """Requirement 3: Verify Dijkstra path validity step-by-step."""
        start = (0, 0)
        goal = (23, 13)

        result = self.dijkstra.plan_path(start, goal)
        self.assertTrue(result.success)

        path = result.path
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)

        for i in range(len(path) - 1):
            curr = path[i]
            nxt = path[i + 1]

            # In bounds and not an obstacle
            self.assertTrue(self.warehouse.is_walkable(curr))
            self.assertTrue(self.warehouse.is_walkable(nxt))
            self.assertNotIn(curr, self.warehouse.obstacles)
            self.assertNotIn(nxt, self.warehouse.obstacles)

            # Strictly 4-connected step
            dist = manhattan_distance(curr, nxt)
            self.assertEqual(dist, 1, f"Invalid step transition from {curr} to {nxt}")

    def test_6_explored_nodes_comparison(self):
        """Requirement 5: A* must explore fewer or equal nodes compared to Dijkstra.
        
        Because A* uses Manhattan distance heuristic to guide search towards the goal,
        it prunes unpromising directions, whereas Dijkstra searches uniformly outward.
        """
        start = (0, 0)
        goal = (23, 13)

        res_astar = self.astar.plan_path(start, goal)
        res_dijkstra = self.dijkstra.plan_path(start, goal)

        # On a large 24x14 grid from (0,0) to (23,13), A* should explore substantially fewer nodes
        self.assertLess(
            res_astar.explored_nodes,
            res_dijkstra.explored_nodes,
            f"Expected A* to explore fewer nodes than Dijkstra, got A*={res_astar.explored_nodes}, "
            f"Dijkstra={res_dijkstra.explored_nodes}",
        )

        # Confirm non-negative planning times
        self.assertGreaterEqual(res_astar.planning_time_ms, 0.0)
        self.assertGreaterEqual(res_dijkstra.planning_time_ms, 0.0)


if __name__ == "__main__":
    unittest.main()

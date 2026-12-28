"""Unit tests for warehouse robot collision detection."""

import unittest

from simulation.collision_detector import CollisionDetector


class MockGrid:
    """Simple grid for collision testing."""

    def __init__(self, width=5, height=5, obstacles=None):
        self.width = width
        self.height = height
        self.obstacles = obstacles or set()

    def in_bounds(self, position):
        x, y = position

        return (
            0 <= x < self.width
            and 0 <= y < self.height
        )

    def is_walkable(self, position):
        return (
            self.in_bounds(position)
            and position not in self.obstacles
        )


class TestCollisionDetection(unittest.TestCase):

    def test_vertex_collision(self):
        trajectories = {
            0: [(0, 0), (1, 0)],
            1: [(2, 0), (1, 0)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories
        )

        self.assertEqual(len(records), 1)
        self.assertEqual(records[0].collision_type, "VERTEX")
        self.assertEqual(records[0].timestep, 1)
        self.assertEqual(records[0].robot_ids, (0, 1))
        self.assertEqual(records[0].location, (1, 0))

    def test_swap_collision(self):
        trajectories = {
            0: [(0, 0), (1, 0)],
            1: [(1, 0), (0, 0)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories
        )

        self.assertEqual(len(records), 1)
        self.assertEqual(records[0].collision_type, "SWAP")
        self.assertEqual(records[0].timestep, 1)
        self.assertEqual(records[0].robot_ids, (0, 1))

    def test_stationary_wait_is_not_swap(self):
        trajectories = {
            0: [(1, 0), (1, 0)],
            1: [(2, 0), (1, 0)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories
        )

        swap_records = [
            item for item in records
            if item.collision_type == "SWAP"
        ]

        vertex_records = [
            item for item in records
            if item.collision_type == "VERTEX"
        ]

        self.assertEqual(len(swap_records), 0)
        self.assertEqual(len(vertex_records), 1)

    def test_collision_with_parked_robot(self):
        trajectories = {
            0: [(0, 1), (1, 1)],
            1: [(1, 3), (1, 2), (1, 2), (1, 1)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories
        )

        vertex_records = [
            item for item in records
            if item.collision_type == "VERTEX"
        ]

        self.assertEqual(len(vertex_records), 1)
        self.assertEqual(vertex_records[0].timestep, 3)

    def test_robot_obstacle_collision(self):
        grid = MockGrid(obstacles={(2, 2)})

        trajectories = {
            0: [(0, 0), (1, 0), (2, 2)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories,
            grid=grid,
        )

        obstacle_records = [
            item for item in records
            if item.collision_type == "OBSTACLE"
        ]

        self.assertEqual(len(obstacle_records), 1)
        self.assertEqual(obstacle_records[0].robot_ids, (0,))
        self.assertEqual(obstacle_records[0].location, (2, 2))
        self.assertEqual(obstacle_records[0].timestep, 2)

    def test_robot_outside_grid(self):
        grid = MockGrid()

        trajectories = {
            0: [(0, 0), (5, 2)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories,
            grid=grid,
        )

        self.assertEqual(len(records), 1)
        self.assertEqual(records[0].collision_type, "OBSTACLE")

    def test_no_collision(self):
        trajectories = {
            0: [(0, 0), (1, 0), (2, 0)],
            1: [(0, 1), (1, 1), (2, 1)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories
        )

        self.assertEqual(len(records), 0)

    def test_empty_trajectories(self):
        records = CollisionDetector.detect_collisions({})

        self.assertEqual(records, [])

    def test_empty_path_is_ignored(self):
        trajectories = {
            0: [],
            1: [(0, 0), (1, 0)],
        }

        records = CollisionDetector.detect_collisions(
            trajectories
        )

        self.assertEqual(records, [])

    def test_collision_count(self):
        trajectories = {
            0: [(0, 0), (1, 0)],
            1: [(2, 0), (1, 0)],
        }

        vertex_count, swap_count = (
            CollisionDetector.count_collisions(trajectories)
        )

        self.assertEqual(vertex_count, 1)
        self.assertEqual(swap_count, 0)

    def test_obstacle_collision_count(self):
        grid = MockGrid(obstacles={(2, 2)})

        trajectories = {
            0: [(0, 0), (2, 2)],
        }

        count = CollisionDetector.count_obstacle_collisions(
            trajectories,
            grid,
        )

        self.assertEqual(count, 1)


if __name__ == "__main__":
    unittest.main()

"""Tests for Robot Task and Scenario Generation."""

import unittest
from scenario.map_generator import WarehouseMap
from scenario.task_generator import (
    generate_robot_tasks,
    is_cell_beside_shelf,
    check_reachability,
    RobotTask,
    TaskGenerator,
    SUPPORTED_ROBOT_COUNTS,
)
import config


class TestTaskGenerator(unittest.TestCase):
    """Verifies task generation properties, constraints, and seed reproducibility."""

    def setUp(self):
        self.map = WarehouseMap()
        self.generator = TaskGenerator(self.map)

    def test_supported_robot_counts(self):
        """Requirement 1: Must support 3, 5, 8, and 10 robots."""
        for count in [3, 5, 8, 10]:
            tasks = generate_robot_tasks(self.map, robot_count=count, seed=42)
            self.assertEqual(len(tasks), count)
            # Verify robot IDs are 0 to count-1
            ids = [t.robot_id for t in tasks]
            self.assertEqual(ids, list(range(count)))

    def test_invalid_robot_counts_raise_value_error(self):
        """Requirement: Unsupported robot counts must raise a ValueError."""
        invalid_counts = [-1, 0, 1, 2, 4, 6, 7, 9, 11, 15, 50]
        for count in invalid_counts:
            with self.subTest(count=count):
                with self.assertRaises(ValueError):
                    generate_robot_tasks(self.map, robot_count=count, seed=42)

    def test_starts_on_bottom_row_and_unique(self):
        """Requirement 2: Starts must be on the bottom row (y=0) and strictly unique."""
        for count in [3, 5, 8, 10]:
            tasks = generate_robot_tasks(self.map, robot_count=count, seed=123)
            starts = [t.start_pos for t in tasks]

            # All starts must be on row 0
            for start in starts:
                self.assertEqual(start[1], 0, f"Start {start} is not on bottom row (y=0)")
                self.assertTrue(self.map.is_walkable(start))

            # Starts must be unique
            self.assertEqual(len(starts), len(set(starts)), "Starting positions are not unique")

    def test_pickups_beside_shelves(self):
        """Requirement 3: Pickups must be walkable and adjacent to at least one shelf obstacle."""
        for count in [3, 5, 8, 10]:
            tasks = generate_robot_tasks(self.map, robot_count=count, seed=99)
            pickups = [t.pickup_pos for t in tasks]

            # Pickups must be beside shelves and walkable
            for pickup in pickups:
                self.assertTrue(self.map.is_walkable(pickup), f"Pickup {pickup} is not walkable")
                self.assertTrue(
                    is_cell_beside_shelf(self.map, pickup),
                    f"Pickup {pickup} is not adjacent to any shelf obstacle",
                )

            # Pickups must be unique
            self.assertEqual(len(pickups), len(set(pickups)), "Pickup positions are not unique")

    def test_dispatches_on_top_row_and_unique(self):
        """Requirement 4: Dispatches must be on the top row (y=13) and strictly unique."""
        top_y = self.map.height - 1
        for count in [3, 5, 8, 10]:
            tasks = generate_robot_tasks(self.map, robot_count=count, seed=77)
            dispatches = [t.dispatch_pos for t in tasks]

            # All dispatches must be on top row
            for dispatch in dispatches:
                self.assertEqual(
                    dispatch[1], top_y, f"Dispatch {dispatch} is not on top row (y={top_y})"
                )
                self.assertTrue(self.map.is_walkable(dispatch))

            # Dispatches must be unique
            self.assertEqual(len(dispatches), len(set(dispatches)), "Dispatch positions are not unique")

    def test_all_selected_cells_free(self):
        """Requirement 5: Every selected cell must not be an obstacle."""
        for count in [3, 5, 8, 10]:
            tasks = generate_robot_tasks(self.map, robot_count=count, seed=55)
            for t in tasks:
                self.assertTrue(self.map.is_walkable(t.start_pos))
                self.assertTrue(self.map.is_walkable(t.pickup_pos))
                self.assertTrue(self.map.is_walkable(t.dispatch_pos))
                self.assertNotIn(t.start_pos, self.map.obstacles)
                self.assertNotIn(t.pickup_pos, self.map.obstacles)
                self.assertNotIn(t.dispatch_pos, self.map.obstacles)

    def test_reachability(self):
        """Requirement 6: Ensure pickup and dispatch positions are reachable from start."""
        for count in [3, 5, 8, 10]:
            tasks = generate_robot_tasks(self.map, robot_count=count, seed=10)
            for t in tasks:
                self.assertTrue(
                    check_reachability(self.map, t.start_pos, t.pickup_pos),
                    f"Pickup {t.pickup_pos} unreachable from start {t.start_pos}",
                )
                self.assertTrue(
                    check_reachability(self.map, t.pickup_pos, t.dispatch_pos),
                    f"Dispatch {t.dispatch_pos} unreachable from pickup {t.pickup_pos}",
                )

    def test_seed_reproducibility(self):
        """Requirement 7: Fixed seeds must generate 100% reproducible tasks."""
        for seed in [1, 2, 15, 40]:
            tasks_run1 = generate_robot_tasks(self.map, robot_count=10, seed=seed)
            tasks_run2 = generate_robot_tasks(self.map, robot_count=10, seed=seed)
            self.assertEqual(tasks_run1, tasks_run2)

        # Different seeds should produce different tasks
        tasks_seed1 = generate_robot_tasks(self.map, robot_count=5, seed=1)
        tasks_seed2 = generate_robot_tasks(self.map, robot_count=5, seed=2)
        self.assertNotEqual(tasks_seed1, tasks_seed2)

    def test_task_data_structure_attributes(self):
        """Verifies RobotTask contains robot_id, start_pos, pickup_pos, dispatch_pos."""
        tasks = generate_robot_tasks(self.map, robot_count=3, seed=1)
        task = tasks[0]
        self.assertTrue(hasattr(task, "robot_id"))
        self.assertTrue(hasattr(task, "start_pos"))
        self.assertTrue(hasattr(task, "pickup_pos"))
        self.assertTrue(hasattr(task, "dispatch_pos"))
        # Verify backwards-compatibility aliases
        self.assertEqual(task.start, task.start_pos)
        self.assertEqual(task.goal, task.dispatch_pos)

    def test_task_generator_wrapper(self):
        """Verifies TaskGenerator.generate_scenario returns a Scenario object."""
        scenario = self.generator.generate_scenario(seed=7, robot_count=5)
        self.assertEqual(scenario.seed, 7)
        self.assertEqual(scenario.robot_count, 5)
        self.assertEqual(len(scenario.tasks), 5)


if __name__ == "__main__":
    unittest.main()
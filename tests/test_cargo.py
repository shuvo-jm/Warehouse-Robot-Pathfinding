
"""Unit tests for cargo lifecycle tracking and order fulfillment."""

import unittest
from types import SimpleNamespace

from simulation.cargo import (
    CargoItem,
    CargoState,
    CargoTracker,
    find_source_rack_for_pickup,
)


class MockWarehouseMap:
    """Simple warehouse map for cargo testing."""

    def __init__(self, width=24, height=14, obstacles=None):
        self.width = width
        self.height = height
        self.obstacles = obstacles or set()

    def in_bounds(self, position):
        x, y = position
        return 0 <= x < self.width and 0 <= y < self.height

    def is_walkable(self, position):
        return (
            self.in_bounds(position)
            and position not in self.obstacles
        )


class TestCargoManagement(unittest.TestCase):

    def setUp(self):
        self.warehouse_map = MockWarehouseMap(
            obstacles={(2, 10)}
        )

        self.task = SimpleNamespace(
            robot_id=0,
            start_pos=(0, 10),
            pickup_pos=(1, 10),
            dispatch_pos=(5, 10),
        )

        self.tracker = CargoTracker(
            tasks=[self.task],
            warehouse_map=self.warehouse_map,
            pickup_duration=2,
            unloading_duration=2,
        )

        self.cargo_id = "CRG-01"

        # Three consecutive pickup positions and
        # three consecutive destination positions.
        self.completed_path = (
            [(1, 10)] * 3
            + [(2, 10)]
            + [(5, 10)] * 3
        )

    def test_cargo_state_values(self):
        expected_states = {
            "WAITING_AT_RACK",
            "PICKUP_IN_PROGRESS",
            "LOADED_ON_ROBOT",
            "IN_TRANSIT",
            "UNLOADING",
            "DELIVERED",
        }

        actual_states = {
            state.value for state in CargoState
        }

        self.assertEqual(actual_states, expected_states)

    def test_find_source_rack_for_pickup(self):
        rack_id, rack_origin, rack_cell = (
            find_source_rack_for_pickup(
                (1, 10),
                self.warehouse_map,
            )
        )

        self.assertEqual(rack_id, "RACK-01")
        self.assertEqual(rack_origin, (2, 10))
        self.assertEqual(rack_cell, (2, 10))

    def test_missing_warehouse_map_raises_error(self):
        with self.assertRaises(ValueError):
            find_source_rack_for_pickup((1, 10))

    def test_non_walkable_pickup_raises_error(self):
        with self.assertRaises(ValueError):
            find_source_rack_for_pickup(
                (2, 10),
                self.warehouse_map,
            )

    def test_cargo_initialization(self):
        self.assertEqual(len(self.tracker.cargo_items), 1)
        self.assertIn(self.cargo_id, self.tracker.cargo_items)

        item = self.tracker.cargo_items[self.cargo_id]

        self.assertEqual(item.assigned_robot_id, 0)
        self.assertEqual(item.source_rack_id, "RACK-01")
        self.assertEqual(item.pickup_location, (1, 10))
        self.assertEqual(item.destination, (5, 10))
        self.assertEqual(
            item.current_state,
            CargoState.WAITING_AT_RACK,
        )

    def test_cargo_item_serialization(self):
        item = self.tracker.cargo_items[self.cargo_id]
        data = item.to_dict()

        self.assertEqual(data["cargo_id"], "CRG-01")
        self.assertEqual(data["assigned_robot_id"], 0)
        self.assertEqual(data["source_rack_id"], "RACK-01")
        self.assertEqual(data["source_rack_origin"], [2, 10])
        self.assertEqual(data["pickup_location"], [1, 10])
        self.assertEqual(data["destination"], [5, 10])
        self.assertEqual(
            data["current_state"],
            CargoState.WAITING_AT_RACK.value,
        )

    def test_pickup_and_unloading_milestones(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        item = self.tracker.cargo_items[self.cargo_id]

        self.assertEqual(item.pickup_start_timestep, 0)
        self.assertEqual(item.pickup_completion_timestep, 2)
        self.assertEqual(item.unloading_start_timestep, 4)
        self.assertEqual(item.delivery_completion_timestep, 6)

        self.assertEqual(item.current_state, CargoState.DELIVERED)
        self.assertFalse(item.failed)

    def test_cargo_lifecycle_over_time(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        expected_states = {
            0: CargoState.PICKUP_IN_PROGRESS,
            1: CargoState.PICKUP_IN_PROGRESS,
            2: CargoState.IN_TRANSIT,
            3: CargoState.IN_TRANSIT,
            4: CargoState.UNLOADING,
            5: CargoState.UNLOADING,
            6: CargoState.DELIVERED,
        }

        for timestep, expected_state in expected_states.items():
            with self.subTest(timestep=timestep):
                actual_state = self.tracker.get_cargo_state_at(
                    self.cargo_id,
                    timestep,
                )
                self.assertEqual(actual_state, expected_state)

    def test_missing_robot_trajectory_marks_cargo_failed(self):
        self.tracker.bind_trajectories({})

        item = self.tracker.cargo_items[self.cargo_id]

        self.assertTrue(item.failed)
        self.assertEqual(
            item.current_state,
            CargoState.WAITING_AT_RACK,
        )

        self.assertEqual(
            self.tracker.get_robot_task_state_at(0, 0),
            "FAILED",
        )

    def test_missing_pickup_service_marks_cargo_failed(self):
        path = [(0, 10), (1, 10), (2, 10)]

        self.tracker.bind_trajectories({0: path})

        item = self.tracker.cargo_items[self.cargo_id]

        self.assertTrue(item.failed)
        self.assertIsNone(item.pickup_start_timestep)

    def test_missing_unloading_service_marks_cargo_failed(self):
        path = (
            [(1, 10)] * 3
            + [(2, 10), (3, 10), (4, 10)]
        )

        self.tracker.bind_trajectories({0: path})

        item = self.tracker.cargo_items[self.cargo_id]

        self.assertTrue(item.failed)
        self.assertIsNone(item.unloading_start_timestep)

    def test_robot_task_states(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        expected_states = {
            0: "PICKING_UP",
            2: "DELIVERING",
            4: "UNLOADING",
            6: "COMPLETED",
        }

        for timestep, expected_state in expected_states.items():
            with self.subTest(timestep=timestep):
                actual_state = (
                    self.tracker.get_robot_task_state_at(
                        0,
                        timestep,
                    )
                )
                self.assertEqual(actual_state, expected_state)

    def test_robot_waiting_and_collision_states(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        waiting_state = self.tracker.get_robot_task_state_at(
            0,
            2,
            is_waiting_traffic=True,
        )

        collision_state = self.tracker.get_robot_task_state_at(
            0,
            2,
            has_collision=True,
        )

        self.assertEqual(waiting_state, "WAITING")
        self.assertEqual(collision_state, "CONFLICT")

    def test_unknown_robot_is_idle(self):
        state = self.tracker.get_robot_task_state_at(99, 0)

        self.assertEqual(state, "IDLE")

    def test_cargo_snapshot_before_pickup(self):
        snapshot = self.tracker.get_cargo_snapshot(
            self.cargo_id,
            0,
        )

        self.assertEqual(snapshot["state"], "WAITING_AT_RACK")
        self.assertEqual(snapshot["position"], (2, 10))
        self.assertFalse(snapshot["is_carried"])

    def test_cargo_snapshot_during_transport(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        snapshot = self.tracker.get_cargo_snapshot(
            self.cargo_id,
            3,
            {0: (2, 10)},
        )

        self.assertEqual(snapshot["state"], "IN_TRANSIT")
        self.assertEqual(snapshot["position"], (2, 10))
        self.assertTrue(snapshot["is_carried"])

    def test_cargo_snapshot_after_delivery(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        snapshot = self.tracker.get_cargo_snapshot(
            self.cargo_id,
            6,
        )

        self.assertEqual(snapshot["state"], "DELIVERED")
        self.assertEqual(snapshot["position"], (5, 10))
        self.assertFalse(snapshot["is_carried"])

    def test_order_metrics(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        initial_metrics = self.tracker.get_order_metrics_at(0)

        self.assertEqual(initial_metrics["total_orders"], 1)
        self.assertEqual(initial_metrics["pending_pickups"], 1)
        self.assertEqual(initial_metrics["active_deliveries"], 0)
        self.assertEqual(initial_metrics["delivered_orders"], 0)

        final_metrics = self.tracker.get_order_metrics_at(6)

        self.assertEqual(final_metrics["total_orders"], 1)
        self.assertEqual(final_metrics["pending_pickups"], 0)
        self.assertEqual(final_metrics["active_deliveries"], 0)
        self.assertEqual(final_metrics["delivered_orders"], 1)

    def test_failed_order_metrics(self):
        self.tracker.bind_trajectories({})

        metrics = self.tracker.get_order_metrics_at(0)

        self.assertEqual(metrics["total_orders"], 1)
        self.assertEqual(metrics["failed_orders"], 1)
        self.assertEqual(metrics["delivered_orders"], 0)

    def test_build_cargo_history(self):
        self.tracker.bind_trajectories({
            0: self.completed_path
        })

        robot_history = [
            {0: position}
            for position in self.completed_path
        ]

        history = self.tracker.build_history(robot_history)

        self.assertEqual(len(history), len(self.completed_path))
        self.assertIn(self.cargo_id, history[0])
        self.assertEqual(
            history[-1][self.cargo_id]["state"],
            "DELIVERED",
        )

    def test_get_manifest(self):
        manifest = self.tracker.get_manifest()

        self.assertEqual(len(manifest), 1)
        self.assertEqual(manifest[0]["cargo_id"], self.cargo_id)
        self.assertEqual(
            manifest[0]["current_state"],
            CargoState.WAITING_AT_RACK.value,
        )


if __name__ == "__main__":
    unittest.main()

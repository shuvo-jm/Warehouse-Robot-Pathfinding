
"""Cargo lifecycle tracking and order fulfillment for warehouse robots."""

from dataclasses import dataclass
from enum import Enum
from typing import Dict, List, Optional, Tuple


Position = Tuple[int, int]

try:
    import config
except ImportError:
    config = None


class CargoState(str, Enum):
    """Represents the lifecycle states of a cargo item."""

    WAITING_AT_RACK = "WAITING_AT_RACK"
    PICKUP_IN_PROGRESS = "PICKUP_IN_PROGRESS"
    LOADED_ON_ROBOT = "LOADED_ON_ROBOT"
    IN_TRANSIT = "IN_TRANSIT"
    UNLOADING = "UNLOADING"
    DELIVERED = "DELIVERED"


CARGO_PALETTE = [
    "#f59e0b",
    "#3b82f6",
    "#10b981",
    "#ef4444",
    "#8b5cf6",
    "#ec4899",
]


def find_source_rack_for_pickup(
    pickup_pos: Position,
    warehouse_map=None,
):
    """Find the shelf rack adjacent to a pickup location."""

    if warehouse_map is None:
        raise ValueError("A warehouse_map is required.")

    if not warehouse_map.is_walkable(pickup_pos):
        raise ValueError(f"Pickup position {pickup_pos} is not walkable.")

    if config is not None:
        directions = config.MOVE_DIRECTIONS
        shelf_origins = config.SHELF_BLOCK_ORIGINS
        shelf_width = config.SHELF_BLOCK_WIDTH
        shelf_height = config.SHELF_BLOCK_HEIGHT
    else:
        directions = [(0, 1), (0, -1), (-1, 0), (1, 0)]
        shelf_origins = []
        shelf_width = 1
        shelf_height = 1

    x, y = pickup_pos
    adjacent_cells = [
        (x + dx, y + dy)
        for dx, dy in directions
    ]

    for origin in shelf_origins:
        origin_x, origin_y = origin

        rack_cells = {
            (origin_x + dx, origin_y + dy)
            for dx in range(shelf_width)
            for dy in range(shelf_height)
        }

        for cell in adjacent_cells:
            if cell in rack_cells:
                rack_index = shelf_origins.index(origin) + 1
                rack_id = f"RACK-{rack_index:02d}"
                return rack_id, origin, cell

    # Fallback for maps without configured shelf origins.
    obstacles = getattr(warehouse_map, "obstacles", set())

    for cell in adjacent_cells:
        if cell in obstacles:
            return "RACK-UNKNOWN", cell, cell

    raise ValueError(
        f"No adjacent shelf rack found for pickup position {pickup_pos}."
    )


@dataclass
class CargoItem:
    """Stores cargo information and its delivery lifecycle."""

    cargo_id: str
    assigned_robot_id: int
    source_rack_id: str
    source_rack_origin: Position
    source_rack_cell: Position
    pickup_location: Position
    destination: Position

    current_state: CargoState = CargoState.WAITING_AT_RACK

    pickup_start_timestep: Optional[int] = None
    pickup_completion_timestep: Optional[int] = None
    unloading_start_timestep: Optional[int] = None
    delivery_completion_timestep: Optional[int] = None

    sku: str = ""
    weight_kg: float = 0.0
    color: str = "#f59e0b"
    failed: bool = False

    def to_dict(self) -> dict:
        """Convert the cargo item into a serializable dictionary."""

        return {
            "cargo_id": self.cargo_id,
            "assigned_robot_id": self.assigned_robot_id,
            "source_rack_id": self.source_rack_id,
            "source_rack_origin": list(self.source_rack_origin),
            "source_rack_cell": list(self.source_rack_cell),
            "pickup_location": list(self.pickup_location),
            "destination": list(self.destination),
            "current_state": self.current_state.value,
            "pickup_start_timestep": self.pickup_start_timestep,
            "pickup_completion_timestep": self.pickup_completion_timestep,
            "unloading_start_timestep": self.unloading_start_timestep,
            "delivery_completion_timestep": self.delivery_completion_timestep,
            "sku": self.sku,
            "weight_kg": self.weight_kg,
            "color": self.color,
            "failed": self.failed,
        }


class CargoTracker:
    """Tracks cargo assignments, service times, and delivery progress."""

    def __init__(
        self,
        tasks=None,
        warehouse_map=None,
        pickup_duration=None,
        unloading_duration=None,
    ):
        self.warehouse_map = warehouse_map

        self.pickup_duration = (
            pickup_duration
            if pickup_duration is not None
            else getattr(config, "PICKUP_SERVICE_DURATION", 2)
        )

        self.unloading_duration = (
            unloading_duration
            if unloading_duration is not None
            else getattr(config, "UNLOADING_SERVICE_DURATION", 2)
        )

        self.cargo_items: Dict[str, CargoItem] = {}
        self.robot_to_cargo: Dict[int, str] = {}

        if tasks:
            self.initialize_from_tasks(tasks)

    def initialize_from_tasks(self, tasks) -> None:
        """Create one cargo item for each robot task."""

        if self.warehouse_map is None:
            raise ValueError(
                "warehouse_map is required to initialize cargo items."
            )

        for task in tasks:
            robot_id = task.robot_id
            pickup_pos = task.pickup_pos
            destination = task.dispatch_pos

            rack_id, rack_origin, rack_cell = (
                find_source_rack_for_pickup(
                    pickup_pos,
                    self.warehouse_map,
                )
            )

            cargo_id = f"CRG-{robot_id + 1:02d}"

            palette_index = robot_id % len(CARGO_PALETTE)

            item = CargoItem(
                cargo_id=cargo_id,
                assigned_robot_id=robot_id,
                source_rack_id=rack_id,
                source_rack_origin=rack_origin,
                source_rack_cell=rack_cell,
                pickup_location=pickup_pos,
                destination=destination,
                sku=f"SKU-{8921 + robot_id}",
                weight_kg=round(5.0 + (robot_id * 1.5), 1),
                color=CARGO_PALETTE[palette_index],
            )

            self.cargo_items[cargo_id] = item
            self.robot_to_cargo[robot_id] = cargo_id

    @staticmethod
    def _find_service_start(
        path: List[Position],
        target: Position,
        service_duration: int,
    ) -> Optional[int]:
        """Find the first visit with enough consecutive service timesteps."""

        if not path:
            return None

        required_visits = service_duration + 1
        consecutive_visits = 0
        start_timestep = None

        for timestep, position in enumerate(path):
            if position == target:
                if consecutive_visits == 0:
                    start_timestep = timestep

                consecutive_visits += 1

                if consecutive_visits >= required_visits:
                    return start_timestep
            else:
                consecutive_visits = 0
                start_timestep = None

        return None

    def bind_trajectories(self, paths: Dict[int, List[Position]]) -> None:
        """Detect pickup and unloading milestones from robot trajectories."""

        for item in self.cargo_items.values():
            robot_path = paths.get(item.assigned_robot_id, [])

            if not robot_path:
                item.failed = True
                item.current_state = CargoState.WAITING_AT_RACK
                continue

            pickup_start = self._find_service_start(
                robot_path,
                item.pickup_location,
                self.pickup_duration,
            )

            if pickup_start is None:
                item.failed = True
                continue

            pickup_completion = pickup_start + self.pickup_duration

            unloading_start = self._find_service_start(
                robot_path[pickup_completion:],
                item.destination,
                self.unloading_duration,
            )

            if unloading_start is None:
                item.failed = True
                continue

            unloading_start += pickup_completion
            delivery_completion = (
                unloading_start + self.unloading_duration
            )

            item.pickup_start_timestep = pickup_start
            item.pickup_completion_timestep = pickup_completion
            item.unloading_start_timestep = unloading_start
            item.delivery_completion_timestep = delivery_completion
            item.current_state = CargoState.DELIVERED
            item.failed = False

    def get_cargo_state_at(
        self,
        cargo_id: str,
        timestep: int,
    ) -> CargoState:
        """Return the cargo lifecycle state at a given timestep."""

        item = self.cargo_items[cargo_id]

        if item.pickup_start_timestep is None:
            return CargoState.WAITING_AT_RACK

        if timestep < item.pickup_start_timestep:
            return CargoState.WAITING_AT_RACK

        if timestep < item.pickup_completion_timestep:
            return CargoState.PICKUP_IN_PROGRESS

        if item.unloading_start_timestep is None:
            return CargoState.LOADED_ON_ROBOT

        if timestep < item.unloading_start_timestep:
            return CargoState.IN_TRANSIT

        if timestep < item.delivery_completion_timestep:
            return CargoState.UNLOADING

        return CargoState.DELIVERED

    def get_robot_task_state_at(
        self,
        robot_id: int,
        timestep: int,
        is_waiting_traffic: bool = False,
        has_collision: bool = False,
    ) -> str:
        """Return the task state of a robot at a given timestep."""

        cargo_id = self.robot_to_cargo.get(robot_id)

        if cargo_id is None:
            return "IDLE"

        item = self.cargo_items[cargo_id]

        if has_collision:
            return "CONFLICT"

        if item.failed:
            return "FAILED"

        state = self.get_cargo_state_at(cargo_id, timestep)

        if is_waiting_traffic:
            return "WAITING"

        if state == CargoState.WAITING_AT_RACK:
            return "MOVING_TO_PICKUP"

        if state == CargoState.PICKUP_IN_PROGRESS:
            return "PICKING_UP"

        if state == CargoState.LOADED_ON_ROBOT:
            return "LOADED"

        if state == CargoState.IN_TRANSIT:
            return "DELIVERING"

        if state == CargoState.UNLOADING:
            return "UNLOADING"

        return "COMPLETED"

    def get_cargo_snapshot(
        self,
        cargo_id: str,
        timestep: int,
        robot_history_at_t=None,
    ) -> dict:
        """Return a visualizable snapshot of one cargo item."""

        item = self.cargo_items[cargo_id]
        state = self.get_cargo_state_at(cargo_id, timestep)

        robot_position = None

        if robot_history_at_t is not None:
            robot_position = robot_history_at_t.get(
                item.assigned_robot_id
            )

        is_carried = state in (
            CargoState.LOADED_ON_ROBOT,
            CargoState.IN_TRANSIT,
        )

        if is_carried and robot_position is not None:
            position = robot_position
        elif state in (
            CargoState.WAITING_AT_RACK,
            CargoState.PICKUP_IN_PROGRESS,
        ):
            position = item.source_rack_cell
        else:
            position = item.destination

        return {
            "cargo_id": item.cargo_id,
            "robot_id": item.assigned_robot_id,
            "state": state.value,
            "position": position,
            "is_carried": is_carried,
            "source_rack_id": item.source_rack_id,
            "source_rack_origin": item.source_rack_origin,
            "source": item.pickup_location,
            "destination": item.destination,
            "pickup_start_timestep": item.pickup_start_timestep,
            "pickup_completion_timestep": item.pickup_completion_timestep,
            "unloading_start_timestep": item.unloading_start_timestep,
            "delivery_completion_timestep": item.delivery_completion_timestep,
            "sku": item.sku,
            "weight_kg": item.weight_kg,
            "color": item.color,
            "failed": item.failed,
        }

    def get_order_metrics_at(self, timestep: int) -> dict:
        """Calculate order fulfillment metrics at a given timestep."""

        total_orders = len(self.cargo_items)
        pending_pickups = 0
        active_deliveries = 0
        delivered_orders = 0
        failed_orders = 0

        for cargo_id, item in self.cargo_items.items():
            if item.failed:
                failed_orders += 1
                continue

            state = self.get_cargo_state_at(cargo_id, timestep)

            if state in (
                CargoState.WAITING_AT_RACK,
                CargoState.PICKUP_IN_PROGRESS,
            ):
                pending_pickups += 1

            elif state in (
                CargoState.LOADED_ON_ROBOT,
                CargoState.IN_TRANSIT,
                CargoState.UNLOADING,
            ):
                active_deliveries += 1

            elif state == CargoState.DELIVERED:
                delivered_orders += 1

        return {
            "total_orders": total_orders,
            "pending_pickups": pending_pickups,
            "active_deliveries": active_deliveries,
            "delivered_orders": delivered_orders,
            "failed_orders": failed_orders,
        }

    def build_history(
        self,
        robot_history: List[Dict[int, Position]],
    ) -> List[dict]:
        """Build cargo snapshots for every simulation timestep."""

        history = []

        for timestep, robot_positions in enumerate(robot_history):
            snapshot = {}

            for cargo_id in self.cargo_items:
                snapshot[cargo_id] = self.get_cargo_snapshot(
                    cargo_id,
                    timestep,
                    robot_positions,
                )

            history.append(snapshot)

        return history

    def get_manifest(self) -> List[dict]:
        """Return a serializable manifest of all cargo items."""

        return [
            item.to_dict()
            for item in self.cargo_items.values()
        ]

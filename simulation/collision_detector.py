"""Collision detection for warehouse robot trajectories."""

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple


Position = Tuple[int, int]
TrajectoryMap = Dict[int, List[Position]]


@dataclass
class CollisionRecord:
    """Stores information about a detected collision."""

    collision_type: str
    timestep: int
    robot_ids: Tuple[int, ...]
    location: Position
    details: str = ""


class CollisionDetector:
    """Detects robot-robot and robot-obstacle collisions."""

    @staticmethod
    def pad_trajectories(
        trajectories: TrajectoryMap,
    ) -> TrajectoryMap:
        """Keep finished robots at their final positions."""

        if not trajectories:
            return {}

        max_length = max(
            (len(path) for path in trajectories.values() if path),
            default=0,
        )

        padded = {}

        for robot_id, path in trajectories.items():
            if not path:
                padded[robot_id] = []
                continue

            final_position = path[-1]

            padded[robot_id] = (
                list(path)
                + [final_position] * (max_length - len(path))
            )

        return padded

    @staticmethod
    def detect_collisions(
        trajectories: TrajectoryMap,
        grid=None,
    ) -> List[CollisionRecord]:
        """
        Detect vertex, swap, and obstacle collisions.

        Args:
            trajectories: Robot IDs mapped to their position sequences.
            grid: Optional warehouse map supporting in_bounds()
                  and is_walkable().

        Returns:
            A chronologically sorted list of collision records.
        """

        active = {
            robot_id: path
            for robot_id, path in trajectories.items()
            if path
        }

        if not active:
            return []

        padded = CollisionDetector.pad_trajectories(active)
        robot_ids = sorted(padded)

        total_timesteps = len(padded[robot_ids[0]])
        collisions = []

        # 1. Robot-obstacle collision detection
        if grid is not None:
            for robot_id in robot_ids:
                for timestep, position in enumerate(padded[robot_id]):

                    if (
                        not grid.in_bounds(position)
                        or not grid.is_walkable(position)
                    ):
                        collisions.append(
                            CollisionRecord(
                                collision_type="OBSTACLE",
                                timestep=timestep,
                                robot_ids=(robot_id,),
                                location=position,
                                details=(
                                    f"Robot {robot_id} entered "
                                    f"an invalid or blocked cell "
                                    f"{position} at t={timestep}."
                                ),
                            )
                        )

        # 2. Vertex collision detection
        for timestep in range(total_timesteps):
            occupants = {}

            for robot_id in robot_ids:
                position = padded[robot_id][timestep]

                occupants.setdefault(position, []).append(robot_id)

            for position, robots in sorted(occupants.items()):
                if len(robots) > 1:
                    for i in range(len(robots)):
                        for j in range(i + 1, len(robots)):
                            pair = (robots[i], robots[j])

                            collisions.append(
                                CollisionRecord(
                                    collision_type="VERTEX",
                                    timestep=timestep,
                                    robot_ids=pair,
                                    location=position,
                                    details=(
                                        f"Robots {pair[0]} and {pair[1]} "
                                        f"occupied {position} at "
                                        f"t={timestep}."
                                    ),
                                )
                            )

        # 3. Swap collision detection
        for timestep in range(total_timesteps - 1):
            for i in range(len(robot_ids)):
                robot_a = robot_ids[i]
                a_current = padded[robot_a][timestep]
                a_next = padded[robot_a][timestep + 1]

                for j in range(i + 1, len(robot_ids)):
                    robot_b = robot_ids[j]
                    b_current = padded[robot_b][timestep]
                    b_next = padded[robot_b][timestep + 1]

                    if (
                        a_current != b_current
                        and a_next == b_current
                        and b_next == a_current
                    ):
                        collisions.append(
                            CollisionRecord(
                                collision_type="SWAP",
                                timestep=timestep + 1,
                                robot_ids=(robot_a, robot_b),
                                location=a_current,
                                details=(
                                    f"Robots {robot_a} and {robot_b} "
                                    f"exchanged positions between "
                                    f"t={timestep} and t={timestep + 1}."
                                ),
                            )
                        )

        collisions.sort(
            key=lambda item: (
                item.timestep,
                item.collision_type,
                item.robot_ids,
            )
        )

        return collisions

    @staticmethod
    def count_collisions(
        trajectories: TrajectoryMap,
    ) -> Tuple[int, int]:
        """Return vertex and swap collision counts."""

        records = CollisionDetector.detect_collisions(trajectories)

        vertex_count = sum(
            record.collision_type == "VERTEX"
            for record in records
        )

        swap_count = sum(
            record.collision_type == "SWAP"
            for record in records
        )

        return vertex_count, swap_count

    @staticmethod
    def count_obstacle_collisions(
        trajectories: TrajectoryMap,
        grid,
    ) -> int:
        """Return the number of robot-obstacle collisions."""

        records = CollisionDetector.detect_collisions(
            trajectories,
            grid=grid,
        )

        return sum(
            record.collision_type == "OBSTACLE"
            for record in records
        )

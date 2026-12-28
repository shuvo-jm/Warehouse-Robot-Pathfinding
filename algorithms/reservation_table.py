"""Time-Based Space-Time Reservation Table for Cooperative Pathfinding.

Responsible for:
1. Reserving (x, y) cells at specific discrete timesteps t (vertex reservations).
2. Reserving robot edge transitions (u -> v) between timestep t and t+1 (edge reservations).
3. Detecting vertex conflicts (preventing two robots from occupying the same cell at time t).
4. Detecting swap conflicts (preventing two robots from crossing paths in opposite directions).
5. Supporting safe stationary wait actions (reserving current cell at t+1 without swap conflicts).
6. Checking whether a space-time state (x, y, t) is available.
7. Checking whether a movement transition (u -> v at time t) is available.
8. Supporting parked robots by maintaining reservations at final goals indefinitely.
"""

from typing import Dict, List, Optional, Set, Tuple


class ReservationTable:
    """Maintains vertex and edge reservations across discrete space-time."""

    def __init__(self):
        # Maps (cell, time) -> robot_id
        self.vertex_reservations: Dict[Tuple[Tuple[int, int], int], int] = {}
        # Maps (from_cell, to_cell, time) -> robot_id
        self.edge_reservations: Dict[Tuple[Tuple[int, int], Tuple[int, int], int], int] = {}
        # Maps cell -> (parked_from_time, robot_id) for robots that stay at goal
        self.parked_robots: Dict[Tuple[int, int], Tuple[int, int]] = {}

    def is_state_free(self, cell: Tuple[int, int], time: int) -> bool:
        """Checks if a specific cell (x, y) is available at timestep t.

        Args:
            cell: Coordinate (x, y) to check.
            time: Discrete timestep t.

        Returns:
            True if the cell is free, False if occupied or reserved by a parked robot.
        """
        # Check direct vertex reservation at time t
        if (cell, time) in self.vertex_reservations:
            return False

        # Check if a robot has permanently parked at this cell at or before time t
        if cell in self.parked_robots:
            parked_from_time, _ = self.parked_robots[cell]
            if time >= parked_from_time:
                return False

        return True

    def is_move_valid(
        self,
        from_cell: Tuple[int, int],
        to_cell: Tuple[int, int],
        time: int,
    ) -> bool:
        """Checks if moving from from_cell at time to to_cell at time+1 is valid.

        A move is valid if and only if:
        1. No vertex conflict: to_cell is free at time + 1.
        2. No swap conflict: no other robot is traversing to_cell -> from_cell at time.

        Args:
            from_cell: Origin coordinate at timestep t.
            to_cell: Destination coordinate at timestep t+1.
            time: Current timestep t.

        Returns:
            True if movement is free of both vertex and swap conflicts.
        """
        # 1. Destination must be free at t+1 (Vertex Check)
        if not self.is_state_free(to_cell, time + 1):
            return False

        # 2. If stationary wait (from_cell == to_cell), swap conflict is impossible
        if from_cell == to_cell:
            return True

        # 3. Swap Check: Verify no other robot reserved the reverse edge at time t
        if (to_cell, from_cell, time) in self.edge_reservations:
            return False

        return True

    def is_cell_free_from_time(self, cell: Tuple[int, int], from_time: int) -> bool:
        """Checks if a cell is free at from_time and all subsequent timesteps."""
        if cell in self.parked_robots:
            return False
        for (reserved_cell, t) in self.vertex_reservations.keys():
            if reserved_cell == cell and t >= from_time:
                return False
        return True

    def is_vertex_reserved(self, cell: Tuple[int, int], time: int) -> bool:
        """Returns True if the cell is reserved at time t, False otherwise."""
        return not self.is_state_free(cell, time)

    def is_edge_reserved(
        self, from_cell: Tuple[int, int], to_cell: Tuple[int, int], time: int
    ) -> bool:
        """Returns True if the reverse edge (to_cell -> from_cell) was reserved at time t."""
        return (to_cell, from_cell, time) in self.edge_reservations

    def reserve_cell(self, cell: Tuple[int, int], time: int, robot_id: int) -> None:
        """Reserves a single coordinate at a specific timestep for a robot."""
        self.vertex_reservations[(cell, time)] = robot_id

    def reserve_move(
        self,
        from_cell: Tuple[int, int],
        to_cell: Tuple[int, int],
        time: int,
        robot_id: int,
    ) -> None:
        """Reserves a transition from from_cell at time to to_cell at time+1.

        Also records the edge reservation if from_cell != to_cell.
        """
        self.reserve_cell(to_cell, time + 1, robot_id)
        if from_cell != to_cell:
            self.edge_reservations[(from_cell, to_cell, time)] = robot_id

    def reserve_path(
        self,
        path: List[Tuple[int, int]],
        robot_id: int,
        stay_at_goal: bool = True,
    ) -> None:
        """Reserves an entire trajectory for a robot.

        Args:
            path: List of coordinates [(x0, y0), (x1, y1), ...] at t=0, 1, ...
            robot_id: Unique integer identifier of the reserving robot.
            stay_at_goal: If True, reserves path[-1] indefinitely for all t >= len(path)-1.
        """
        if not path:
            return

        # Reserve initial position at t=0
        self.reserve_cell(path[0], 0, robot_id)

        # Reserve each movement step
        for t in range(len(path) - 1):
            self.reserve_move(path[t], path[t + 1], t, robot_id)

        # Park robot indefinitely at goal
        if stay_at_goal:
            final_time = len(path) - 1
            final_cell = path[-1]
            self.parked_robots[final_cell] = (final_time, robot_id)

    def get_reserving_robot(self, cell: Tuple[int, int], time: int) -> Optional[int]:
        """Returns the robot_id that reserved the cell at time t, or None if free."""
        if (cell, time) in self.vertex_reservations:
            return self.vertex_reservations[(cell, time)]
        if cell in self.parked_robots:
            parked_from_time, robot_id = self.parked_robots[cell]
            if time >= parked_from_time:
                return robot_id
        return None

    def clear(self) -> None:
        """Resets all reservations."""
        self.vertex_reservations.clear()
        self.edge_reservations.clear()
        self.parked_robots.clear()

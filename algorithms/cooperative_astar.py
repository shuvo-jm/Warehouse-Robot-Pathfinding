"""Cooperative A* (CA*) Multi-Agent Path Planning Algorithm.

Responsible for:
1. Multi-agent space-time path planning using 3D states: (x, y, t).
2. Manhattan distance heuristic: h((x, y, t), (gx, gy)) = |x - gx| + |y - gy|.
3. Supporting 4-directional motion (Up, Down, Left, Right) and stationary Wait (0, 0) actions.
4. Using ReservationTable to avoid both vertex and swap conflicts with higher-priority robots.
5. Sequential planning using fixed priority order (default: Robot 0, Robot 1, ...).
6. Reserving each successfully planned robot's trajectory so subsequent robots route around it.
7. Tracking explored space-time states and planning times.
8. Configurable maximum planning horizon to prevent infinite wait cycles.
9. Explicitly reporting failures and failure reasons without claiming complete success.
"""

from dataclasses import dataclass, field
import heapq
import itertools
import time
from typing import Dict, List, Optional, Set, Tuple, Union

from algorithms.astar import SearchResult, manhattan_distance
from algorithms.reservation_table import ReservationTable
import config
from scenario.map_generator import WarehouseMap
from scenario.task_generator import RobotTask, Scenario


@dataclass
class MultiAgentPlanResult:
    """Result of multi-agent planning across an entire fleet of robots.

    Attributes:
        paths: Mapping of robot_id to their planned collision-free trajectories.
        total_explored_nodes: Total space-time search states expanded across all robots.
        total_planning_time_ms: Total computation time in milliseconds.
        success: True if EVERY robot in the fleet successfully found a collision-free path.
        robot_results: Individual SearchResult for each planned robot.
        failed_robot_id: ID of the first robot that failed to find a valid path, or None.
        failure_reason: Detailed explanation of why planning failed, or None.
        planning_priority: The exact order in which robots were planned.
    """

    paths: Dict[int, List[Tuple[int, int]]]
    total_explored_nodes: int
    total_planning_time_ms: float
    success: bool
    robot_results: Dict[int, SearchResult] = field(default_factory=dict)
    failed_robot_id: Optional[int] = None
    failure_reason: Optional[str] = None
    planning_priority: List[int] = field(default_factory=list)


def _can_dwell_at_goal(
    reservation_table: ReservationTable,
    goal: Tuple[int, int],
    arrival_time: int,
    dwell_steps: int,
    stay_at_goal: bool,
    max_horizon: int,
) -> bool:
    """Checks if a robot arriving at goal can remain there safely for dwell_steps (and forever if stay_at_goal)."""
    if arrival_time + dwell_steps > max_horizon:
        return False
    if stay_at_goal:
        return reservation_table.is_cell_free_from_time(goal, arrival_time)
    for offset in range(dwell_steps):
        if not reservation_table.is_move_valid(goal, goal, arrival_time + offset):
            return False
    return True


def space_time_astar(
    grid: WarehouseMap,
    start: Tuple[int, int],
    goal: Tuple[int, int],
    reservation_table: ReservationTable,
    start_time: int = 0,
    max_horizon: int = 150,
    dwell_steps: int = 0,
    stay_at_goal: bool = True,
) -> SearchResult:
    """Finds an optimal collision-free path in 3D Space-Time (x, y, t).

    Args:
        grid: WarehouseMap or compatible grid instance.
        start: Starting (x, y) coordinate.
        goal: Target (x, y) coordinate.
        reservation_table: ReservationTable containing prior robots' reservations.
        start_time: Timestep at which this search begins (default: 0).
        max_horizon: Maximum allowable timestep before aborting search.
        dwell_steps: Required stationary service timesteps upon reaching goal.
        stay_at_goal: If True, requires goal to remain free indefinitely after arrival.

    Returns:
        SearchResult containing the space-time path and performance statistics.
    """
    start_timer = time.perf_counter()

    # 1. Validate start and goal feasibility
    if not grid.in_bounds(start) or not grid.is_walkable(start):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=False,
            failure_reason=f"Start position {start} is invalid or an obstacle.",
        )

    if not grid.in_bounds(goal) or not grid.is_walkable(goal):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=False,
            failure_reason=f"Goal position {goal} is invalid or an obstacle.",
        )

    # Check start cell availability in reservation table at start_time
    if not reservation_table.is_state_free(start, start_time):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return SearchResult(
            path=[],
            path_length=0,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=False,
            failure_reason=f"Start position {start} is reserved by another robot at t={start_time}.",
        )

    # 2. Handle start == goal
    if start == goal and _can_dwell_at_goal(
        reservation_table, goal, start_time, dwell_steps, stay_at_goal, max_horizon
    ):
        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        dwell_path = [start] + [goal] * dwell_steps
        return SearchResult(
            path=dwell_path,
            path_length=dwell_steps,
            explored_nodes=0,
            planning_time_ms=round(elapsed_ms, 3),
            success=True,
            failure_reason=None,
        )

    # 3. Space-Time Priority Queue (Open Set)
    # Entry: (f_score, h_score, tie_breaker_counter, (x, y, t))
    counter = itertools.count()
    h_start = manhattan_distance(start, goal)
    initial_state = (start[0], start[1], start_time)

    # g_score maps (x, y, t) -> path cost (which equals t - start_time)
    g_score: Dict[Tuple[int, int, int], int] = {initial_state: 0}
    came_from: Dict[Tuple[int, int, int], Tuple[int, int, int]] = {}
    closed_set: Set[Tuple[int, int, int]] = set()

    open_heap: List[Tuple[int, int, int, Tuple[int, int, int]]] = [
        (h_start, h_start, next(counter), initial_state)
    ]

    explored_nodes = 0

    # 4. Search loop in 3D Space-Time
    while open_heap:
        f, h, _, (x, y, t) = heapq.heappop(open_heap)

        state = (x, y, t)
        if state in closed_set:
            continue

        closed_set.add(state)
        explored_nodes += 1

        curr_pos = (x, y)

        # Goal condition:
        # Reached goal coordinates, AND the goal cell is safe for service dwell (and parking if final)
        if curr_pos == goal:
            if _can_dwell_at_goal(
                reservation_table, goal, t, dwell_steps, stay_at_goal, max_horizon
            ):
                # Reconstruct path backwards in space-time
                path: List[Tuple[int, int]] = []
                curr_state = state
                while curr_state in came_from:
                    path.append((curr_state[0], curr_state[1]))
                    curr_state = came_from[curr_state]
                path.append(start)
                path.reverse()
                path.extend([goal] * dwell_steps)

                elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
                return SearchResult(
                    path=path,
                    path_length=len(path) - 1,
                    explored_nodes=explored_nodes,
                    planning_time_ms=round(elapsed_ms, 3),
                    success=True,
                    failure_reason=None,
                )

        # Do not expand beyond maximum planning horizon
        if t >= max_horizon:
            continue

        # 5. Generate 5 possible actions: 4 movement directions + 1 stationary wait
        candidate_positions = [
            (x, y + 1),  # Up
            (x, y - 1),  # Down
            (x - 1, y),  # Left
            (x + 1, y),  # Right
            (x, y),      # Wait in place
        ]

        next_t = t + 1
        tentative_g = g_score[state] + 1

        for nxt in candidate_positions:
            # Check grid bounds and obstacles
            if not grid.in_bounds(nxt) or not grid.is_walkable(nxt):
                continue

            # Check space-time reservation table (vertex and swap collision check)
            if not reservation_table.is_move_valid(curr_pos, nxt, t):
                continue

            next_state = (nxt[0], nxt[1], next_t)
            if next_state in closed_set:
                continue

            if tentative_g < g_score.get(next_state, float("inf")):
                came_from[next_state] = state
                g_score[next_state] = tentative_g
                h_nxt = manhattan_distance(nxt, goal)
                f_nxt = tentative_g + h_nxt
                heapq.heappush(
                    open_heap,
                    (f_nxt, h_nxt, next(counter), next_state),
                )

    # Search failed: Open set exhausted or horizon reached
    elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
    return SearchResult(
        path=[],
        path_length=0,
        explored_nodes=explored_nodes,
        planning_time_ms=round(elapsed_ms, 3),
        success=False,
        failure_reason=(
            f"No collision-free space-time path found from {start} to {goal} "
            f"within horizon {max_horizon}."
        ),
    )


class CooperativeAStarPlanner:
    """Cooperative A* Multi-Agent Path Planner using Prioritized Planning."""

    def __init__(
        self,
        warehouse_map: Optional[WarehouseMap] = None,
        max_horizon: int = 150,
    ):
        self.map = warehouse_map
        self.max_horizon = max_horizon
        self.reservation_table = ReservationTable()

    def plan_single_robot_mission(
        self,
        task: RobotTask,
        grid: WarehouseMap,
        pickup_duration: Optional[int] = None,
        unloading_duration: Optional[int] = None,
    ) -> SearchResult:
        """Plans a complete pickup and delivery mission (Start -> Pickup -> Dispatch).

        Leg 1: start_pos -> pickup_pos (starts at t=0, dwells pickup_duration steps to load)
        Leg 2: pickup_pos -> dispatch_pos (starts after loading, dwells unloading_duration steps)
        """
        p_dur = config.PICKUP_SERVICE_DURATION if pickup_duration is None else max(0, pickup_duration)
        u_dur = config.UNLOADING_SERVICE_DURATION if unloading_duration is None else max(0, unloading_duration)

        # Leg 1: Start to Pickup (intermediate waypoint: check safety for pickup dwell)
        leg1 = space_time_astar(
            grid=grid,
            start=task.start_pos,
            goal=task.pickup_pos,
            reservation_table=self.reservation_table,
            start_time=0,
            max_horizon=self.max_horizon,
            dwell_steps=p_dur,
            stay_at_goal=False,
        )

        if not leg1.success:
            return SearchResult(
                path=[],
                path_length=0,
                explored_nodes=leg1.explored_nodes,
                planning_time_ms=leg1.planning_time_ms,
                success=False,
                failure_reason=f"Leg 1 (Start->Pickup) failed: {leg1.failure_reason}",
            )

        t_pickup_depart = len(leg1.path) - 1

        # Leg 2: Pickup to Dispatch (final destination: check safety for unloading + parking)
        leg2 = space_time_astar(
            grid=grid,
            start=task.pickup_pos,
            goal=task.dispatch_pos,
            reservation_table=self.reservation_table,
            start_time=t_pickup_depart,
            max_horizon=self.max_horizon,
            dwell_steps=u_dur,
            stay_at_goal=True,
        )

        if not leg2.success:
            return SearchResult(
                path=[],
                path_length=0,
                explored_nodes=leg1.explored_nodes + leg2.explored_nodes,
                planning_time_ms=leg1.planning_time_ms + leg2.planning_time_ms,
                success=False,
                failure_reason=f"Leg 2 (Pickup->Dispatch) failed: {leg2.failure_reason}",
            )

        # Concatenate legs (leg1 already includes [pickup] * p_dur, leg2 already includes [dispatch] * u_dur)
        full_path = leg1.path + leg2.path[1:]
        total_explored = leg1.explored_nodes + leg2.explored_nodes
        total_time = leg1.planning_time_ms + leg2.planning_time_ms

        return SearchResult(
            path=full_path,
            path_length=len(full_path) - 1,
            explored_nodes=total_explored,
            planning_time_ms=round(total_time, 3),
            success=True,
            failure_reason=None,
        )

    def plan_fleet(
        self,
        tasks_or_scenario: Union[
            Scenario, List[RobotTask], List[Tuple[Tuple[int, int], Tuple[int, int]]]
        ],
        grid: Optional[WarehouseMap] = None,
        priority_order: Optional[List[int]] = None,
        pickup_duration: Optional[int] = None,
        unloading_duration: Optional[int] = None,
    ) -> MultiAgentPlanResult:
        """Sequentially plans collision-free paths for all robots in the fleet.

        Planning Priority:
        Robots are planned one-by-one according to priority_order (default: Robot 0, 1, 2, ...).
        Higher-priority robots plan first and reserve their space-time trajectories.
        Lower-priority robots must yield, take detours, or wait to avoid conflicting with
        higher-priority reservations.

        Args:
            tasks_or_scenario: Scenario instance or list of tasks.
            grid: Optional WarehouseMap (defaults to self.map).
            priority_order: Optional explicit list of robot_ids in priority order.

        Returns:
            MultiAgentPlanResult with planned paths, total metrics, or explicit failure info.
        """
        active_grid = grid if grid is not None else self.map
        if active_grid is None:
            active_grid = WarehouseMap()

        start_timer = time.perf_counter()
        self.reservation_table.clear()

        # Normalize input to a dict of {robot_id: task}
        tasks_dict: Dict[int, Union[RobotTask, Tuple[Tuple[int, int], Tuple[int, int]]]] = {}
        if isinstance(tasks_or_scenario, Scenario):
            for t in tasks_or_scenario.tasks:
                tasks_dict[t.robot_id] = t
        elif isinstance(tasks_or_scenario, list):
            for i, item in enumerate(tasks_or_scenario):
                if isinstance(item, RobotTask):
                    tasks_dict[item.robot_id] = item
                else:
                    tasks_dict[i] = item

        # Determine planning priority order
        if priority_order is None:
            priority = sorted(tasks_dict.keys())
        else:
            priority = [r_id for r_id in priority_order if r_id in tasks_dict]

        planned_paths: Dict[int, List[Tuple[int, int]]] = {}
        robot_results: Dict[int, SearchResult] = {}
        total_explored_nodes = 0

        # Plan each robot in priority order
        for robot_id in priority:
            task_item = tasks_dict[robot_id]

            if isinstance(task_item, RobotTask):
                # Full pickup and delivery mission
                res = self.plan_single_robot_mission(
                    task_item,
                    grid=active_grid,
                    pickup_duration=pickup_duration,
                    unloading_duration=unloading_duration,
                )
            else:
                # Simple (start, goal) pair
                start_pt, goal_pt = task_item
                res = space_time_astar(
                    grid=active_grid,
                    start=start_pt,
                    goal=goal_pt,
                    reservation_table=self.reservation_table,
                    start_time=0,
                    max_horizon=self.max_horizon,
                )

            robot_results[robot_id] = res
            total_explored_nodes += res.explored_nodes

            if not res.success:
                # Explicit failure: Prioritized planning failed for this robot
                elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
                return MultiAgentPlanResult(
                    paths=planned_paths,
                    total_explored_nodes=total_explored_nodes,
                    total_planning_time_ms=round(elapsed_ms, 3),
                    success=False,
                    robot_results=robot_results,
                    failed_robot_id=robot_id,
                    failure_reason=(
                        f"Robot {robot_id} failed to find a valid collision-free path: "
                        f"{res.failure_reason}"
                    ),
                    planning_priority=priority,
                )

            # Successfully planned: record and reserve trajectory
            planned_paths[robot_id] = res.path
            self.reservation_table.reserve_path(res.path, robot_id=robot_id, stay_at_goal=True)

        elapsed_ms = (time.perf_counter() - start_timer) * 1000.0
        return MultiAgentPlanResult(
            paths=planned_paths,
            total_explored_nodes=total_explored_nodes,
            total_planning_time_ms=round(elapsed_ms, 3),
            success=True,
            robot_results=robot_results,
            failed_robot_id=None,
            failure_reason=None,
            planning_priority=priority,
        )

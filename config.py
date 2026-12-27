"""Central configuration for the Warehouse Robot Pathfinding project."""

GRID_WIDTH = 24
GRID_HEIGHT = 14

SHELF_BLOCK_WIDTH = 4
SHELF_BLOCK_HEIGHT = 2

NUM_SHELVES = 12

# Bottom-left coordinate of each shelf block.
SHELF_BLOCK_ORIGINS = [
    (2, 10),
    (7, 10),
    (13, 10),
    (18, 10),

    (2, 6),
    (7, 6),
    (13, 6),
    (18, 6),

    (2, 2),
    (7, 2),
    (13, 2),
    (18, 2),
]


ROBOT_FLEET_SIZES = [3, 5, 8, 10]


# Four-directional movement: right, left, up, down.
MOVE_DIRECTIONS = [
    (0, 1),
    (0, -1),
    (1, 0),
    (-1, 0),
]

# Waiting action: robot stays in the same position.
WAIT_ACTION = (0, 0)


PICKUP_SERVICE_DURATION = 2
UNLOADING_SERVICE_DURATION = 2

NUM_SEEDS_PER_CONFIG = 40

SCENARIO_SEEDS = list(range(1, NUM_SEEDS_PER_CONFIG + 1))

ALGORITHMS = [
    "Dijkstra",
    "A*",
    "Cooperative A*",
]


MAX_SIMULATION_STEPS = 500


CELL_SIZE = 40

ROBOT_COLORS = [
    "#E74C3C",
    "#3498DB",
    "#2ECC71",
    "#F1C40F",
    "#9B59B6",
    "#E67E22",
    "#1ABC9C",
    "#34495E",
    "#E84393",
    "#00CEC9",
]
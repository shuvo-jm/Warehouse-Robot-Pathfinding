"""Warehouse Map Generator.

Responsible for:
1. Creating the 24 columns x 14 rows grid representation.
2. Placing the 8 shelf blocks (each 2x4 cells) as impassable obstacles.
3. Providing utility methods to check cell walkability and retrieve valid traversable neighbors.
"""

from typing import Set, Tuple, List
import config


class WarehouseMap:
    """Represents the 2D warehouse floor, aisles, and shelf obstacles."""

    def __init__(self, width: int = config.GRID_WIDTH, height: int = config.GRID_HEIGHT):
        self.width = width
        self.height = height
        self.obstacles: Set[Tuple[int, int]] = set()
        self._initialize_shelves()

    def _initialize_shelves(self) -> None:
        """Populates the 8 shelf blocks (each 4x2 cells) into the obstacle set."""
        for origin_x, origin_y in config.SHELF_BLOCK_ORIGINS:
            for dx in range(config.SHELF_BLOCK_WIDTH):
                for dy in range(config.SHELF_BLOCK_HEIGHT):
                    self.obstacles.add((origin_x + dx, origin_y + dy))

    def in_bounds(self, cell: Tuple[int, int]) -> bool:
        """Checks if a cell (x, y) is within the grid boundaries."""
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def is_walkable(self, cell: Tuple[int, int]) -> bool:
        """Checks if a cell is inside the grid and not occupied by a shelf."""
        return self.in_bounds(cell) and cell not in self.obstacles

    def get_neighbors(self, cell: Tuple[int, int]) -> List[Tuple[int, int]]:
        """Returns all 4-connected adjacent walkable cells (Up, Down, Left, Right)."""
        x, y = cell
        neighbors = []
        for dx, dy in config.MOVE_DIRECTIONS:
            nxt = (x + dx, y + dy)
            if self.is_walkable(nxt):
                neighbors.append(nxt)
        return neighbors

    @property
    def walkable_cells(self) -> List[Tuple[int, int]]:
        """Returns a sorted list of all traversable cells on the warehouse floor."""
        cells = []
        for x in range(self.width):
            for y in range(self.height):
                if (x, y) not in self.obstacles:
                    cells.append((x, y))
        return sorted(cells)
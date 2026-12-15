"""The warehouse floor as a grid map.

Every cell is one square metre of floor. A map is written as text, one
character per cell, so a layout is easy to read and to change:

    #   wall or shelf (robots cannot drive through it)
    .   open floor
    C   charging dock
    D   drop-off station (where finished orders are delivered)
    P   parking spot (where idle robots wait, out of everyone's way)

Shelves are blocked cells. A robot picks from a shelf by parking on an open
cell next to it, called a pick point.
"""

from __future__ import annotations

from dataclasses import dataclass, field

Cell = tuple[int, int]  # (row, col)

BLOCKED = "#"
PASSABLE = {".", "C", "D", "P"}

DEFAULT_LAYOUT = """
########################
#C.C.C................D#
#......................#
#P.###.###.###.###.###.#
#P.###.###.###.###.###.#
#P.....................#
#P.###.###.###.###.###.#
#P.###.###.###.###.###.#
#P.....................#
#P.###.###.###.###.###.#
#P.###.###.###.###.###.#
#.....................D#
########################
"""


# The same warehouse with two extra drop-off stations (bottom-left corner and top middle).
FOUR_DROP_OFF_LAYOUT = DEFAULT_LAYOUT.replace("#C.C.C................D#", "#C.C.C......D.........D#").replace(
    "#.....................D#", "#D....................D#"
)


@dataclass
class Warehouse:
    """A rectangular grid of cells with named special locations."""

    grid: list[str]
    chargers: list[Cell] = field(default_factory=list)
    drop_offs: list[Cell] = field(default_factory=list)
    parking: list[Cell] = field(default_factory=list)

    @classmethod
    def from_layout(cls, text: str) -> Warehouse:
        rows = [line for line in text.strip("\n").splitlines() if line.strip()]
        width = len(rows[0])
        if any(len(r) != width for r in rows):
            raise ValueError("every row of the layout must have the same length")
        allowed = PASSABLE | {BLOCKED}
        for r, line in enumerate(rows):
            for c, ch in enumerate(line):
                if ch not in allowed:
                    raise ValueError(f"unknown map character {ch!r} at row {r}, col {c}")
        chargers = [(r, c) for r, line in enumerate(rows) for c, ch in enumerate(line) if ch == "C"]
        drops = [(r, c) for r, line in enumerate(rows) for c, ch in enumerate(line) if ch == "D"]
        parking = [(r, c) for r, line in enumerate(rows) for c, ch in enumerate(line) if ch == "P"]
        return cls(grid=rows, chargers=chargers, drop_offs=drops, parking=parking)

    @property
    def rows(self) -> int:
        return len(self.grid)

    @property
    def cols(self) -> int:
        return len(self.grid[0])

    def in_bounds(self, cell: Cell) -> bool:
        r, c = cell
        return 0 <= r < self.rows and 0 <= c < self.cols

    def is_free(self, cell: Cell) -> bool:
        return self.in_bounds(cell) and self.grid[cell[0]][cell[1]] != BLOCKED

    def neighbors(self, cell: Cell) -> list[Cell]:
        """Free cells one step away (up, down, left, right). No diagonal moves."""
        r, c = cell
        candidates = [(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)]
        return [n for n in candidates if self.is_free(n)]

    def free_cells(self) -> list[Cell]:
        return [(r, c) for r in range(self.rows) for c in range(self.cols) if self.is_free((r, c))]

    def shelf_cells(self) -> list[Cell]:
        """Blocked cells that are inside the outer wall, i.e. shelves."""
        return [
            (r, c)
            for r in range(1, self.rows - 1)
            for c in range(1, self.cols - 1)
            if self.grid[r][c] == BLOCKED
        ]

    def pick_points(self) -> list[Cell]:
        """Free cells next to at least one shelf: where a robot parks to pick an item."""
        shelves = set(self.shelf_cells())
        points = []
        for cell in self.free_cells():
            r, c = cell
            if {(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)} & shelves:
                points.append(cell)
        return points


def four_drop_off_warehouse() -> Warehouse:
    """The default warehouse with 4 drop-off stations instead of 2."""
    return Warehouse.from_layout(FOUR_DROP_OFF_LAYOUT)


def default_warehouse() -> Warehouse:
    """A 13 x 24 warehouse with 15 shelf blocks, 3 chargers, 2 drop-off stations and 8 parking spots."""
    return Warehouse.from_layout(DEFAULT_LAYOUT)

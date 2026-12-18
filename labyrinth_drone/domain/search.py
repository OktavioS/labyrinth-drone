"""Пошук шляху на сітці. Новий алгоритм додається декоратором @algorithm."""
import heapq
import math
from dataclasses import dataclass, field

ALGORITHMS = {}
DIAGONAL = math.sqrt(2.0)
STRAIGHT_MOVES = ((0, 1, 1.0), (1, 0, 1.0), (0, -1, 1.0), (-1, 0, 1.0))
ALL_MOVES = STRAIGHT_MOVES + ((1, 1, DIAGONAL), (1, -1, DIAGONAL),
                              (-1, 1, DIAGONAL), (-1, -1, DIAGONAL))


@dataclass
class SearchResult:
    cells: list = field(default_factory=list)
    expanded: int = 0
    cost: float = math.inf

    @property
    def found(self):
        return bool(self.cells)


def algorithm(code):
    def register(function):
        ALGORITHMS[code] = function
        return function
    return register


def _no_estimate(cell, goal):
    return 0.0


def _best_first(passable, price, start, goal, moves, estimate=_no_estimate):
    """Спільний цикл: клітини розгортаються в порядку зростання g + estimate."""
    rows, cols = len(passable), len(passable[0])
    if not (passable[start[0]][start[1]] and passable[goal[0]][goal[1]]):
        return SearchResult()
    best, parent, closed = {start: 0.0}, {start: None}, set()
    queue = [(estimate(start, goal), start)]
    while queue:
        _, cell = heapq.heappop(queue)
        if cell in closed:
            continue
        closed.add(cell)
        if cell == goal:
            return SearchResult(_restore(parent, goal), len(closed), best[goal])
        row, col = cell
        for d_row, d_col, length in moves:
            r, c = row + d_row, col + d_col
            if not (0 <= r < rows and 0 <= c < cols and passable[r][c]):
                continue
            # По діагоналі не можна зрізати кут зайнятої клітини.
            if d_row and d_col and not (passable[row][c] and passable[r][col]):
                continue
            cost = best[cell] + length * price[r][c]
            if cost < best.get((r, c), math.inf):
                best[(r, c)], parent[(r, c)] = cost, cell
                heapq.heappush(queue, (cost + estimate((r, c), goal), (r, c)))
    return SearchResult(expanded=len(closed))


def _restore(parent, cell):
    path = []
    while cell is not None:
        path.append(cell)
        cell = parent[cell]
    return path[::-1]


@algorithm("D")
def dijkstra(passable, price, start, goal):
    """Алгоритм Дейкстри, 8 сусідів, h(n) = 0 - варіант 45."""
    return _best_first(passable, price, start, goal, ALL_MOVES)


@algorithm("A")
def a_star_manhattan(passable, price, start, goal):
    """A* на чотиризв'язній сітці; потрібен лише для порівняння та заміни."""
    return _best_first(passable, price, start, goal, STRAIGHT_MOVES,
                       lambda n, g: abs(n[0] - g[0]) + abs(n[1] - g[1]))


def count_moves(cells):
    """Кількість прямих і діагональних переходів у шляху."""
    diagonal = sum(a[0] != b[0] and a[1] != b[1] for a, b in zip(cells, cells[1:]))
    return max(0, len(cells) - 1) - diagonal, diagonal

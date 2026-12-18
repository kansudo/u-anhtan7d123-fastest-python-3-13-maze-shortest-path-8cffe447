"""Maze shortest paths: half-width bipartite bitboard BFS, with a
bidirectional cell BFS for corridor mazes.

Two exact searches, chosen per maze by shape:

* Open / random / lattice mazes (shortest path close to the Manhattan
  distance): breadth-first search over Python integers used as bit
  sets, split by checkerboard colour.  Each colour layer stores one
  row in about half the grid width (cell (r, c) sits at column c//2 of
  its colour layer), so one BFS level is a handful of big-integer
  shifts/ors on ints of half the cell count, touching every cell at
  once in C instead of one Python step per cell.

* Corridor mazes (perfect mazes, serpentines: the path is thousands
  of moves while the frontier stays a few cells wide, where a
  whole-grid bitset level costs the grid size for almost no
  progress): bidirectional BFS over a flat byte grid, expanding the
  smaller frontier a level at a time, visited marks in the grid
  itself.  Meeting the other side's visited ball gives the exact
  distance, because both visited sets are complete balls.

Dispatch uses the open-cell share, the Manhattan distance and a cost
model of both searches; a bitboard search whose frontier stays tiny
(corridor shape the share did not reveal) aborts early to the cell
search, and one that runs past the cell search's estimated cost
aborts too, so the bitboard path can never run away on a long
corridor the way a plain bitset BFS does.

Reads the only file in /input, writes /output/<id>.out; with no
/input file it uses stdin/stdout.
"""

import os
import sys

# bytes.translate tables (C loops): '#' and '\n' are walls/guard.
BIT_TABLE = bytes.maketrans(b"#\n.SE", b"00111")
CELL_TABLE = bytes.maketrans(b"#\n.SE", b"\x00\x00\x01\x01\x01")

_mask_cache = {}


def _row_masks(rows, width):
    """Bit masks of the even and odd rows of a half-width layer."""
    key = (rows, width)
    masks = _mask_cache.get(key)
    if masks is None:
        total = rows * width
        # Ones in the top `width` bits of every 2*width block.
        rep = ((1 << (2 * width * ((rows + 1) // 2))) - 1) // (
            (1 << (2 * width)) - 1
        )
        even = ((1 << width) - 1) * rep
        if rows % 2 == 0:
            # The repeated blocks align to the bottom row; with an
            # even row count the even rows are the upper block of
            # each pair, one width higher.
            even <<= width
        even &= (1 << total) - 1
        masks = (even, ((1 << total) - 1) ^ even)
        _mask_cache[key] = masks
    return masks


def _cell_search(block, cols, start, goal):
    """Bidirectional BFS on a flat byte grid (stride cols+1, the
    newline column and padded top/bottom rows are walls)."""
    stride = cols + 1
    grid = bytearray(stride)
    grid += block.translate(CELL_TABLE)
    grid += bytes(stride)
    start += stride
    goal += stride
    grid[start] = 2
    grid[goal] = 3
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            depth_a += 1
            nxt = []
            append = nxt.append
            for pos in front_a:
                q = pos + 1
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b
                q = pos - 1
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b
                q = pos + stride
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b
                q = pos - stride
                v = grid[q]
                if v == 1:
                    grid[q] = 2
                    append(q)
                elif v == 3:
                    return depth_a + depth_b
            front_a = nxt
        else:
            depth_b += 1
            nxt = []
            append = nxt.append
            for pos in front_b:
                q = pos + 1
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b
                q = pos - 1
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b
                q = pos + stride
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b
                q = pos - stride
                v = grid[q]
                if v == 1:
                    grid[q] = 3
                    append(q)
                elif v == 2:
                    return depth_a + depth_b
            front_b = nxt
    return -1


def _bit_search(block, rows, cols, start, goal, budget):
    """Half-width bipartite bitboard BFS.  Returns the distance, -1,
    or None when it aborts (tiny frontier / over budget) so the
    caller can fall back to the cell search."""
    stride = cols + 1
    s_row, s_col = divmod(start, stride)
    e_row, e_col = divmod(goal, stride)
    if rows > 2 * cols:
        # Transpose: building layers loops over rows, so keep the
        # row count the smaller dimension.  Distances are unchanged.
        lines = [block[c::stride] for c in range(cols)]
        rows, cols = cols, rows
        s_row, s_col = s_col, s_row
        e_row, e_col = e_col, e_row
    else:
        lines = block.split(b"\n")
    width = (cols + 1) // 2 + 1  # half width plus a guard column
    total = rows * width
    layers = []
    for colour in (0, 1):
        parts = []
        for r, line in enumerate(lines):
            seg = line[(colour - r) & 1 :: 2]
            parts.append(seg + b"#" * (width - len(seg)))
        layers.append(int(b"".join(parts).translate(BIT_TABLE), 2))
    masks = _row_masks(rows, width)
    s_colour = (s_row + s_col) & 1
    e_colour = (e_row + e_col) & 1
    front = 1 << (total - 1 - (s_row * width + s_col // 2))
    goal_bit = 1 << (total - 1 - (e_row * width + e_col // 2))
    layers[s_colour] ^= front
    avail = layers[1 - s_colour]
    avail_other = layers[s_colour]
    mask = masks[s_colour]
    mask_other = masks[1 - s_colour]
    check_goal = e_colour != s_colour
    depth = 0
    while front and depth < budget:
        # Neighbours of a frontier cell sit in the other colour
        # layer: same column up/down (shift by width), and left/right
        # at the same half-column plus one step toward the even
        # column of the pair, which is -1 on rows where the frontier
        # cells have even columns and +1 on the other rows.
        even_rows = front & mask
        odd_rows = front ^ even_rows
        front = (
            front
            | (even_rows << 1)
            | (odd_rows >> 1)
            | (front << width)
            | (front >> width)
        ) & avail
        depth += 1
        if check_goal and front & goal_bit:
            return depth
        avail ^= front
        avail, avail_other = avail_other, avail
        mask, mask_other = mask_other, mask
        check_goal = not check_goal
        if depth in (48, 128, 256, 512):
            # A frontier that is still a few cells wide after this
            # many levels is a corridor: the cell search, whose cost
            # follows the visited cells, beats whole-grid levels.
            # (Random-wall mazes near the percolation share have a
            # frontier of a few dozen by level 128 and over a hundred
            # by 512 and keep going; serpentines and perfect mazes
            # stay at their corridor width.)
            wide = front.bit_count()
            if wide and (
                wide <= 5
                or (depth >= 128 and wide < 12)
                or (depth >= 256 and wide < 16)
                or (depth >= 512 and wide < 48)
            ):
                return None
    if front:
        return None
    return -1


def _enclosed(block, rows, cols, pos):
    """Walls in the 7x7 neighbourhood of a cell: how pocketed an
    endpoint is.  The bitboard search starts from the more pocketed
    endpoint (distance is symmetric, so a path costs the same levels
    either way), so a no-path maze whose small component holds one
    endpoint exhausts that component instead of the whole grid."""
    stride = cols + 1
    row, col = divmod(pos, stride)
    walls = 0
    for r in range(max(0, row - 3), min(rows, row + 4)):
        base = r * stride
        for c in range(max(0, col - 3), min(cols, col + 4)):
            if block[base + c] == 35:  # '#'
                walls += 1
    return walls


def _isolated(block, rows, cols, pos):
    stride = cols + 1
    row, col = divmod(pos, stride)
    return (
        (col == 0 or block[pos - 1] == 35)
        and (col == cols - 1 or block[pos + 1] == 35)
        and (row == 0 or block[pos - stride] == 35)
        and (row == rows - 1 or block[pos + stride] == 35)
    )


def solve_one(block):
    cols = block.find(b"\n")
    if cols < 0:
        cols = len(block)
    stride = cols + 1
    rows = (len(block) + 1) // stride
    start = block.find(b"S")
    goal = block.find(b"E")
    cells = rows * cols
    if cells > 4000:
        s_row, s_col = divmod(start, stride)
        e_row, e_col = divmod(goal, stride)
        manhattan = abs(s_row - e_row) + abs(s_col - e_col)
        open_cells = cells - block.count(b"#")
        share = open_cells / cells
        # Cost model in microseconds, from local benchmarks: the
        # cell search visits the two balls (about manhattan^2/2
        # cells when the path is near-Manhattan) at ~0.4 us a cell;
        # the bitboard search pays ~8 ns a cell to build its layers
        # plus ~0.1 ns a cell for each of at least `manhattan`
        # levels.  Corridor shapes (low open share) always go to
        # the cell search, whose cost follows visited cells rather
        # than path length times grid size.
        if manhattan == 1:
            return 1
        cell_est = 0.4 * min(open_cells, manhattan * manhattan // 2 + 4 * manhattan)
        bit_est = cells * (0.008 + 0.0001 * manhattan)
        # A large maze goes to the bitboard search even when S and E
        # are close: close endpoints separated by a wall (the kit's
        # cup-of-walls trap) make the cell search visit most of the
        # grid, while the bitboard search's waste on a truly short
        # path is only its layer construction.
        if share >= 0.55 and (bit_est < cell_est or cells >= 50000):
            if _isolated(block, rows, cols, start) or _isolated(
                block, rows, cols, goal
            ):
                return -1
            # Budget: levels at which the bitboard search would cost
            # as much as a full cell search of the open cells.
            per_level = 0.0001 * cells + 0.4
            budget = int(0.36 * open_cells / per_level)
            if manhattan <= budget:
                if _enclosed(block, rows, cols, goal) > _enclosed(
                    block, rows, cols, start
                ):
                    start, goal = goal, start
                answer = _bit_search(block, rows, cols, start, goal, budget)
                if answer is not None:
                    return answer
    return _cell_search(block, cols, start, goal)


def solve(data):
    data = data.strip(b"\n")
    if not data:
        return ""
    return "\n".join(str(solve_one(block)) for block in data.split(b"\n\n")) + "\n"


def main():
    names = []
    try:
        names = [x for x in os.listdir("/input") if x.endswith(".in")]
    except OSError:
        pass
    if names:
        name = names[0]
        with open("/input/" + name, "rb") as f:
            data = f.read()
        result = solve(data)
        os.makedirs("/output", exist_ok=True)
        with open("/output/" + name[:-3] + ".out", "w") as f:
            f.write(result)
    else:
        sys.stdout.write(solve(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()

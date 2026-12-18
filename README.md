# Maze shortest paths — half-width bipartite bitboard BFS + bidirectional cell BFS, practice file ~31 ms in-process

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/kansudo/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/kansudo/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

An exact maze shortest-path solver for the make.fun bounty
[u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447):
one Python 3.13 program (standard library only) reads a batch of grid
mazes (64 hidden mazes in 10 tests, up to about 320,000 cells a test)
from `/input/<id>.in` and writes one shortest-path length (or -1) per
maze to `/output/<id>.out`. Ranking is least CPU time among entries
passing every hidden case, with only the 9 fastest qualifying entries
reaching the timing heat, so the design targets constant-factor speed
from the start: the public practice file (6 mazes, 276 KB, answers
-1/37/-1/5170/521/1341) solves in about 31 ms in-process locally
(~71 ms as a subprocess against ~34 ms for a do-nothing program on
the same machine), where the kit's reference BFS spends about 147 ms
net CPU per hidden test on the graders.

## How it works

Two exact searches, chosen per maze by shape, because the two maze
families in the kit punish opposite designs:

- **Half-width bipartite bitboard BFS** for open, random-wall,
  lattice and room mazes, where the shortest path is close to the
  Manhattan distance. The grid is split by checkerboard colour; each
  colour layer stores a row in about half the grid width (cell
  (r, c) at column c//2 of its layer) as one Python integer, so a
  BFS level is a handful of big-integer shifts/ors on ints of half
  the cell count — every cell touched at once in C, no per-cell
  Python steps. On a synthetic 565x565 open maze (319k cells,
  distance 1128) this takes ~35 ms locally against ~127 ms for a
  per-cell BFS and ~55 ms for a full-width bitset BFS; a 565x565
  maze with 35% random walls takes ~43 ms against ~68 ms per-cell.
- **Bidirectional cell BFS** for corridor mazes — perfect mazes and
  serpentines, where the path runs to tens of thousands of moves
  while the frontier stays a few cells wide and a whole-grid bitset
  level costs the grid size for almost no progress (the kit's plain
  bitset variant timed out on the long-corridor test). A flat byte
  grid (newline column and padded rows as walls, visited marks in
  the grid), expanding the smaller frontier a level at a time;
  meeting the other side's visited ball is exact because both
  visited sets are complete balls. A synthetic 565x565 perfect maze
  (distance 33,900) takes ~48 ms and a width-3 serpentine
  (distance 80,652) ~118 ms, where the bitboard search would need
  seconds.
- **Dispatch** by open-cell share, Manhattan distance and a cost
  model of both searches (cell cost follows visited cells, bitboard
  cost follows path length times grid size). A large maze goes to
  the bitboard search even when S and E are close, because close
  endpoints separated by a wall (a cup of walls around S) make the
  cell search visit most of the grid. A bitboard search whose
  frontier is still corridor-width at level 48/128/256/512 — a
  corridor the share did not reveal — aborts to the cell search, as
  does one that runs past the cell search's estimated cost, so the
  bitboard path cannot run away on a long corridor. The bitboard
  search starts from the more pocketed endpoint (distance is
  symmetric), so a no-path maze whose small component holds one
  endpoint exhausts that component instead of the whole grid, and
  an isolated endpoint answers -1 at once. Tall mazes are
  transposed before layer construction so that step loops over the
  smaller dimension.

## Verification

- Public examples: brief (2/-1/6), 16 edge mazes and the practice
  file all match the kit's reference outputs exactly.
- Fuzzed against a plain deque BFS reference: 592 random small/medium
  mazes (1xN and Nx1, wall shares 0-70%, S/E anywhere) and 60 larger
  mazes (up to 700x500, wall shares 0-35%), 0 mismatches.
- Synthetic kit-scale mazes (319k cells each): open ~35 ms, 12-35%
  random walls ~37-43 ms, lattice ~33 ms, rooms ~39 ms, looped
  perfect maze ~38-56 ms, perfect maze ~48 ms, serpentines
  ~114-118 ms, wall-line no-path ~25 ms — all far inside the 1.9 s
  per-test cap, with the slowest family (serpentines) on the search
  whose cost follows visited cells, not path length.

## Run

`python3 -P -s main.py` reads the only file in `/input` and writes
`/output/<id>.out`; with no `/input` file it reads mazes from stdin
and writes answers to stdout.

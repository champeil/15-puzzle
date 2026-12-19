[![u-hamsyh-15-puzzle-speedrun-fastest-optimal-solver-77b754af](https://make.fun/badge/u-hamsyh-15-puzzle-speedrun-fastest-optimal-solver-77b754af.svg)](https://make.fun/bounty/u-hamsyh-15-puzzle-speedrun-fastest-optimal-solver-77b754af)
[![rank](https://make.fun/badge/u-hamsyh-15-puzzle-speedrun-fastest-optimal-solver-77b754af/champeil/15-puzzle/rank.svg)](https://make.fun/bounty/u-hamsyh-15-puzzle-speedrun-fastest-optimal-solver-77b754af)
[![reward](https://make.fun/badge/u-hamsyh-15-puzzle-speedrun-fastest-optimal-solver-77b754af/champeil/15-puzzle/reward.svg)](https://make.fun/bounty/u-hamsyh-15-puzzle-speedrun-fastest-optimal-solver-77b754af)

# 15-Puzzle Optimal Solver

![15-Puzzle](docs/intro.png)

Exact solver for the 15-puzzle, built for the make.fun brief
"15-Puzzle Speedrun: Fastest Optimal Solver Wins" and kept as a reusable
local solver (not submitted).

For each board (16 numbers 0-15 row-major, 0 = blank, goal `1..15, 0`) it
writes the **canonical shortest** blank-move sequence over `D/L/R/U`:
among all shortest solutions, the lexicographically first in the order
D < L < R < U. A solved board gets an empty line. Brief bounds: at most
64 boards per test, every board solvable with optimal length at most 30,
0.8 s wall cap per test.

## Algorithm

IDA* trying moves in D, L, R, U order, so the first solution found at the
optimal bound is the canonical one. Two admissible heuristics share that
skeleton:

- **Brief-scale boards:** Manhattan distance + 2 x linear conflicts, both
  maintained incrementally. A move's linear-conflict delta only involves
  the moved tile entering/leaving the two lines perpendicular to the move,
  so updating it is O(1)-ish instead of rescanning the board.
- **Hard boards:** dual reflected additive pattern database (PDB) +
  Manhattan, `h = max(row PDB sum, column PDB sum, Manhattan)`. Tiles are
  partitioned 4-4-4-3 by goal row; each group's abstract distance (blank
  moves free, moving a group tile costs 1) is precomputed by 0-1 BFS over
  (group tile positions, blank) — 524,160 states per 4-tile group. The
  reflected goal-column partition reuses the same four tables through
  transposed positions, so the dual costs no extra data. Table indices
  are maintained incrementally: a move updates only the moved tile's
  row-group and column-group index.

The PDB tables (3.2 MB) are **not embedded**: they are built lazily and
cached on disk (zlib ~0.42 MB, sha256-checked before use; relocate with
`FIFTEEN_PUZZLE_PDB_CACHE=<path>`, disable with `=off`). Building takes
~4 s CPU, so it only happens for boards provably beyond the brief —
initial heuristic > 30, or the IDA* bound rising past 30, either of which
implies optimal length > 30. Within the brief the PDB is used only when a
cache from an earlier run already exists and the board is hard enough
(Manhattan >= 26) to amortise the ~20-30 ms load. Brief-scale behaviour
with no cache is therefore identical to the plain Manhattan+LC solver.

Duplicate boards in a batch are solved once. Unsolvable boards (outside
the brief) are detected by parity and answered `UNSOLVABLE`.

Python 3.13 standard library only. Reads the single `.in` file in
`$MAKEFUN_INPUT_DIR` (default `/input`), writes the same-stem `.out` in
`$MAKEFUN_OUTPUT_DIR` (default `/output`).

## Verification (local, Python 3.12)

- grade-local (process driver, cache disabled): **score 100, 5/5**,
  L1 regrade reproduced byte for byte.
- 300 boards sampled from a BFS-from-goal table (depth <= 11, 7,692
  states): solver output equals the BFS-derived canonical sequence,
  0 mismatches; 100 of them also checked through the PDB path directly.
- 50 random-walk scrambles (optimal length 16-51): PDB path, full
  `solve()` and the previous Manhattan+LC solver all return the identical
  canonical sequence; root PDB heuristic never exceeds the optimal length
  (admissibility spot-check).
- Corrupt cache files are rejected by the sha256 check and ignored.
- Unsolvable boards (single swap) detected by parity; solved board
  returns the empty line.

## Speed (local solve-only, CPU time, best of 3; shared machine)

Warm PDB (tables already loaded), before = Manhattan+LC only:

| boards | before | after | speedup |
|---|---|---|---|
| practice, 9 boards (optimal 10-26) | 2.2 ms | 1.9 ms | 1.2x |
| brief-hard, 6 boards (optimal 28-30) | 96.7 ms | 79.9 ms | 1.2x |
| beyond brief, 8 boards (optimal 35) | 308.5 ms | 98.0 ms | 3.2x |
| beyond brief, 6 boards (optimal 41) | 652.0 ms | 207.0 ms | 3.2x |

Cold costs, paid once: building the tables ~3.7-4.3 s CPU (only triggered
by beyond-brief boards), loading the disk cache ~20-30 ms. A single
beyond-brief board with no cache can therefore be slower than the plain
solver; the cache makes later runs fast. Fully random boards (~53 moves)
remain hard for a Python IDA* even with the PDB, just roughly 3x less so.

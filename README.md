# Sokoban Blitz — Exact Fewest-Push Solver

[![make.fun · u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419](https://make.fun/badge/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419.svg)](https://make.fun/bounty/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419)
[![rank](https://make.fun/badge/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419/Tisitan/sokoban-blitz-solver/rank.svg)](https://make.fun/bounty/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419/leaderboard)
[![reward](https://make.fun/badge/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419/Tisitan/sokoban-blitz-solver/reward.svg)](https://make.fun/bounty/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419)

Pure Python 3.13 standard-library exact minimum-push Sokoban solver entered in the [make.fun Sokoban Blitz: Fewest-Push Solver in Least CPU](https://make.fun/bounty/u-bryanphan-sokoban-blitz-fewest-push-solver-in-least-10104419) competition.

## Overview

`main.py` computes the exact minimum number of box pushes required to place every box onto a goal (or `-1` if unsolvable) for batches of `1 <= T <= 32` walled Sokoban boards (`4 <= R, C <= 12`, `0 <= boxes <= 4`).

### Key Techniques

- **Bitboard Grid Encoding with Row Guard Bits**: Parses interior rows directly via `bytes.translate` + `int(..., 2)` so horizontal shifts (`<< 1`, `>> 1`) never wrap across rows.
- **Empty-Board Player Connectivity Pruning**: Flood-fills player reachability on the empty board to discard unreachable components and immediately detect unsolvable walled-off boxes while keeping already-satisfied unreachable boxes exact.
- **Lazy Bitboard Reverse-Pull BFS**: Runs parallel bitboard reverse-pull BFS from goals (single multi-source BFS fast path for `k = 1`, per-goal layer bitmasks for `k >= 2`) to determine exact alive cells and compute per-cell top-`k` goal distances lazily on demand.
- **Exact Greatest-Fixed-Point Freeze Deadlock Detection**: Parallel bitboard fixed-point check cached per box layout (`box_h`) that catches 2x2 box blocks, wall-locks, zigzag locks, and dead-cell-sandwiched boxes with zero false positives.
- **Exact Admissible & Consistent Bipartite Matching Heuristic**: Minimum-weight injective matching over each box's top-`k` closest goals (O(1) fast path when greedy closest goals are disjoint, exact suffix-bounded branch-and-bound on collisions, automatically pruning Hall-marriage goal-starvation deadlocks).
- **Dial Bucketed A\* with Lazy Flood-Fill & Component Merging**: LIFO within each `f`-bucket for optimal tie-breaking, lazy 2-phase Gauss-Seidel bitboard flood-fill on pop, and per-box-layout visited player-component bitmask merging.
- **Minimal Cold-Start Overhead**: Uses built-in `posix` low-level file I/O (`/input/<id>.in` -> `/output/<id>.out`, respecting `MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR`) with lazy `sys` stdin/stdout fallback for local sample testing.

## Usage

Competition file I/O mode (default `/input` -> `/output`, or override with `MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR`):

```bash
python3 main.py
```

Local stdin/stdout sample testing:

```bash
python3 main.py < sample.txt
```

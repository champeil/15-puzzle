"""Optimal 15-puzzle solver (make.fun brief: canonical shortest sequence).

For each board (16 numbers 0-15 row-major, 0 = blank, goal 1..15,0) writes
the shortest blank-move sequence over D/L/R/U that is lexicographically
first in the order D < L < R < U (plain alphabetical). Solved board -> empty
line. Boards are guaranteed solvable with optimal length <= 30, at most 64
boards per test, 0.8 s wall cap per test (brief bounds).

Algorithm: IDA* trying moves in D, L, R, U order (so the first solution
found at the optimal bound is the canonical one).

Two admissible heuristics, same search skeleton:

* Default (brief-scale boards): Manhattan distance + 2 * linear conflicts,
  both maintained incrementally per move. The linear-conflict delta of a
  move only involves the moved tile entering / leaving the two lines
  perpendicular to the move, so it is O(1)-ish.
* Hard boards: dual reflected additive pattern database (PDB) + Manhattan.
  Tiles are partitioned 4-4-4-3 by goal row; each group's abstract distance
  (blank moves free, moving a group tile costs 1) is precomputed by 0-1 BFS
  over (group tile positions, blank). The four group values sum to an
  admissible heuristic. The reflected (goal-column) partition reuses the
  same four tables through transposed positions, and the heuristic is
  max(row sum, column sum, Manhattan). Table indices are maintained
  incrementally: a move updates only the moved tile's row-group and
  column-group index.

PDB tables (3.2 MB) are built lazily and cached on disk (zlib, ~0.42 MB,
sha256-checked), never embedded: building takes seconds, so it only happens
for boards provably beyond the brief (initial heuristic > 30, or the IDA*
bound rises past 30, either of which implies optimal length > 30). Within
the brief, the PDB is used only when a cache from an earlier run already
exists and the board is hard enough to amortise loading it. Set
FIFTEEN_PUZZLE_PDB_CACHE to a path to relocate the cache, or "off" to
disable it (then hard boards build the tables in memory each process).

Duplicate boards in a batch are solved once (cache). Unsolvable boards
(outside the brief) are detected by parity and answered with the line
"UNSOLVABLE" instead of searching forever.

I/O: reads the single .in file in $MAKEFUN_INPUT_DIR (default /input),
writes the same-stem .out file in $MAKEFUN_OUTPUT_DIR (default /output).
Python 3.13 standard library only.
"""
import os
import sys

sys.setrecursionlimit(10000)

# Moves: 0=D, 1=L, 2=R, 3=U (canonical order). Reverse of m is 3-m.
# NB[blank] = tuple of (new_blank, move) in D, L, R, U order.
NB = []
for _p in range(16):
    _r, _c = divmod(_p, 4)
    _lst = []
    if _r < 3:
        _lst.append((_p + 4, 0))
    if _c > 0:
        _lst.append((_p - 1, 1))
    if _c < 3:
        _lst.append((_p + 1, 2))
    if _r > 0:
        _lst.append((_p - 4, 3))
    NB.append(tuple(_lst))
NB = tuple(NB)
# Neighbour cells only (for PDB generation).
NBP = tuple(tuple(q for q, _m in NB[p]) for p in range(16))

# MD[tile * 16 + pos] = Manhattan distance of tile at pos from its goal cell.
MD = [0] * 256
for _t in range(1, 16):
    _gr, _gc = divmod(_t - 1, 4)
    for _p in range(16):
        _r, _c = divmod(_p, 4)
        MD[_t * 16 + _p] = abs(_r - _gr) + abs(_c - _gc)
MD = tuple(MD)

GROW = tuple([0] + [(t - 1) // 4 for t in range(1, 16)])
GCOL = tuple([0] + [(t - 1) % 4 for t in range(1, 16)])
ROW = tuple(p // 4 for p in range(16))
COL = tuple(p % 4 for p in range(16))
# COLCELLS[c] = ((pos, row), ...) down column c; ROWCELLS[r] likewise.
COLCELLS = tuple(tuple((rr * 4 + c, rr) for rr in range(4)) for c in range(4))
ROWCELLS = tuple(tuple((r * 4 + cc, cc) for cc in range(4)) for r in range(4))
CH = "DLRU"

# --- Additive PDB (dual reflected 4-4-4-3) ---------------------------------
# Row groups by goal row; column groups are their transpose, served by the
# same tables with transposed positions. A table index is the group tile
# positions as nibbles (in group order) followed by the blank nibble; the
# solver maintains the index with the blank nibble zeroed and ORs the blank
# in at lookup time, so a move only updates the moved tile's two groups.
ROW_GROUPS = ((1, 2, 3, 4), (5, 6, 7, 8), (9, 10, 11, 12), (13, 14, 15))
COL_GROUPS = ((1, 5, 9, 13), (2, 6, 10, 14), (3, 7, 11, 15), (4, 8, 12))
TP = tuple((p % 4) * 4 + p // 4 for p in range(16))  # transpose of a cell
_RGI = [0] * 16
_RSH = [0] * 16
_CGI = [0] * 16
_CSH = [0] * 16
for _gi, _g in enumerate(ROW_GROUPS):
    for _i, _t in enumerate(_g):
        _RGI[_t] = _gi
        _RSH[_t] = 4 * (len(_g) - _i)
for _gi, _g in enumerate(COL_GROUPS):
    for _i, _t in enumerate(_g):
        _CGI[_t] = _gi
        _CSH[_t] = 4 * (len(_g) - _i)
_PDB_SIZES = (16 ** 5, 16 ** 5, 16 ** 5, 16 ** 4)
_PDB_RAW_LEN = sum(_PDB_SIZES)
_PDB_SHA256 = "0e4e651ff4b572e9bc2660c9a19ebb43692bd5933ca4978d77f5f1cb4fee5bd4"
_PDB = None            # tuple of 4 bytes tables once available
_PDB_CACHE_TRIED = False
_ABORT = object()      # sentinel: old search proved the board beyond-brief


def _pdb_cache_path():
    path = os.environ.get("FIFTEEN_PUZZLE_PDB_CACHE")
    if path is not None:
        return None if path == "off" else path
    return os.path.join(os.environ.get("TMPDIR", "/tmp"),
                        "15puzzle-pdb-4443-v1.zlib")


def _pdb_tables_from_raw(raw):
    """Split + verify raw table bytes; return tables or None."""
    if len(raw) != _PDB_RAW_LEN:
        return None
    import hashlib
    if hashlib.sha256(raw).hexdigest() != _PDB_SHA256:
        return None
    tables = []
    off = 0
    for size in _PDB_SIZES:
        tables.append(raw[off:off + size])
        off += size
    return tuple(tables)


def _load_pdb_cache():
    global _PDB, _PDB_CACHE_TRIED
    if _PDB is not None:
        return True
    if _PDB_CACHE_TRIED:
        return False
    _PDB_CACHE_TRIED = True
    path = _pdb_cache_path()
    if path is None:
        return False
    try:
        import zlib
        with open(path, "rb") as fh:
            raw = zlib.decompress(fh.read())
    except Exception:
        return False
    tables = _pdb_tables_from_raw(raw)
    if tables is None:
        return False
    _PDB = tables
    return True


def _gen_pdb_table(tiles):
    """Abstract distances for one tile group, by level 0-1 BFS from goal.

    State = nibbles (tile positions in group order, blank). Moving the
    blank through a non-group cell costs 0 (same level, closure first);
    swapping it with a group tile costs 1 (next level). Each state is
    assigned its final distance on first discovery.
    """
    k = len(tiles)
    dist = bytearray(b"\xff" * (16 ** (k + 1)))
    goal = 0
    for t in tiles:
        goal = (goal << 4) | (t - 1)
    goal = (goal << 4) | 15
    dist[goal] = 0
    shifts = [4 * (k - i) for i in range(k)]
    nbp = NBP
    frontier = [goal]
    d = 0
    while frontier:
        level = frontier
        stack = list(frontier)
        while stack:  # cost-0 closure within this level
            s = stack.pop()
            blank = s & 15
            mask = 0
            x = s >> 4
            for _ in range(k):
                mask |= 1 << (x & 15)
                x >>= 4
            for np_ in nbp[blank]:
                if not (mask >> np_) & 1:
                    ns = s + (np_ - blank)
                    if dist[ns] == 255:
                        dist[ns] = d
                        level.append(ns)
                        stack.append(ns)
        nxt = []
        nd = d + 1
        for s in level:  # cost-1 expansions
            blank = s & 15
            ps = [(s >> sh) & 15 for sh in shifts]
            for np_ in nbp[blank]:
                for i, p in enumerate(ps):
                    if p == np_:
                        ns = s + ((blank - np_) << shifts[i]) + (np_ - blank)
                        if dist[ns] == 255:
                            dist[ns] = nd
                            nxt.append(ns)
                        break
        frontier = nxt
        d = nd
    return bytes(dist)


def _build_pdb():
    global _PDB
    if _PDB is not None:
        return True
    raw = b"".join(_gen_pdb_table(g) for g in ROW_GROUPS)
    tables = _pdb_tables_from_raw(raw)
    if tables is None:
        return False
    _PDB = tables
    path = _pdb_cache_path()
    if path is not None:
        try:
            import zlib
            tmp = "%s.%d.tmp" % (path, os.getpid())
            with open(tmp, "wb") as fh:
                fh.write(zlib.compress(raw, 6))
            os.replace(tmp, path)
        except Exception:
            pass
    return True


def _ensure_pdb(build):
    return _PDB is not None or _load_pdb_cache() or (build and _build_pdb())


def _lc_board(b):
    """2 * (linear conflicts) of the whole board (initial heuristic only)."""
    conf = 0
    for r in range(4):
        tiles = [b[r * 4 + c] for c in range(4)
                 if b[r * 4 + c] and GROW[b[r * 4 + c]] == r]
        for i in range(len(tiles)):
            ti = tiles[i]
            for j in range(i + 1, len(tiles)):
                if ti > tiles[j]:
                    conf += 1
    for c in range(4):
        tiles = [b[r * 4 + c] for r in range(4)
                 if b[r * 4 + c] and GCOL[b[r * 4 + c]] == c]
        for i in range(len(tiles)):
            ti = tiles[i]
            for j in range(i + 1, len(tiles)):
                if ti > tiles[j]:
                    conf += 1
    return conf * 2


def solvable(board):
    """Parity test: solvable iff inversions + blank row-from-bottom is odd."""
    inv = 0
    tiles = [t for t in board if t]
    for i in range(len(tiles)):
        ti = tiles[i]
        for j in range(i + 1, len(tiles)):
            if ti > tiles[j]:
                inv += 1
    blank_row_from_bottom = 4 - (board.index(0) // 4)
    return (inv + blank_row_from_bottom) % 2 == 1


def _solve_mdlc(b, blank, h0, abort_past_brief):
    """IDA* with Manhattan + linear conflicts. Returns the canonical move
    string, or _ABORT if abort_past_brief and the bound rises past 30
    (proving the board beyond the brief, so the PDB is worth building)."""
    path = []
    nb, md, grow, gcol = NB, MD, GROW, GCOL
    row, col = ROW, COL
    colcells, rowcells = COLCELLS, ROWCELLS

    def dfs(blank, g, h, prev, bound):
        f = g + h
        if f > bound:
            return f
        if h == 0:
            return -1
        min_next = 999
        br, bc = row[blank], col[blank]
        g1 = g + 1
        for np_, mv in nb[blank]:
            if mv == prev:
                continue
            tile = b[np_]
            t16 = tile * 16
            dh = md[t16 + blank] - md[t16 + np_]
            if mv == 1 or mv == 2:  # horizontal: column conflicts change
                nc = col[np_]
                if gcol[tile] == nc:  # leaving its goal column
                    cnt = 0
                    for pos, rr in colcells[nc]:
                        s = b[pos]
                        if s and gcol[s] == nc and (
                                (rr < br and s > tile)
                                or (rr > br and s < tile)):
                            cnt += 1
                    dh -= cnt + cnt
                if gcol[tile] == bc:  # entering its goal column
                    cnt = 0
                    for pos, rr in colcells[bc]:
                        s = b[pos]
                        if s and gcol[s] == bc and (
                                (rr < br and s > tile)
                                or (rr > br and s < tile)):
                            cnt += 1
                    dh += cnt + cnt
            else:  # vertical: row conflicts change
                nr = row[np_]
                if grow[tile] == nr:  # leaving its goal row
                    cnt = 0
                    for pos, cc in rowcells[nr]:
                        s = b[pos]
                        if s and grow[s] == nr and (
                                (cc < bc and s > tile)
                                or (cc > bc and s < tile)):
                            cnt += 1
                    dh -= cnt + cnt
                if grow[tile] == br:  # entering its goal row
                    cnt = 0
                    for pos, cc in rowcells[br]:
                        s = b[pos]
                        if s and grow[s] == br and (
                                (cc < bc and s > tile)
                                or (cc > bc and s < tile)):
                            cnt += 1
                    dh += cnt + cnt
            b[blank] = tile
            b[np_] = 0
            path.append(mv)
            t = dfs(np_, g1, h + dh, 3 - mv, bound)
            if t == -1:
                return -1
            if t < min_next:
                min_next = t
            path.pop()
            b[np_] = tile
            b[blank] = 0
        return min_next

    bound = h0
    while True:
        if abort_past_brief and bound > 30:
            return _ABORT
        t = dfs(blank, 0, h0, -1, bound)
        if t == -1:
            return "".join(CH[m] for m in path)
        bound = t


def _solve_pdb(b, blank, md0):
    """IDA* with h = max(dual additive PDB, Manhattan). Same D/L/R/U move
    order, so the first solution at the optimal bound is canonical."""
    pos = [0] * 16
    for p, t in enumerate(b):
        pos[t] = p
    idx = [0] * 8
    for gi, g in enumerate(ROW_GROUPS):
        v = 0
        for t in g:
            v = (v << 4) | pos[t]
        idx[gi] = v << 4
    for gi, g in enumerate(COL_GROUPS):
        v = 0
        for t in g:
            v = (v << 4) | TP[pos[t]]
        idx[4 + gi] = v << 4
    t0, t1, t2, t3 = _PDB
    nb, md = NB, MD
    rgi, rsh, cgi, csh, tp = _RGI, _RSH, _CGI, _CSH, TP
    path = []

    def pdb_h(blank):
        r = t0[idx[0] | blank] + t1[idx[1] | blank] \
            + t2[idx[2] | blank] + t3[idx[3] | blank]
        tb = tp[blank]
        c = t0[idx[4] | tb] + t1[idx[5] | tb] \
            + t2[idx[6] | tb] + t3[idx[7] | tb]
        return r if r > c else c

    def dfs(blank, g, h, prev, bound):
        r = t0[idx[0] | blank] + t1[idx[1] | blank] \
            + t2[idx[2] | blank] + t3[idx[3] | blank]
        tb = tp[blank]
        c = t0[idx[4] | tb] + t1[idx[5] | tb] \
            + t2[idx[6] | tb] + t3[idx[7] | tb]
        if c > r:
            r = c
        hh = h if h > r else r
        f = g + hh
        if f > bound:
            return f
        if h == 0:
            return -1
        min_next = 999
        g1 = g + 1
        for np_, mv in nb[blank]:
            if mv == prev:
                continue
            tile = b[np_]
            dh = md[tile * 16 + blank] - md[tile * 16 + np_]
            rg = rgi[tile]
            cg = cgi[tile]
            dr = (blank - np_) << rsh[tile]
            dc = (tp[blank] - tp[np_]) << csh[tile]
            idx[rg] += dr
            idx[4 + cg] += dc
            b[blank] = tile
            b[np_] = 0
            path.append(mv)
            t = dfs(np_, g1, h + dh, 3 - mv, bound)
            if t == -1:
                return -1
            if t < min_next:
                min_next = t
            path.pop()
            b[np_] = tile
            b[blank] = 0
            idx[rg] -= dr
            idx[4 + cg] -= dc
        return min_next

    bound = pdb_h(blank)
    if md0 > bound:
        bound = md0
    while True:
        t = dfs(blank, 0, md0, -1, bound)
        if t == -1:
            return "".join(CH[m] for m in path)
        bound = t


def solve(board):
    """Canonical shortest move string, or None if unsolvable."""
    if not solvable(board):
        return None
    b = list(board)
    blank = b.index(0)
    md0 = 0
    for p in range(16):
        t = b[p]
        if t:
            md0 += MD[t * 16 + p]
    if md0 == 0:
        return ""
    h0 = md0 + _lc_board(b)
    if h0 > 30:
        # Optimal length > 30: beyond the brief, PDB build is worthwhile.
        if _ensure_pdb(build=True):
            return _solve_pdb(b, blank, md0)
        return _solve_mdlc(b, blank, h0, abort_past_brief=False)
    if md0 >= 26 and _ensure_pdb(build=False):
        return _solve_pdb(b, blank, md0)
    if _PDB is not None and md0 >= 20:
        return _solve_pdb(b, blank, md0)
    ans = _solve_mdlc(b, blank, h0, abort_past_brief=True)
    if ans is _ABORT:
        if _ensure_pdb(build=True):
            return _solve_pdb(b, blank, md0)
        return _solve_mdlc(b, blank, h0, abort_past_brief=False)
    return ans


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    names = [n for n in os.listdir(in_dir) if n.endswith(".in")]
    if not names:
        names = os.listdir(in_dir)
    name = sorted(names)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    nums = list(map(int, data.split()))
    boards = [tuple(nums[i:i + 16]) for i in range(0, len(nums) - 15, 16)]
    cache = {}
    out_lines = []
    for board in boards:
        ans = cache.get(board)
        if ans is None:
            ans = solve(board)
            if ans is None:
                ans = "UNSOLVABLE"
            cache[board] = ans
        out_lines.append(ans)
    os.makedirs(out_dir, exist_ok=True)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write("\n".join(out_lines))
        if out_lines:
            fh.write("\n")


if __name__ == "__main__":
    main()

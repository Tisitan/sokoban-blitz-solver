import posix

# One byte-translate table per board mask: open cells, boxes, goals, player.
# Each cell is one bit of a row-major integer, so a shift by 1 moves a cell
# sideways and a shift by w moves it down; the outer wall columns keep the
# sideways shifts from wrapping into the neighbouring row.
TR = [
    bytes.maketrans(b"#.BGP*+", m)
    for m in (b"0111111", b"0010010", b"0001011", b"0000101")
]


def _flood(r, free, w):
    # Player reachability: one vertical and one horizontal half-step per round,
    # so the wavefront grows as a square and needs about half as many rounds.
    p = 0
    while r != p:
        p = r
        r = (r | r << w | r >> w) & free
        r = (r | r << 1 | r >> 1) & free
    return r


def _match(tops, i, used, s, best):
    # Exact minimum-cost injective box->goal assignment, branch and bound over
    # each box's k nearest goals (the k nearest always suffice, see README).
    for d, g in tops[i]:
        if (ns := s + d) >= best:
            break
        if not used & g:
            if not i:
                return ns
            best = _match(tops, i - 1, used | g, ns, best)
    return best


def solve_level(w, rows):
    grid = b"".join(rows[1:-1])
    open_mask, boxes, goals, player = [int(grid.translate(t), 2) for t in TR]
    if not boxes & ~goals:
        return 0
    k = boxes.bit_count()
    not_goals = open_mask ^ goals
    # pl/pr/pu/pd: cells whose left/right/up/down neighbour is also open, i.e.
    # the cells a box may be pushed into along that axis.
    pl, pr = open_mask & open_mask << 1, open_mask & open_mask >> 1
    pu, pd = open_mask & open_mask << w, open_mask & open_mask >> w

    # Reverse-pull BFS from every goal: layer d of a goal holds the cells from
    # which a lone box reaches that goal in d pushes.  The union is the set of
    # cells a box may ever stand on, which marks every static dead square.
    layers, alive, m = [], 0, goals
    while m:
        cur = m & -m
        m ^= cur
        ls, seen = [], cur
        while cur:
            ls.append(seen)
            cur = (cur >> 1 & pl | cur << 1 & pr | cur >> w & pu | cur << w & pd) & ~seen
            seen |= cur
        alive |= seen
        layers.append(ls)
    if boxes & ~alive:
        return -1
    box_h, top_map = {}, {}

    def eval_boxes(bx):
        # Each box contributes its nearest goal; that greedy sum is the exact
        # matching whenever the nearest goals are pairwise distinct, and it
        # also reports goal starvation, which no later state can repair.
        tops, used, s0, mm = [], 0, 0, bx
        while mm:
            b = mm & -mm
            mm ^= b
            if (t := top_map.get(b)) is None:
                pairs = []
                for gi, ls in enumerate(layers):
                    if ls[-1] & b:
                        d = 0
                        while not ls[d] & b:
                            d += 1
                        pairs.append((d, 1 << gi))
                pairs.sort()
                t = top_map[b] = pairs[:k]
            tops.append(t)
            d0, g0 = t[0]
            s0 += d0
            used |= g0
        best = s0 if used.bit_count() == k else _match(tops, k - 1, 0, 0, 10000)
        box_h[bx] = best
        return best

    h0 = eval_boxes(boxes)
    if h0 >= 10000:
        return -1

    # Dial's bucketed A*: one list per f = pushes + h, always drained in f
    # order.  The player's walkable area is filled in when a state is popped
    # and remembered per box layout, so a second state with the same boxes and
    # the same area is skipped without a flood fill.
    buckets = {h0: [(boxes, player, 0)]}
    visited = {}
    visited_get, box_h_get = visited.get, box_h.get
    while buckets:
        f = min(buckets)
        cur = buckets[f]
        while cur:
            bx, pbit, ng = cur.pop()
            v = visited_get(bx, 0)
            if v & pbit:
                continue
            free = open_mask ^ bx
            reach = _flood(pbit, free, w)
            visited[bx] = v | reach
            ng += 1
            fa = free & alive
            for m, sh in (
                (bx & reach << 1 & fa >> 1, 1),
                (bx & reach >> 1 & fa << 1, -1),
                (bx & reach << w & fa >> w, w),
                (bx & reach >> w & fa << w, -w),
            ):
                while m:
                    b = m & -m
                    m ^= b
                    d = b << sh if sh > 0 else b >> -sh
                    nb = bx ^ b | d
                    if not nb & not_goals:
                        return ng
                    if visited_get(nb, 0) & b:
                        continue
                    if (nh := box_h_get(nb)) is None:
                        nh = eval_boxes(nb)
                    if nh < 10000:
                        buckets.setdefault(ng + nh, []).append((nb, b, ng))
        del buckets[f]
    return -1


def solve_batch(data):
    lines = data.splitlines()
    pos = 1
    out = []
    for _ in range(int(lines[0])):
        r, c = map(int, lines[pos].split())
        out.append(str(solve_level(c, lines[pos + 1 : pos + 1 + r])))
        pos += r + 1
    return ("\n".join(out) + "\n").encode()


if __name__ == "__main__":
    d = posix.environ.get(b"MAKEFUN_INPUT_DIR", b"/input")
    try:
        names = posix.listdir(d)
    except OSError:
        posix.write(1, solve_batch(posix.read(0, 65536)))
    else:
        o = posix.environ.get(b"MAKEFUN_OUTPUT_DIR", b"/output")
        for n in names:
            if n.endswith(b".in"):
                f = posix.open(d + b"/" + n, posix.O_RDONLY)
                r = solve_batch(posix.read(f, 65536))
                posix.close(f)
                f = posix.open(o + b"/" + n[:-3] + b".out", 577, 0o644)
                posix.write(f, r)
                posix.close(f)
    posix._exit(0)

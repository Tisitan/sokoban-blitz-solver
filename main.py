import posix

TR_OPEN = bytes.maketrans(b"#.BGP*+", b"0111111")
TR_BOX = bytes.maketrans(b"#.BGP*+", b"0010010")
TR_GOAL = bytes.maketrans(b"#.BGP*+", b"0001011")
TR_PLAY = bytes.maketrans(b"#.BGP*+", b"0000101")


def _rev_bfs(start, pl, pr, pu, pd, w):
    layers = []
    cur = seen = start
    while cur:
        layers.append(cur)
        nxt = (
            ((cur >> 1) & pl)
            | ((cur << 1) & pr)
            | ((cur >> w) & pu)
            | ((cur << w) & pd)
        ) & ~seen
        seen |= nxt
        cur = nxt
    return seen, layers


def _match_dfs(tops, rem, last, i, used, cur_sum, best):
    if i == last:
        for d, g in tops[i]:
            if not (used & g):
                s = cur_sum + d
                return s if s < best else best
        return best
    lb = rem[i + 1]
    for d, g in tops[i]:
        if cur_sum + d + lb >= best:
            return best
        if not (used & g):
            best = _match_dfs(tops, rem, last, i + 1, used | g, cur_sum + d, best)
    return best


def solve_level(w, rows):
    grid = b"".join(rows[1:-1])
    open_mask = int(grid.translate(TR_OPEN), 2)
    boxes = int(grid.translate(TR_BOX), 2)
    if not boxes:
        return 0
    goals = int(grid.translate(TR_GOAL), 2)
    if not (boxes & ~goals):
        return 0
    player = int(grid.translate(TR_PLAY), 2)

    # Empty-board player connectivity pruning
    reach0 = player
    while True:
        prev = reach0
        reach0 = (reach0 | (reach0 << 1) | (reach0 >> 1)) & open_mask
        reach0 = (reach0 | (reach0 << w) | (reach0 >> w)) & open_mask
        if reach0 == prev:
            break

    if (boxes & ~reach0) & ~goals:
        return -1

    open_mask = reach0
    boxes &= reach0
    goals &= reach0
    if not boxes or not (boxes & ~goals):
        return 0

    k = boxes.bit_count()
    if k > goals.bit_count():
        return -1

    not_goals = open_mask ^ goals
    pl = open_mask & (open_mask << 1)
    pr = open_mask & (open_mask >> 1)
    pu = open_mask & (open_mask << w)
    pd = open_mask & (open_mask >> w)

    box_h = {}
    box_h_get = box_h.get

    if k == 1:
        alive, layers1 = _rev_bfs(goals, pl, pr, pu, pd, w)
        if not (boxes & alive):
            return -1

        def eval_boxes(bx):
            for d, mask in enumerate(layers1):
                if mask & bx:
                    box_h[bx] = d
                    return d
            box_h[bx] = -1
            return -1
    else:
        goal_layers = []
        alive = 0
        m = goals
        gbit = 1
        while m:
            gb = m & -m
            m ^= gb
            seen_g, layers_g = _rev_bfs(gb, pl, pr, pu, pd, w)
            alive |= seen_g
            goal_layers.append((gbit, seen_g, layers_g))
            gbit <<= 1

        if boxes & ~alive:
            return -1

        h_blk = open_mask ^ (
            open_mask & (open_mask << 1) & (open_mask >> 1) & ((alive << 1) | (alive >> 1))
        )
        v_blk = open_mask ^ (
            open_mask & (open_mask << w) & (open_mask >> w) & ((alive << w) | (alive >> w))
        )

        top_map = {}
        top_get = top_map.get

        def get_top(b):
            pairs = []
            for gb_id, seen_g, layers_g in goal_layers:
                if seen_g & b:
                    for d, mask in enumerate(layers_g):
                        if mask & b:
                            pairs.append((d, gb_id))
                            break
            pairs.sort()
            res = pairs[:k]
            top_map[b] = res
            return res

        def eval_boxes(bx):
            # Exact greatest-fixed-point freeze deadlock detection
            fm = bx
            while fm & not_goals:
                nfm = fm & (h_blk | (fm << 1) | (fm >> 1)) & (v_blk | (fm << w) | (fm >> w))
                if nfm == fm:
                    box_h[bx] = -1
                    return -1
                fm = nfm

            # Exact min-weight bipartite matching over each box's top-k closest goals
            b0 = bx & -bx
            t = bx ^ b0
            ta = top_get(b0) or get_top(b0)
            da0, ga0 = ta[0]
            if k == 2:
                tb = top_get(t) or get_top(t)
                db0, gb0 = tb[0]
                if ga0 != gb0:
                    best = da0 + db0
                else:
                    best = 10000
                    if len(tb) > 1:
                        best = da0 + tb[1][0]
                    if len(ta) > 1 and ta[1][0] + db0 < best:
                        best = ta[1][0] + db0
            else:
                b1 = t & -t
                t ^= b1
                tb = top_get(b1) or get_top(b1)
                db0, gb0 = tb[0]
                if k == 3:
                    tc = top_get(t) or get_top(t)
                    dc0, gc0 = tc[0]
                    if (ga0 | gb0 | gc0).bit_count() == 3:
                        best = da0 + db0 + dc0
                    else:
                        best = _match_dfs((ta, tb, tc), (0, db0 + dc0, dc0), 2, 0, 0, 0, 10000)
                else:  # k == 4
                    b2 = t & -t
                    tc = top_get(b2) or get_top(b2)
                    td = top_get(t ^ b2) or get_top(t ^ b2)
                    dc0, gc0 = tc[0]
                    dd0, gd0 = td[0]
                    if (ga0 | gb0 | gc0 | gd0).bit_count() == 4:
                        best = da0 + db0 + dc0 + dd0
                    else:
                        best = _match_dfs(
                            (ta, tb, tc, td),
                            (0, db0 + dc0 + dd0, dc0 + dd0, dd0),
                            3,
                            0,
                            0,
                            0,
                            10000,
                        )

            if best >= 10000:
                box_h[bx] = -1
                return -1
            box_h[bx] = best
            return best

    h0 = eval_boxes(boxes)
    if h0 < 0:
        return -1

    # Dial bucketed A* with lazy flood-fill on pop and visited player-component merging
    nbuckets = h0 + 64
    buckets = [[] for _ in range(nbuckets)]
    buckets[h0].append((boxes, player))
    visited = {}
    visited_get = visited.get
    f = h0

    while True:
        while f < nbuckets and not buckets[f]:
            f += 1
        if f >= nbuckets:
            return -1
        cur_bucket = buckets[f]
        while cur_bucket:
            bx, pbit = cur_bucket.pop()
            v = visited_get(bx, 0)
            if v & pbit:
                continue

            # 2-phase Gauss-Seidel bitboard flood-fill
            free = open_mask ^ bx
            reach = pbit
            while True:
                prev = reach
                reach = (reach | (reach << 1) | (reach >> 1)) & free
                reach = (reach | (reach << w) | (reach >> w)) & free
                if reach == prev:
                    break

            visited[bx] = v | reach
            ng = f - box_h[bx] + 1
            free_alive = free & alive

            for m, sh in (
                (bx & (reach << 1) & (free_alive >> 1), 1),
                (bx & (reach >> 1) & (free_alive << 1), -1),
                (bx & (reach << w) & (free_alive >> w), w),
                (bx & (reach >> w) & (free_alive << w), -w),
            ):
                while m:
                    b = m & -m
                    m ^= b
                    nb = (bx ^ b) | (b << sh if sh > 0 else b >> -sh)
                    if not (nb & not_goals):
                        return ng
                    if visited_get(nb, 0) & b:
                        continue
                    nh = box_h_get(nb)
                    if nh is None:
                        nh = eval_boxes(nb)
                    if nh >= 0:
                        nf = ng + nh
                        while nf >= nbuckets:
                            buckets.append([])
                            nbuckets += 1
                        buckets[nf].append((nb, b))


def solve_batch(data):
    lines = data.splitlines()
    if not lines:
        return b""
    t = int(lines[0])
    pos = 1
    out = []
    for _ in range(t):
        r, c = map(int, lines[pos].split())
        pos += 1
        out.append(str(solve_level(c, lines[pos : pos + r])))
        pos += r
    return ("\n".join(out) + "\n").encode("ascii")


def main():
    in_dir = posix.environ.get(b"MAKEFUN_INPUT_DIR", b"/input")
    out_dir = posix.environ.get(b"MAKEFUN_OUTPUT_DIR", b"/output")
    try:
        in_files = [n for n in posix.listdir(in_dir) if n.endswith(b".in")]
    except OSError:
        in_files = None

    if in_files:
        in_files.sort()
        wflags = posix.O_WRONLY | posix.O_CREAT | posix.O_TRUNC
        for name in in_files:
            fd = posix.open(in_dir + b"/" + name, posix.O_RDONLY)
            chunks = []
            while buf := posix.read(fd, 65536):
                chunks.append(buf)
            posix.close(fd)
            res = solve_batch(b"".join(chunks))
            fd = posix.open(out_dir + b"/" + name[:-3] + b".out", wflags, 0o644)
            while res:
                res = res[posix.write(fd, res) :]
            posix.close(fd)
    else:
        import sys

        sys.stdout.buffer.write(solve_batch(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()

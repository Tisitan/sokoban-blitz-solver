import posix

TR = [
    bytes.maketrans(b"#.BGP*+", m)
    for m in (b"0111111", b"0010010", b"0001011", b"0000101")
]


def _flood(r, free, w):
    prev = 0
    while r != prev:
        prev = r
        r = (r | r << 1 | r >> 1) & free
        r = (r | r << w | r >> w) & free
    return r


def _match(tops, i, used, s, best):
    for d, g in tops[i]:
        ns = s + d
        if ns >= best:
            break
        if not (used & g):
            if not i:
                return ns
            best = _match(tops, i - 1, used | g, ns, best)
    return best


def solve_level(w, rows):
    grid = b"".join(rows[1:-1])
    open_mask, boxes, goals, player = [int(grid.translate(t), 2) for t in TR]

    # Empty-board player connectivity pruning
    open_mask = _flood(player, open_mask, w)
    if boxes & ~open_mask & ~goals:
        return -1
    boxes &= open_mask
    goals &= open_mask
    if not (boxes & ~goals):
        return 0

    k = boxes.bit_count()
    not_goals = open_mask ^ goals
    pl = open_mask & open_mask << 1
    pr = open_mask & open_mask >> 1
    pu = open_mask & open_mask << w
    pd = open_mask & open_mask >> w

    # Exact bitboard reverse-pull BFS (cumulative layers; multi-source fast path for k == 1)
    goal_layers = []
    alive = 0
    m = goals
    while m:
        cur = m if k == 1 else m & -m
        m ^= cur
        layers = []
        seen = cur
        while cur:
            layers.append(seen)
            cur = (
                cur >> 1 & pl
                | cur << 1 & pr
                | cur >> w & pu
                | cur << w & pd
            ) & ~seen
            seen |= cur
        alive |= seen
        goal_layers.append(layers)

    if boxes & ~alive:
        return -1

    h_blk = ~(pl & pr & (alive << 1 | alive >> 1))
    v_blk = ~(pu & pd & (alive << w | alive >> w))
    box_h = {}
    top_map = {}

    def eval_boxes(bx):
        # Exact greatest-fixed-point freeze deadlock detection
        fm = bx
        while fm & not_goals:
            nfm = fm & (h_blk | fm << 1 | fm >> 1) & (v_blk | fm << w | fm >> w)
            if nfm == fm:
                box_h[bx] = 10000
                return 10000
            fm = nfm

        # Exact min-weight bipartite matching over each box's top-k closest goals
        tops = []
        used = s0 = 0
        mm = bx
        while mm:
            b = mm & -mm
            mm ^= b
            t = top_map.get(b)
            if t is None:
                pairs = []
                for gi, layers_g in enumerate(goal_layers):
                    if layers_g[-1] & b:
                        for d, mask in enumerate(layers_g):
                            if mask & b:
                                pairs.append((d, 1 << gi))
                                break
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

    # Dial bucketed A* with lazy flood-fill on pop and visited player-component merging
    buckets = {h0: [(boxes, player)]}
    visited = {}
    visited_get = visited.get
    box_h_get = box_h.get

    while buckets:
        f = min(buckets)
        cur_bucket = buckets[f]
        while cur_bucket:
            bx, pbit = cur_bucket.pop()
            v = visited_get(bx, 0)
            if v & pbit:
                continue

            free = open_mask ^ bx
            reach = _flood(pbit, free, w)
            visited[bx] = v | reach
            ng = f - box_h[bx] + 1
            free_alive = free & alive

            for s in (1, w):
                for m, sh in (
                    (bx & reach << s & free_alive >> s, s),
                    (bx & reach >> s & free_alive << s, -s),
                ):
                    while m:
                        b = m & -m
                        m ^= b
                        nb = bx ^ b | (b << sh if sh > 0 else b >> -sh)
                        if not (nb & not_goals):
                            return ng
                        if visited_get(nb, 0) & b:
                            continue
                        if (nh := box_h_get(nb)) is None:
                            nh = eval_boxes(nb)
                        if nh < 10000:
                            buckets.setdefault(ng + nh, []).append((nb, b))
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
    env = posix.environ
    in_dir = env.get(b"MAKEFUN_INPUT_DIR", b"/input")
    try:
        names = [n for n in posix.listdir(in_dir) if n.endswith(b".in")]
    except OSError:
        names = ()

    if not names:
        posix.write(1, solve_batch(posix.read(0, 65536)))
    else:
        out_dir = env.get(b"MAKEFUN_OUTPUT_DIR", b"/output")
        for name in names:
            fd = posix.open(in_dir + b"/" + name, posix.O_RDONLY)
            res = solve_batch(posix.read(fd, 65536))
            posix.close(fd)
            fd = posix.open(
                out_dir + b"/" + name[:-3] + b".out",
                posix.O_WRONLY | posix.O_CREAT | posix.O_TRUNC,
                0o644,
            )
            posix.write(fd, res)
            posix.close(fd)

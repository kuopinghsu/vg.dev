#!/usr/bin/env python3
"""Floorplans of the blocks and of the chip.  Runs inside the vg-pnr image (or any Python 3).

usage: floorplan.py <folder of partition.py> [--chip chip.txt] [--search ROUNDS] [--image x.svg]

chip.txt holds the arrangement as a slicing tree in postfix form: names of blocks, "|" puts the two
parts before it side by side, "-" the second above the first.  --search looks for a better one
(simulated annealing over area and length of the wires between the blocks) and writes chip.txt.
A line "border A B um" moves the border between A and its right neighbour B, for a block that has more
wires than its area has tracks; the other blocks stay where they are.
A line "middle A um" limits the height between the rows of SRAMs in A: the rows at the top move down to
the cells and the rest of the height stays empty above them.  "swap A X Y" exchanges two SRAMs of A.
"beside A left" (or right) puts the columns of SRAMs in A all at that side, for a block with many ports
at the other one: registers that belong to ports behind SRAMs end up in the gaps between the SRAMs.
A line "later PORTS ns" is for budget.py: the block that drives these ports gets more time.

In a block the SRAMs stand around the cells: rows at the bottom and at the top, and columns at the left
and at the right.  The middle should be nearly square, because the slow paths run across it; a block
with many SRAMs and only rows would have a strip of cells.  A port sits on the side
that faces the block at its other end; the ports of two neighbours have the same order on both
sides of the channel, so the wires between them are straight.

results: B/fp.tcl for every block and top/fp.tcl, read by pnr.tcl
         top/wires.txt   port, driving block, then block:um for the length to every user (budget.py)
"""
import argparse, collections, json, math, os, random, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument('dir')
ap.add_argument('--chip', default=HERE + '/chip.txt')
ap.add_argument('--channel', type=float, default=80, help='um between the blocks')
ap.add_argument('--search', type=int, default=0)
ap.add_argument('--seed', type=int, default=1)
ap.add_argument('--heat', type=float, default=1.5, help='0.2: only improve the arrangement in chip.txt')
ap.add_argument('--image')
a = ap.parse_args()
SX, SY = 0.19, 1.4            # site
GX, GY = 12.0, 15.4           # um between SRAMs
EDGE = 7.0                    # um from the edge of the block to the cells
CH = a.channel
PITCH = 0.56                  # um between two pins on a layer; a side has two layers
up = lambda v, g: math.ceil(v / g - 1e-6) * g


class Block:
    def __init__(self, name):
        self.name = name
        self.i = json.load(open(f'{a.dir}/{name}/info.json'))
        self.cells = self.i['cell_area'] / self.i['utilisation']
        kinds = {}
        for m in self.i['macros']:
            kinds.setdefault((m[2], m[3]), []).append(m[0])
        self.kinds = sorted(kinds.items(), key=lambda k: -k[0][1])
        self.ports = [l.split() for l in open(f'{a.dir}/{name}/ports.txt') if l.strip()]
        self.shapes = self.curve()

    def plans(self, w):
        """Arrangements of the SRAMs for a width: (height, longer / shorter side of the middle, rows
        across the block, columns beside the middle, SRAMs in one of those, height of all but the middle,
        width of the middle)."""
        if not self.kinds:
            h = self.cells / (w - 2 * EDGE)
            return [(h + 2 * EDGE, 1, [], 0, 0, 2 * EDGE, w - 2 * EDGE)]
        out = []
        fixed = []              # rows of the rarer kinds
        *few, ((mw, mh), names) = sorted(self.kinds, key=lambda k: len(k[1]))
        wide = w - 2 * EDGE - 2
        for (fw, fh), fn in few:
            n = max(1, int(wide // (fw + GX)))
            fixed += [(fw, fh, fn[i:i + n]) for i in range(0, len(fn), n)]
        n, N = max(1, int(wide // (mw + GX))), len(names)
        for k in range(n):
            for hy in range(1, N // k + 2) if k else [0]:
                full = max(N - k * hy, 0)
                rows = fixed + [(mw, mh, names[i:min(i + n, full)]) for i in range(0, full, n)]
                h = 2 * EDGE + GY + sum(x[1] + GY for x in rows)
                # the last row can have room left, which belongs to the middle
                last = rows[-1] if rows else None
                room = (wide - len(last[2]) * (last[0] + GX)) * last[1] * 0.8 if last else 0
                wm = wide - k * (mw + GX)
                if wm < 100:
                    continue
                hm = max(hy * (mh + GY) - GY, (self.cells - max(room, 0)) / wm)
                out.append((h + hm, max(wm / hm, hm / wm), rows, k, hy, h, wm))
        return out

    def height(self, w):
        p = self.plans(w)
        good = [x for x in p if x[1] < 1.8] or [min(p, key=lambda x: x[1])]
        return min(x[0] for x in good)

    def curve(self):
        """Possible sizes (w, h) with the channel, smallest first; none is worse than another in both."""
        out = []
        w = max([min(300, 0.7 * math.sqrt(self.cells))] + [k[0][0] + 2 * EDGE + 2 * GX for k in self.kinds])
        while w < 3200:
            h = self.height(w)
            if 0.45 < w / h < 2.2 and (not out or h + CH < out[-1][1] - 5):
                out.append((w + SX * 40 + CH, h + SY * 4 + CH))   # room for rounding to the site
            w += 20
        return out

    def place(self, w, h):
        self.w, self.h = up(w, SX * 20), up(h, SY * 2)
        plans = self.plans(self.w)
        if self.name in limit:                    # the SRAMs beside a low middle have to fit there
            mh = max(self.kinds, key=lambda k: len(k[1]))[0][1]
            plans = [x for x in plans if x[4] * (mh + GY) - GY <= limit[self.name]]
        square = lambda x: max(x[6] / (self.h - x[5]), (self.h - x[5]) / x[6])
        _, _, rows, k, hy, high, self.middle = min([x for x in plans if x[0] <= self.h + 3], key=square, default=min(plans))
        self.mac = []
        lo, hi = EDGE + 4, self.h - EDGE - 4
        spare = max(0, self.h - high - limit.get(self.name, 1e9))
        hi -= spare
        self.empty = (EDGE - 1.4, up(hi + GY, SY), self.w - EDGE + 1.4, self.h - EDGE + 1.4) if spare else None
        left = lambda i, mw: up(EDGE + 4 + i * (mw + GX), SX)
        right = lambda i, mw: math.floor((self.w - EDGE - 4 - mw - i * (mw + GX)) / SX) * SX
        for n, (mw, mh, names) in enumerate(rows):
            top = n % 2 == 1
            y = up(hi - mh - SY if top else lo, SY)
            half = (len(names) + 1) // 2          # from both sides, the rest of the row is in the centre
            for i, m in enumerate(names):
                self.mac.append((m, left(i, mw) if i < half else right(len(names) - 1 - i, mw), y, 'MX' if top else 'R0', mw, mh))
            if top:
                hi = y - GY
            else:
                lo = y + mh + GY
        if k:
            (mw, mh), names = max(self.kinds, key=lambda k: len(k[1]))
            names = names[len(names) - min(k * hy, len(names)):]
            spots = []
            for j in range(hy):
                low = j < (hy + 1) // 2           # from below and from above
                y = up(lo + j * (mh + GY), SY) if low else up(hi - mh - SY - (hy - 1 - j) * (mh + GY), SY)
                for i in range(k):
                    x = {'left': left(i, mw), 'right': right(i, mw)}.get(beside.get(self.name),
                                                                       left(i // 2, mw) if i % 2 == 0 else right(i // 2, mw))
                    spots.append((x, y, 'R0' if low else 'MX'))
            # the first ones far from the centre
            spots.sort(key=lambda t: -abs(t[0] + mw / 2 - self.w / 2))
            self.mac += [(m, *t, mw, mh) for m, t in zip(names, spots[len(spots) - len(names):])]
        for x, y in swap[self.name]:
            i, j = [[m[0].startswith(n) for m in self.mac].index(True) for n in (x, y)]
            self.mac[i], self.mac[j] = (self.mac[j][0], *self.mac[i][1:]), (self.mac[i][0], *self.mac[j][1:])
        for i, (m, x, y, _, mw, mh) in enumerate(self.mac):
            for n, X, Y, _, MW, MH in self.mac[:i]:
                if x < X + MW and X < x + mw and y < Y + MH and Y < y + mh:
                    sys.exit(f'{self.name}: the SRAMs {n} and {m} overlap')
        self.free = (lo, hi)


lines = [l for l in open(a.chip)] if os.path.exists(a.chip) else []
limit, beside, swap = {}, {}, collections.defaultdict(list)
for l in lines if not a.search else []:
    w = l.split()
    if w[:1] == ['middle']:
        limit[w[1]] = float(w[2])
    if w[:1] == ['beside']:
        beside[w[1]] = w[2]
    if w[:1] == ['swap']:
        swap[w[1]].append(w[2:4])
blk = {d: Block(d) for d in sorted(open(a.dir + '/list.txt').read().split())}

# ---- wires between the blocks ------------------------------------------------------------------------
drv, use = {}, collections.defaultdict(list)
for n, b in blk.items():
    for p, d, *to in b.ports:
        if p == 'clk':
            continue
        if d == 'output':
            drv[p] = n
        else:
            use[p].append(n)
pairs = collections.Counter()
for p, u in use.items():
    if p in drv:
        for x in u:
            pairs[tuple(sorted((drv[p], x)))] += 1


# ---- slicing trees -----------------------------------------------------------------------------------
def solve(expr, final=False):
    """Best chip for a postfix expression: (area, w, h, positions {block: (x, y, w, h)})."""
    st = []
    for t in expr:
        if t in blk:
            st.append(([(w, h, None) for w, h in blk[t].shapes], t))
            continue
        (r, rn), (l, ln) = st.pop(), st.pop()
        c = []
        if t == '|':
            for h in sorted({x[1] for x in l} | {x[1] for x in r}):
                x = next((x for x in l if x[1] <= h + 1e-6), None)
                y = next((x for x in r if x[1] <= h + 1e-6), None)
                if x and y:
                    c.append((x[0] + y[0], max(x[1], y[1]), (x, y)))
        else:
            for w in sorted({x[0] for x in l} | {x[0] for x in r}):
                x = next((x for x in reversed(l) if x[0] <= w + 1e-6), None)
                y = next((x for x in reversed(r) if x[0] <= w + 1e-6), None)
                if x and y:
                    c.append((max(x[0], y[0]), x[1] + y[1], (x, y)))
        if not c:
            return None
        c.sort()
        out = []
        for x in c:
            if not out or x[1] < out[-1][1] - 1:
                out.append(x)
        st.append((out[::max(1, len(out) // 40)], (t, ln, rn)))
    curve, tree = st[0]
    w, h, k = min(curve, key=lambda x: x[0] * x[1] * (1 + 0.4 * max(0, max(x[0] / x[1], x[1] / x[0]) - 1.15)))
    pos = {}

    def put(node, s, x, y, W, H):
        # the room that is left goes to the parts in proportion
        if isinstance(node, str):
            pos[node] = (x, y, W - CH, H - CH)
            return
        t, l, r = node
        p, q = s[2]
        if t == '|':
            wl = p[0] + (W - p[0] - q[0]) * p[0] / (p[0] + q[0])
            put(l, p, x, y, wl, H)
            put(r, q, x + wl, y, W - wl, H)
        else:
            hl = p[1] + (H - p[1] - q[1]) * p[1] / (p[1] + q[1])
            put(l, p, x, y, W, hl)
            put(r, q, x, y + hl, W, H - hl)

    put(tree, (w, h, k), CH, CH, w, h)
    return w * h, w + CH, h + CH, pos


def cost(expr):
    s = solve(expr)
    if not s:
        return 1e9
    ar, w, h, pos = s
    wl = full = 0.0
    for (p, q), n in pairs.items():
        x, y = pos[p], pos[q]
        gx = max(0, x[0] - y[0] - y[2], y[0] - x[0] - x[2])
        gy = max(0, x[1] - y[1] - y[3], y[1] - x[1] - x[3])
        cx, cy = abs(x[0] + x[2] / 2 - y[0] - y[2] / 2), abs(x[1] + x[3] / 2 - y[1] - y[3] / 2)
        far = gx + gy + 0.25 * min(cx, cy)
        wl += n * far * (1 + far / 1500)          # a long wire costs time as well
        # the ports of a pair have to fit on the sides that face each other
        side = max(min(x[0] + x[2], y[0] + y[2]) - max(x[0], y[0]), min(x[1] + x[3], y[1] + y[3]) - max(x[1], y[1]), 200)
        full += max(0, n * PITCH / 2 / side - 0.7)
    return ar / 1e6 + full + wl / 1e6 * 0.5 + 3 * max(0, max(w / h, h / w) - 1.2)


def ok(e):
    n = 0
    for i, t in enumerate(e):
        n += 1 if t in blk else -1
        if n < 1:
            return False
    return True


keep = [l for l in lines if l.startswith(('#', 'border', 'middle', 'beside', 'swap', 'later'))]
expr = [t for l in lines if l not in keep for t in l.split()]
if sorted(t for t in expr if t in blk) != sorted(blk) or not ok(expr):
    if not a.search:
        sys.exit(f'{a.chip} does not hold every block once: {sorted(blk)}')
    names = list(blk)
    expr = names[:1] + [t for i, n in enumerate(names[1:]) for t in (n, '|-'[i % 2])]
if a.search:
    rnd = random.Random(a.seed)
    cur, cc = expr, cost(expr)
    best, bc = cur, cc
    for k in range(a.search):
        T = a.heat * (1 - k / a.search) ** 2 + 0.01
        e = cur[:]
        m = rnd.random()
        if m < 0.4:      # exchange two blocks
            i, j = rnd.sample([i for i, t in enumerate(e) if t in blk], 2)
            e[i], e[j] = e[j], e[i]
        elif m < 0.65:   # turn a cut
            i = rnd.choice([i for i, t in enumerate(e) if t not in blk])
            e[i] = '-' if e[i] == '|' else '|'
        else:            # move a token
            i = rnd.randrange(len(e) - 1)
            e[i], e[i + 1] = e[i + 1], e[i]
            if not ok(e):
                continue
        c = cost(e)
        if c < cc or rnd.random() < math.exp((cc - c) / T):
            cur, cc = e, c
            if c < bc:
                best, bc = e, c
    expr = best
    keep = [l for l in keep if l[0] == '#']       # the others belong to one arrangement
    open(a.chip, 'w').write(''.join(keep) + ' '.join(expr) + '\n')
    print(f'cost {bc:.2f}: {" ".join(expr)}')

s = solve(expr)
if not s:
    sys.exit('no sizes fit this arrangement')
_, W, H, pos = s
for _, l, r, um in [l.split() for l in keep if l.startswith('border')]:
    (x, y, w, h), (X, Y, V, G), um = pos[l], pos[r], float(um)
    if abs(X - x - w - CH) > 1 or abs(Y - y) > 1:
        sys.exit(f'border: {r} is not the right neighbour of {l}')
    pos[l], pos[r] = (x, y, w + um, h), (X + um, Y, V - um, G)
die = (up(W, SX * 20), up(H, SY * 2))
for n, b in blk.items():
    x, y, w, h = pos[n]
    b.x, b.y = up(x, SX * 20), up(y, SY * 2)
    b.place(math.floor(w / (SX * 20)) * SX * 20, math.floor(h / (SY * 2)) * SY * 2)


# ---- ports -------------------------------------------------------------------------------------------
def natural(p):
    return [int(t) if t.isdigit() else t for t in re.split(r'(\d+)', p)]


def dist(p, q):
    return max(0, p.x - q.x - q.w, q.x - p.x - p.w) + max(0, p.y - q.y - q.h, q.y - p.y - p.h)


where = {}      # (block, port) -> x, y on the chip
for n, b in blk.items():
    group = collections.defaultdict(list)
    for p, d, *to in b.ports:
        if p == 'clk':
            continue
        o = [x for x in (use[p] if d == 'output' else [drv.get(p)]) if x and x != n]
        group[min(o, key=lambda x: dist(b, blk[x])) if o else 'pad'].append(p)
    side = {'left': [], 'right': [], 'top': [], 'bottom': []}
    for o, ps in group.items():
        ps.sort(key=natural)
        if o == 'pad':        # ports of the chip: towards the closest edge
            e = {'left': b.x, 'bottom': b.y, 'right': die[0] - b.x - b.w, 'top': die[1] - b.y - b.h}
            s = min(e, key=e.get)
            side[s].append(((b.h if s in ('left', 'right') else b.w) / 2, ps))
            continue
        q = blk[o]
        gx, gy = max(q.x - b.x - b.w, b.x - q.x - q.w), max(q.y - b.y - b.h, b.y - q.y - q.h)
        if gx > gy:
            s = 'right' if q.x > b.x else 'left'
            lo, hi = max(b.y, q.y), min(b.y + b.h, q.y + q.h)
            c = (lo + hi) / 2 - b.y
            c = min(max(c, 0), b.h)
        else:
            s = 'top' if q.y > b.y else 'bottom'
            lo, hi = max(b.x, q.x), min(b.x + b.w, q.x + q.w)
            c = (lo + hi) / 2 - b.x
            c = min(max(c, 0), b.w)
        side[s].append((c, ps))
    side['top'].append((b.w / 2, ['clk']))
    cmd = []
    info = []
    for s, gs in side.items():
        L = b.h if s in ('left', 'right') else b.w
        gs.sort(key=lambda g: g[0])
        cnt = sum(len(ps) for _, ps in gs)
        step = min(PITCH / 2, (L - 40) / max(cnt, 1))
        if step < 0.14:
            sys.exit(f'{n}: {cnt} ports do not fit on the {s} side of {L:.0f} um')
        info.append(f'{s} {cnt / ((L - 40) / PITCH * 2) * 100:.0f} %')
        # groups around their centres, pushed apart where they overlap
        clumps = []
        for c, ps in gs:
            clumps.append([c - len(ps) * step / 2, len(ps) * step, [ps]])
            while True:
                x = clumps[-1]
                x[0] = min(max(x[0], 20), L - 20 - x[1])
                if len(clumps) < 2 or clumps[-2][0] + clumps[-2][1] <= x[0]:
                    break
                y = clumps.pop(-2)
                x[0] = (y[0] * y[1] + (x[0] - y[1]) * x[1]) / (x[1] + y[1])
                x[1] += y[1]
                x[2] = y[2] + x[2]
        for x0, _, ls in clumps:
            for k, p in enumerate(p for ps in ls for p in ps):
                c = x0 + k * step
                lay = {'left': ('metal3', 'metal5'), 'top': ('metal4', 'metal6')}[{'right': 'left', 'bottom': 'top'}.get(s, s)][k % 2]
                px, py = {'left': (0, c), 'right': (b.w, c), 'bottom': (c, 0), 'top': (c, b.h)}[s]
                where[n, p] = (b.x + px, b.y + py)
                cmd.append(f'  place_pin -pin_name {{{p}}} -layer {lay} -location {{{px:.3f} {py:.3f}}} -force_to_die_boundary\n')
    ma = sum(m[4] * m[5] for m in b.mac)
    fill = b.i['cell_area'] / (b.w * b.h - ma)
    with open(f'{a.dir}/{n}/fp.tcl', 'w') as f:
        f.write(f'set die {{0 0 {b.w:.2f} {b.h:.2f}}}\nset core {{{EDGE - 1.4:.2f} {EDGE - 1.4:.2f} {b.w - EDGE + 1.4:.2f} {b.h - EDGE + 1.4:.2f}}}\n')
        # room for buffers, and for the placer to pull connected cells together
        f.write(f'set density {0.68 if b.mac else min(max(fill + 0.13, 0.55), 0.76):.2f}\n')
        f.write('set macros {\n' + ''.join(f'  {{{m} {x:.2f} {y0:.2f} {o}}}\n' for m, x, y0, o, *_ in b.mac) + '}\n')
        if b.empty:
            f.write('set keepout {' + ' '.join(f'{v:.2f}' for v in b.empty) + '}   ;# no cells: far from the others\n')
        f.write('proc place_ports {} {\n' + ''.join(cmd) + '}\n')
    print(f'{n:4s} {b.w:5.0f} x {b.h:5.0f} um at {b.x:5.0f},{b.y:5.0f}; {len(b.mac):2d} SRAMs; cells fill '
          f'{fill * 100:3.0f} % of the rest; middle {b.middle:5.0f} x {b.free[1] - b.free[0]:5.0f} um; ports ' + ' '.join(info))

os.makedirs(a.dir + '/top', exist_ok=True)
with open(a.dir + '/top/fp.tcl', 'w') as f:
    f.write(f'set die {{0 0 {die[0]:.2f} {die[1]:.2f}}}\nset core {{11.2 11.2 {die[0] - 11.2:.2f} {die[1] - 11.2:.2f}}}\nset macros {{\n')
    f.writelines(f'  {{vg_top_{n} {b.x:.2f} {b.y:.2f} R0}}\n' for n, b in blk.items())
    f.write('}\n')
tot, far, cnt = 0.0, 0.0, 0
with open(a.dir + '/top/wires.txt', 'w') as f:
    for p in sorted(drv, key=natural):
        x = where[drv[p], p]
        ds = [(u, abs(x[0] - where[u, p][0]) + abs(x[1] - where[u, p][1])) for u in use[p] if u != drv[p]]
        f.write(f'{p} {drv[p]} ' + ' '.join(f'{u}:{d:.0f}' for u, d in ds) + '\n')
        for _, d in ds:
            tot, far, cnt = tot + d, max(far, d), cnt + 1
print(f'chip {die[0]:.0f} x {die[1]:.0f} um = {die[0] * die[1] / 1e6:.2f} mm2; {cnt} wires between blocks, {tot / cnt:.0f} um on average, longest {far:.0f} um')
if a.image:
    with open(a.image, 'w') as f:
        f.write(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {die[0]:.0f} {die[1]:.0f}"><rect width="100%" height="100%" fill="#fff"/>\n')
        for n, b in blk.items():
            Y = lambda y, h: die[1] - y - h
            f.write(f'<rect x="{b.x:.0f}" y="{Y(b.y, b.h):.0f}" width="{b.w:.0f}" height="{b.h:.0f}" fill="#dde8f5" stroke="#246" stroke-width="8"/>\n')
            for m, x, y, o, w, h in b.mac:
                f.write(f'<rect x="{b.x + x:.0f}" y="{Y(b.y + y, h):.0f}" width="{w:.0f}" height="{h:.0f}" fill="#f2c879" stroke="#963" stroke-width="3"/>\n')
            f.write(f'<text x="{b.x + b.w / 2:.0f}" y="{Y(b.y, b.h) + b.h / 2:.0f}" font-size="150" text-anchor="middle" fill="#124">{n}</text>\n')
        f.write('</svg>\n')

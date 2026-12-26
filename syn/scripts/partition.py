#!/usr/bin/env python3
"""Split the netlist of synth.py into blocks for place and route.  Runs inside the vg-pnr image.

The chip has too many cells to be placed as a whole on an ordinary computer.  blocks.txt says which
units go into which block.  Some modules (--open) are flattened; their gates follow the wires: each
goes to the block it has most connections with.  A big block becomes several (rop: rop1, rop2, ..):
this script runs again for it, opens the modules in it (--open2), and the partitioner of OpenROAD cuts
it where the fewest wires cross.  Wires with little slack count many times, so that slow paths stay
in one part (model.tcl and budget.py estimate the timing without wires).

results, for every block B:
  OUT/B/net.v        netlist, module B
  OUT/B/info.json    cell area, SRAM macros, wires to the other blocks
  OUT/B/static.txt   configuration flip-flops in the block (see vg_top.sdc)
  OUT/B/quiet.txt    inputs that depend only on such flip-flops in other blocks
  OUT/B/ports.txt    port, direction, the blocks at the other end
and OUT/top/net.v    the chip with the blocks as cells
"""
import argparse, collections, ctypes, gc, json, os, re, shutil, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument('--netlist', required=True)
ap.add_argument('--static', required=True, help='static.txt of synth.py')
ap.add_argument('--blocks', default=HERE + '/blocks.txt')
ap.add_argument('--macros', nargs='*', default=[], help='LEF files of the SRAM macros')
ap.add_argument('--open', nargs='*', default=['vg_core', 'vg_shade', 'vg_tex', 'vg_regs', 'vg_ctx', 'vg_copy'],
                help='modules to flatten; variants (vg_xy_1) count as well')
ap.add_argument('--open2', nargs='*', default=['vg_ewa_setup', 'vg_grad', 'vg_ramp', 'vg_rop', 'vg_raster', 'vg_fe'],
                help='the same for the big blocks')
ap.add_argument('--parts', type=int, default=1, help='the netlist is one block, to be cut into this many')
ap.add_argument('--fill', type=float, default=0.6, help='with --parts: utilisation')
ap.add_argument('--quiet', help='with --parts: quiet.txt of the block')
ap.add_argument('--early', help='with --parts: early.tcl of the block, from budget.py')
ap.add_argument('--top', default='vg_top')
ap.add_argument('--jobs', type=int, default=2, help='timing models at a time; one needs up to 3 GB')
ap.add_argument('--out', required=True)
a = ap.parse_args()
LIB = os.environ['PDK'] + '/lib/NangateOpenCellLibrary_typical.lib'
os.makedirs(a.out, exist_ok=True)
clean = lambda n: re.sub(r'\W', '_', n.strip().lstrip('\\'))

# ---- modules of the netlist, as text ----------------------------------------------------------------
mods, cur = collections.OrderedDict(), None
with open(a.netlist) as f:
    for line in f:
        if line.startswith('module '):
            cur = []
            mods[re.match(r'module (\S+?) ?\(', line)[1]] = cur
        if cur is not None:
            cur.append(line)
        if line.startswith('endmodule'):
            cur = None
INST = re.compile(r'  ([A-Za-z]\w*) (\\\S+ |\w+) *\($')
kids = {m: [x.groups() for x in map(INST.match, t) if x and x[1] != 'module'] for m, t in mods.items()}
area = {m[1]: float(m[2]) for m in re.finditer(r'\n\s*cell \((\w+)\) \{.*?\n\s*area\s*:\s*([\d.]+)', open(LIB).read(), re.S)}
size = {}
for l in a.macros:
    t = open(l).read()
    m = re.search(r'MACRO (\S+).*?SIZE\s+([\d.]+)\s+BY\s+([\d.]+)', t, re.S)
    size[m[1]] = (float(m[2]), float(m[3]))


def walk(m, path=''):
    """All cells below a module: (path, type)."""
    for t, n in kids[m]:
        if t in mods:
            yield from walk(t, path + clean(n) + '/')
        else:
            yield path + clean(n), t


# ---- flatten the open modules, the others are empty shells --------------------------------------------
opened = [a.top] + [m for m in mods if re.sub(r'_\d+$', '', m) in a.open]
with open(a.out + '/open.v', 'w') as f:
    done = set()
    for m in opened:
        f.writelines(mods[m])
        for t, _ in kids[m]:
            if t in mods and t not in opened and t not in done:
                done.add(t)
                end = next(i for i, l in enumerate(mods[t]) if l.rstrip().endswith(');')) + 1
                head = mods[t][:end] + [l for l in mods[t][end:] if re.match(r'  (input|output|inout) ', l)]
                f.write('(* blackbox *)\n' + ''.join(head) + 'endmodule\n')


def yosys(name, script):
    open(f'{a.out}/{name}.ys', 'w').write(script)
    with open(f'{a.out}/{name}.log', 'w') as log:
        if subprocess.run(['yosys', '-s', f'{a.out}/{name}.ys'], stdout=log, stderr=log).returncode:
            sys.exit(f'yosys failed, see {a.out}/{name}.log')


# Synthesis builds chains of buffers, which would lead a signal through one block after the other.  They
# go: pnr.tcl builds new ones.  A buffer in front of an output stays, so that every port has its own net.
open(a.out + '/buffers.v', 'w').write(''.join(f'module {m}(input A, output Z); assign Z = A; endmodule\n'
                                             for m in area if m.startswith(('BUF_X', 'CLKBUF_X'))))
yosys('flat', f'''read_liberty -lib -ignore_miss_func {LIB}
read_verilog {a.out}/open.v
hierarchy -top {a.top}
flatten
splitnets -ports {a.top}
opt_clean -purge
select -set last o:* %ci1 t:BUF_X* t:CLKBUF_X* %u %i
techmap -map {a.out}/buffers.v t:BUF_X* t:CLKBUF_X* %u @last %d
opt_clean -purge
select -clear
write_json -selected {a.out}/all.json
write_rtlil {a.out}/flat.il
''')
top = json.load(open(a.out + '/all.json'))['modules'][a.top]

# ---- which cell goes where ------------------------------------------------------------------------------
rules, near, hub, util, parts = [], [], [], collections.OrderedDict(), {}
for l in open(a.blocks) if a.parts == 1 else [f'{a.top} {a.fill}/{a.parts} .*']:
    l = l.split('#')[0].split()
    if l and l[0] in ('glue', 'hub'):
        (near if l[0] == 'glue' else hub).append((re.compile(l[1]), set(l[2:])))
    elif l:
        u, _, k = l[1].partition('/')
        util[l[0]], parts[l[0]] = float(u), int(k or 1)
        rules += [(l[0], re.compile(e)) for e in l[2:]]
where, glue, may = {}, [], {}
for n, c in top['cells'].items():
    if c['type'] in mods:
        b = [b for b, e in rules if e.fullmatch(clean(n))]
        if not b:
            sys.exit(f'{clean(n)} ({c["type"]}) is in no block')
        where[n] = b[0]
    else:
        glue.append(n)
        may[n] = next((v for e, v in near if e.fullmatch(clean(n))), set(util))
nets = collections.defaultdict(list)
for n, c in top['cells'].items():
    for p, bits in c['connections'].items():
        for b in bits:
            if isinstance(b, int):
                nets[b].append(n)
all_nets = nets
nets = {b: v for b, v in nets.items() if len(v) <= 64}   # no clock and reset
of = collections.defaultdict(list)
for b, v in nets.items():
    for n in v:
        of[n].append(b)
# A configuration flip-flop goes to its users, together with the gates that only serve its input, so
# that only write data and enables cross the chip.
static = {clean(s.replace('\\', '')) for s in open(a.static).read().split()}   # sta wants \[0\]
isout = lambda c, p: top['cells'][c]['port_directions'].get(p) == 'output'
driver = {}
for n in glue:
    for p, bits in top['cells'][n]['connections'].items():
        if isout(n, p):
            driver.update({b: n for b in bits if isinstance(b, int)})
group = {}      # flip-flop -> it and the gates of its input
for n in glue:
    if clean(n) in static and top['cells'][n]['type'].startswith('DFF'):
        g, todo = {n}, [n]
        while todo:
            c = todo.pop()
            for p, bits in top['cells'][c]['connections'].items():
                d = driver.get(bits[0]) if bits and isinstance(bits[0], int) and not isout(c, p) else None
                if d and d not in g and not top['cells'][d]['type'].startswith(('DFF', 'DL', 'SDFF')) and \
                        all(set(nets.get(b, [None])) <= g | {d} for b in of[d] if driver.get(b) == d):
                    g.add(d)
                    todo.append(d)
        group[n] = g
grouped = set().union(*group.values()) if group else set()
isff = lambda n: top['cells'][n]['type'].startswith(('DFF', 'SDFF', 'DL', 'CLKGATE'))
word = lambda n: re.sub(r'_\d+_?$', '', clean(n))
ends = {}       # gate -> the register words and units it leads to, None for more than MANY
MANY = 10
def leads(n):
    """The words behind gate n; with a stack of its own, the logic is deeper than Python's."""
    todo = [n]
    while todo:
        c = todo[-1]
        if c in ends:
            todo.pop()
            continue
        nxt = {o for p, bits in top['cells'][c]['connections'].items() if isout(c, p)
               for b in bits for o in all_nets.get(b, ()) if o != c}
        gates = [o for o in nxt if top['cells'][o]['type'] not in mods and not isff(o)]
        miss = [o for o in gates if o not in ends]
        if miss:
            todo += miss
            continue
        todo.pop()
        e = {word(o) if top['cells'][o]['type'] not in mods else o for o in nxt if o not in ends or isff(o)}
        for o in gates:
            e = None if e is None or ends[o] is None else e | ends[o]
        ends[c] = None if e is None or len(e) > MANY else frozenset(e)
    return ends[n]


# A gate that serves many registers, such as an address decoder, stays with the others of its kind.
# The last buffers of synthesis go with their loads.
for n in glue:
    if n not in grouped and not top['cells'][n]['type'].startswith(('BUF', 'CLKBUF', 'INV')) and not isff(n):
        h = next((v for e, v in hub if e.fullmatch(clean(n))), None)
        if h and leads(n) is None:
            may[n] = h
# Other gates move as cones: a gate that only feeds one other gate goes with it.  Alone, neither half
# of a multiplexer would ever leave its block.
root = {n: n for n in glue}
gate = set(glue) - grouped
for b, d in driver.items():
    v = nets.get(b, ())
    if d in gate and len(v) == 2 and len([x for p, x in top['cells'][d]['connections'].items() if isout(d, p) and x]) == 1:
        o = v[0] if v[1] == d else v[1]
        if o != d and o in gate and may[o] == may[d] and not top['cells'][d]['type'].startswith(('DFF', 'DL', 'SDFF')):
            root[d] = o


def top_of(n):
    path = []
    while root[n] != n and len(path) < 200:
        path.append(n)
        n = root[n]
    for x in path:
        root[x] = n
    return n


cone = collections.defaultdict(list)
for n in glue:
    if n not in grouped:
        cone[top_of(n)].append(n)
# nets that leave a cone
edge = {}
for n, g in cone.items():
    s = set(g)
    edge[n] = (s, [b for b in {b for c in g for b in of[c]} if not set(nets[b]) <= s])
for turn in range(30):
    moved = 0
    for n, g in group.items():
        w = collections.Counter(where[o] for p, bits in top['cells'][n]['connections'].items() if isout(n, p)
                                for b in bits for o in nets.get(b, []) if o not in g and where.get(o) in may[n])
        if w:
            best = max(w, key=lambda k: (w[k], k == where.get(n), k))
            if where.get(n) != best:
                moved += 1
                where.update({c: best for c in g})
    for n, (g, bs) in edge.items():
        w = collections.Counter()
        for b in bs:
            others = [o for o in nets[b] if o not in g]
            for o in others:
                if where.get(o) in may[n]:
                    w[where[o]] += 1 / len(others)
        if w:
            best = max(w, key=lambda k: (w[k], k == where.get(n), k))
            if where.get(n) != best and (n not in where or w[best] > w[where[n]] + 1e-6):
                where.update({c: best for c in g})
                moved += 1
    if not moved:
        break
for n in glue:
    where.setdefault(n, min(may[n]))
# An adder must not lie in two blocks: its carry would cross the chip with every bit.  So a register
# word and the gates that serve only this word go to one block together.
free = [n for n in glue if n not in grouped]
bundle = collections.defaultdict(list)
for n in free:
    e = frozenset([word(n)]) if isff(n) else leads(n)
    if e:
        bundle[e].append(n)
moved = 0
for turn in range(4):
    for e, g in sorted(bundle.items(), key=lambda x: -len(x[1])):
        ok = set.intersection(*(may[n] for n in g))
        s, w = set(g), collections.Counter()
        for b in {b for n in g for b in of[n]}:
            o = [x for x in nets[b] if x not in s]
            for x in o:
                w[where[x]] += 1 / len(o)
        if not ok or not w:
            continue
        old = collections.Counter(where[n] for n in g).most_common(1)[0][0]
        best = max(ok, key=lambda k: (w[k], k == old, k))
        moved += sum(where[n] != best for n in g)
        where.update({n: best for n in g})
print(f'{len(bundle)} register words with their gates, {moved} moves')

# ---- big blocks become several ----------------------------------------------------------------------------
# Nodes: units, register words with the gates that serve only them, other gates.  A wire between two blocks
# costs about 0.2 ns with its buffers.
PRICE = ((0.35, 3000), (0.5, 300), (0.7, 20), (0.9, 3))     # slack in ns below this: cost of a cut
sys.setrecursionlimit(10000)
ncell = {}
def count(m):
    if m not in ncell:
        ncell[m] = sum(count(t) if t in mods else 1 for t, _ in kids[m])
    return ncell[m]


for blk, k in parts.items() if a.parts > 1 else ():
    node, name, weight = {}, [], []
    lead = {n: (blk, e) for e, g in bundle.items() for n in g if where[n] == blk}
    lead.update({n: (blk, ff) for ff, g in group.items() for n in g if where[n] == blk})
    index = {}
    for n, b in where.items():
        if b != blk:
            continue
        i = index.setdefault(lead.get(n, n), len(index))
        if i == len(weight):
            weight.append(0)
        node[n] = i
        t = top['cells'][n]['type']
        weight[i] += count(t) if t in mods else 1
    # Every wire costs 1 where it is cut.  In addition a gate is tied to each of its loads by the slack there:
    # one enable can have hundreds of loads that can wait and one that cannot.
    f = f'{a.out}/{blk}.hgr'
    leaf = lambda n: top['cells'][n]['type'] not in mods and not top['cells'][n]['type'].startswith(('BUF', 'CLKBUF'))
    pin = lambda n, b: next(f'{n.replace(".", "/")}/{p}' for p, bits in top['cells'][n]['connections'].items() if b in bits)
    edges, across, ask, pins = collections.Counter(), {}, [], {}
    for b, v in all_nets.items():
        d = driver.get(b) or next((n for n in v if top['cells'][n]['type'] in mods and
                                   any(b in bits and isout(n, p) for p, bits in top['cells'][n]['connections'].items())), None)
        e = frozenset(node[n] for n in v if n in node)
        if len(e) < 2 or d is None:
            continue
        if b in nets:
            across[b] = e
            edges[e] += 1
        for n in {d, *v}:
            if (n == d or node[n] != node[d]) and leaf(n):
                pins[b, n] = len(pins)
                ask.append(pin(n, b))
    with open(f + '.pins', 'w') as o:
        o.writelines(f'{i} {p}\n' for i, p in enumerate(ask))
    used = {t for m in mods for t, _ in kids[m]}
    mac = [m[:-4] for m in a.macros if os.path.basename(m)[:-4] in used]
    env = dict(os.environ, TOP=blk, NETLIST=a.netlist, OUT=a.out, MACROS=' '.join(mac), STATIC_CELLS=a.static, EARLY=a.early, SLACKS=f + '.pins')
    with open(f'{a.out}/slack.log', 'w') as log:
        if subprocess.run(['openroad', '-exit', '-no_splash', HERE + '/model.tcl'], env=env, stdout=log, stderr=log).returncode:
            sys.exit(f'no timing, see {a.out}/slack.log')
    slack = {int(l.split()[0]): float(l.split()[1]) for l in open(f + '.pins.out')}
    tie = {}            # driver, load -> least slack
    for b, v in all_nets.items():
        d = driver.get(b) or next((n for n in v if top['cells'][n]['type'] in mods and
                                   any(b in bits and isout(n, p) for p, bits in top['cells'][n]['connections'].items())), None)
        if d is None or d not in node:
            continue
        own = slack.get(pins.get((b, d)), None)
        if own is None:     # from a unit or a buffer: the worst of the loads
            own = min((slack[pins[b, n]] for n in v if pins.get((b, n)) in slack), default=9)
        for n in v:
            if n in node and node[n] != node[d]:
                k_ = node[d], node[n]
                tie[k_] = min(tie.get(k_, 9), slack.get(pins.get((b, n)), own))
    for e, s_ in tie.items():
        c = next((c for s, c in PRICE if s_ < s), 0)
        if c:
            edges[frozenset(e)] += c
    with open(f, 'w') as o:
        o.write(f'{len(edges)} {len(weight)} 11\n')
        o.writelines(f'{w} ' + ' '.join(str(i + 1) for i in sorted(e)) + '\n' for e, w in edges.items())
        o.writelines(f'{w}\n' for w in weight)
    # balance: per cent of the whole, on top of 100 / k; threshold 0: this OpenROAD has no exact solver and would crash
    best = None
    for seed in (1, 2, 3):
        open(f + '.tcl', 'w').write(f'triton_part_hypergraph -hypergraph_file {f} -num_parts {k} -balance_constraint {12 / k:.2f} '
                                    f'-seed {seed} -num_vertices_threshold_ilp 0\nexit\n')
        with open(f + '.log', 'w') as log:
            if subprocess.run(['openroad', '-exit', '-no_splash', f + '.tcl'], stdout=log, stderr=log).returncode:
                sys.exit(f'the partitioner failed, see {f}.log')
        side = [int(l) for l in open(f'{f}.part.{k}').read().split()]
        cut = sum(w for e, w in edges.items() if len({side[i] for i in e}) > 1)
        if best is None or cut < best[0]:
            best = cut, side
    cut, side = best
    tight = [s_ for (x, y), s_ in tie.items() if side[x] != side[y]]
    lost = sum(len({side[i] for i in e}) > 1 for e in across.values())
    size_ = collections.Counter()
    for i, w in zip(side, weight):
        size_[i] += w
    print(f'{blk}: {len(weight)} nodes, {len(across)} wires, {lost} wires cut; ties cut with slack < 0.35: {sum(s < 0.35 for s in tight)}, < 0.5: '
          f'{sum(s < 0.5 for s in tight)}, < 0.7: {sum(s < 0.7 for s in tight)}; cells', *(size_[i] for i in range(k)), flush=True)
    for n, i in node.items():
        where[n] = f'{blk}{side[i] + 1}'
if a.parts > 1:
    util = collections.OrderedDict((f'{a.top}{i + 1}', a.fill) for i in range(a.parts))

# ---- cut -------------------------------------------------------------------------------------------------
with open(a.out + '/flat.il') as f, open(a.out + '/cut.il', 'w') as o:
    for line in f:
        if line.startswith('  cell '):
            o.write(f'  attribute \\submod "{where[line.split()[2].lstrip(chr(92))]}"\n')
        o.write(line)
yosys('cut', f'''read_rtlil {a.out}/cut.il
submod
write_verilog -noattr -noexpr -nohex -nodec -simple-lhs {a.out}/cut.v
''')
cut, cur = {}, None
for line in open(a.out + '/cut.v'):
    if line.startswith('module '):
        cur = cut.setdefault(re.match(r'module (\S+?) ?\(', line)[1], [])
    if cur is not None:
        cur.append(line)
    if line.startswith('endmodule'):
        cur = None
ESC = re.compile(r'\\(\S+) ')
text = lambda ls: ESC.sub(lambda m: re.sub(r'\W', '_', m[1]) + ' ', ''.join(ls))
short = lambda t: t[len(a.top) + 1:]
def ports_of(m):
    bus = re.findall(r'^  (?:input|output) +\[.*?;', m, re.M)
    if bus and a.parts > 1:
        sys.exit(f'a bus as a port, only single wires can be followed: {bus[0]}')
    return [(clean(p), d) for d, p in re.findall(r'^  (input|output) +(\\\S+|\w+) *;', m, re.M)]


port = {b: ports_of(''.join(cut[f'{a.top}_{b}'])) for b in util}
quiet = set()   # wires between blocks that depend on configuration flip-flops only
calm = set()    # the same for the gates between the units, by number of the net
rest = [n for n in glue if not top['cells'][n]['type'].startswith(('DFF', 'SDFF', 'DL', 'CLKGATE'))]
for n in glue:
    if clean(n) in static:
        calm |= {b for p, bits in top['cells'][n]['connections'].items() if isout(n, p) for b in bits}
if a.quiet:
    seed = set(open(a.quiet).read().split())
    calm |= {b for p, x in top['ports'].items() if clean(p) in seed for b in x['bits']}
while True:
    now = [n for n in rest if all(isout(n, p) or not isinstance(b, int) or b in calm
                                  for p, bits in top['cells'][n]['connections'].items() for b in bits)]
    if not now:
        break
    calm |= {b for n in now for p, bits in top['cells'][n]['connections'].items() if isout(n, p) for b in bits}
    now = set(now)
    rest = [n for n in rest if n not in now]
for name, x in top['netnames'].items():
    for i, b in enumerate(x['bits']):
        if b in calm:
            quiet.add(clean(name if len(x['bits']) == 1 else f'{name}[{i + x.get("offset", 0)}]'))
FFQ = re.compile(r'  DFF\w* (\\\S+ |\w+) *\((.*?)\n  \);', re.S)
for b in util:
    for n, pins in FFQ.findall(''.join(cut[f'{a.top}_{b}'])):
        if clean(n) in static:
            quiet |= {clean(q) for q in re.findall(r'\.QN?\((.*?)\)', pins)}
for b in util:
    m = cut[f'{a.top}_{b}']
    d = f'{a.out}/{b}'
    os.makedirs(d, exist_ok=True)
    need, todo = [], [x[1] for x in map(INST.match, m) if x]
    while todo:
        t = todo.pop()
        if t in mods and t not in need:
            need.append(t)
            todo += [k for k, _ in kids[t]]
    body = text(m).replace(f'module {a.top}_{b}(', f'module {b}(', 1)
    open(d + '/net.v', 'w').write(body + ''.join(text(mods[t]) for t in need))
    cells, macros, n = 0.0, [], 0
    st = []
    for t, i in [x.groups() for x in map(INST.match, m) if x]:
        for path, k in (walk(t, clean(i) + '/') if t in mods else [(clean(i), t)]):
            if k in size:
                macros.append([path, k, *size[k]])
            else:
                cells += area[k]
                n += 1
                if clean(path) in static:
                    st.append(path)
    open(d + '/static.txt', 'w').write('\n'.join(st) + '\n')
    open(d + '/quiet.txt', 'w').write('\n'.join(p for p, dr in port[b] if dr == 'input' and p in quiet) + '\n')
    json.dump({'block': b, 'utilisation': util[b], 'cell_area': cells, 'cells': n, 'macros': macros, 'ports': len(port[b])},
              open(d + '/info.json', 'w'), indent=1)
os.makedirs(a.out + '/top', exist_ok=True)
t = text(cut[a.top])
for b in util:
    t = t.replace(f'  {a.top}_{b} ', f'  {b} ')
if a.parts > 1:
    open(a.out + '/top/net.v', 'w').write(t)
    sys.exit()
print('glue:', collections.Counter(where[n] for n in glue), flush=True)

# ---- who is at the other end of a port ---------------------------------------------------------------------
def connect(blocks):
    """Writes list.txt, ports.txt and the wires in info.json."""
    open(a.out + '/list.txt', 'w').write(' '.join(blocks) + '\n')
    port, drv, users = {}, {}, collections.defaultdict(set)
    for b in blocks:
        with open(f'{a.out}/{b}/net.v') as f:
            head = ''
            for line in f:
                if line.startswith('endmodule'):
                    break
                head += line if line.startswith(('  input', '  output')) else ''
        port[b] = ports_of(head)
        for p, d in port[b]:
            if d == 'output':
                if p in drv:
                    sys.exit(f'{p} is an output of {drv[p]} and of {b}')
                drv[p] = b
            else:
                users[p].add(b)
    for b in blocks:
        d = f'{a.out}/{b}'
        open(d + '/ports.txt', 'w').write('\n'.join(
            f'{p} {dr} ' + ' '.join(sorted(users[p] if dr == 'output' else {drv.get(p, 'pad')}) or ['pad']) for p, dr in port[b]) + '\n')
        wires = collections.Counter()
        for p, dr in port[b]:
            for o in (users[p] if dr == 'output' else {drv.get(p, 'pad')}):
                wires[o] += 1
            if dr == 'output' and not users[p]:
                wires['pad'] += 1
        i = json.load(open(d + '/info.json'))
        i['wires'] = wires
        json.dump(i, open(d + '/info.json', 'w'), indent=1)
        print(f"{b:5s} {i['cells']:8d} cells {i['cell_area']:9.0f} um2  {len(i['macros']):3d} macros  {len(port[b]):5d} ports  to " +
              ', '.join(f'{k} {v}' for k, v in wires.most_common(8)), flush=True)


# ---- the big blocks once more ------------------------------------------------------------------------------
if max(parts.values()) > 1:
    connect(list(parts))
    # The programs that follow need the memory; only the text t of the chip is still used here.
    del top, nets, all_nets, of, where, glue, may, driver, group, grouped, root, cone, edge, ends, free, bundle, \
        rest, calm, cut, mods, kids, body, need, todo, m
    gc.collect()
    ctypes.CDLL(None).malloc_trim(0)
    open(a.out + '/top/net.v', 'w').write(t)
    if subprocess.run([sys.executable, HERE + '/budget.py', a.out, '--early', '--jobs', str(a.jobs)]).returncode:
        sys.exit('no timing for the cuts')
CELL = re.compile(r'^  (\w+) (\w+) \(\n(.*?)\n  \);\n', re.S | re.M)
PIN = re.compile(r'\.(\w+) *\(([^()]*)\)')
for b, k in parts.items():
    if k == 1:
        continue
    d = f'{a.out}/{b}'
    if subprocess.run([sys.executable, __file__, '--netlist', d + '/net.v', '--static', d + '/static.txt', '--quiet', d + '/quiet.txt', '--early', d + '/early.tcl',
                       '--macros', *a.macros, '--open', *a.open2, '--top', b, '--parts', str(k), '--fill', str(util[b]),
                       '--out', d + '/sub']).returncode:
        sys.exit(f'{b} could not be cut')
    # its parts take its place on the chip: the wires between them move up, its ports are known by their nets
    inner = open(d + '/sub/top/net.v').read()
    inst = next(m for m in CELL.finditer(t) if m[1] == b)
    net = {p: e.strip() for p, e in PIN.findall(inst[3])}
    if len(net) != len(port[b]):
        sys.exit(f'{b}: {len(port[b])} ports, {len(net)} connections')
    if re.search(r'^  assign ', inner, re.M):
        sys.exit(f'{b}: a wire between the parts has two names: ' + re.search(r'^  assign .*', inner, re.M)[0])
    wires = [w for w in re.findall(r'^  wire (\w+) *;', inner, re.M) if w not in net]
    clash = [w for w in wires if re.search(rf'\b{w}\b', t)] if len(wires) < 50 else set(wires) & set(re.findall(r'\w+', t))
    if clash:
        sys.exit(f'{b}: wires that exist on the chip as well: {clash[:5]}')
    new = ''.join(f'  wire {w};\n' for w in wires)
    for m in CELL.finditer(inner):
        new += f'  {m[1]} {a.top}_{m[1]} (\n' + ',\n'.join(f'    .{p}({net.get(e.strip(), e.strip())})' for p, e in PIN.findall(m[3])) + '\n  );\n'
    t = t[:inst.start()] + new + t[inst.end():]
    for i in range(k):
        shutil.rmtree(f'{a.out}/{b}{i + 1}', ignore_errors=True)
        os.rename(f'{d}/sub/{b}{i + 1}', f'{a.out}/{b}{i + 1}')
    shutil.rmtree(d)
# the ports of the chip are buses again
bus = collections.defaultdict(list)
for d, p, i in re.findall(r'^  (input|output) (\w+?)_(\d+)_;', t, re.M):
    bus[p].append((int(i), d))
top_, rest_ = t.split(';\n', 1)
names = [p.strip() for p in top_.split('(', 1)[1].rstrip(' )\n').split(',')]
names = dict.fromkeys(re.sub(r'_\d+_$', '', n) if re.sub(r'_\d+_$', '', n) in bus else n for n in names)
rest_ = re.sub(r'^  (?:input|output|wire) (\w+?)_\d+_;\n', lambda m: '' if m[1] in bus else m[0], rest_, flags=re.M)
rest_ = re.sub(r'\b(\w+?)_(\d+)_(?!\w)', lambda m: f'{m[1]}[{m[2]}]' if m[1] in bus and int(m[2]) <= max(bus[m[1]])[0] else m[0], rest_)
rest_ = re.sub(r'\.(\w+)\[(\d+)\](?=\()', r'.\1_\2_', rest_)     # the pins of the blocks are single wires
t = f'module {a.top}(' + ', '.join(names) + ');\n' + ''.join(
    f'  {b[0][1]} [{max(b)[0]}:0] {p};\n  wire [{max(b)[0]}:0] {p};\n' for p, b in bus.items()) + rest_
open(a.out + '/top/net.v', 'w').write(t)
util = [f'{b}{i + 1}' if k > 1 else b for b, k in parts.items() for i in range(k)]
connect(util)

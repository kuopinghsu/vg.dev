#!/usr/bin/env python3
"""Synthesis of the core to Nangate 45 nm gates.  Runs inside the vg-pnr image.

  1. yosys + slang read the RTL and keep its hierarchy                      -> work/rtl.il
  2. modules with the same contents are merged (6 gamma tables become one)
  3. every module is mapped on its own, JOBS at a time, with the first recipe, a small one; modules
     with less slack than GOAL are mapped again with the others.  The smallest result that reaches
     the goal is taken, or the fastest if there is none                     -> work/cache/
  4. the netlists are joined; flip-flops get the names of their nets        -> out/<top>.v
     No latch may get its data through a gate on its own enable: a race when it closes.
  5. with --sta: OpenSTA reports the timing of the whole netlist            -> out/timing.rpt
     (nets with many loads get their buffers in the layout: before that the result is far off)

Results are cached by the logic of the module and the recipe, so a change of the RTL only costs the
modules it touches.  rtl.il is written before the optimisation: in the whole design its result depends
on the running numbers of the other modules.
"""
import argparse, collections, concurrent.futures as cf, hashlib, os, re, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument('--rtl', nargs='+', required=True, help='SystemVerilog files, packages first')
ap.add_argument('--top', default='vg_core')
ap.add_argument('--param', nargs='*', default=[], help='NAME=value of the top module')
ap.add_argument('--work', default='work')
ap.add_argument('--out', default='out')
ap.add_argument('--period', type=float, default=2.0, help='clock period, ns')
ap.add_argument('--jobs', type=int, default=4)
ap.add_argument('--macros', nargs='*', default=[], help='Liberty files of the SRAM macros')
ap.add_argument('--sdc', default=HERE + '/vg_top.sdc')
ap.add_argument('--only', default='', help='map only modules whose name matches this expression')
ap.add_argument('--recipes', default='r1,s8,k8')
ap.add_argument('--goal', type=float, default=0.45, help='slack for wires and I/O, ns')
ap.add_argument('--small-first', action='store_true', help='start with the small modules')
ap.add_argument('--sta', action='store_true', help='timing of the whole netlist, step 5')
ap.add_argument('--limit', type=int, default=1500, help='seconds for one module and recipe')
a = ap.parse_args()
PDK = os.environ['PDK']
LIB = PDK + '/lib/NangateOpenCellLibrary_typical.lib'
BOX = re.compile(r'\\(vg_ram_\d+x\d+|CLKGATE_X1|DLH_X1|BUF_X[48])$')     # cells that come from a library
# Outputs of vg_regs, and of their copies in vg_ctx, that do not change while a unit uses them.  Paths
# from them have four clocks (vg_top.sdc); they are left out in the reports of single modules.
STATIC = ('cfg mtx p_scale p_bias rect gm g_rho g_fx g_fy g_d solid_raw xf_s xf_b tcfg tlvl tm tfill_raw '
          'cache_en').split()
QUIET = {'vg_tex': 'cfg lvl m fillc en cache_en', 'vg_grad': 'radial gm rho_l fx fy gd', 'vg_ramp': 'n_stops pre spread',
         'vg_ewa_setup': 'lvl levels'}
QUIET_ALL = ' '.join(STATIC) + ' sink fast solid tfill src srca'
CACHE = a.work + '/cache'
os.makedirs(CACHE, exist_ok=True)
os.makedirs(a.out, exist_ok=True)

# recipe = adder type and list of ABC steps
ADDER = {'k': '-map +/choices/kogge-stone.v', 'h': '-map +/choices/han-carlson.v', 's': '-map +/choices/sklansky.v',
         'r': ''}   # Brent-Kung, the smallest
STEPS = {
    '1': ['&get -n', '&st', '&dch', '&nf', '&put', 'buffer -c -N 16', 'topo', 'upsize -c', 'dnsize -c'],  # quick
    '2': ['&get -n', '&st', '&dch', '&nf'] + ['&st', '&syn2', '&if -g -K 6', '&synch2', '&nf'] * 5 +
         ['&put', 'buffer -c -N 16', 'topo', 'stime -c', 'upsize -c', 'dnsize -c'],
    '3': ['strash', 'ifraig', 'scorr', 'dc2', 'dch -f', 'map -B 0.9 -D {d}', 'topo', 'buffer -c -N 16',
          'upsize -c -D {d}', 'dnsize -c -D {d}'],
    '8': ['strash', 'dch', 'map -B 0.9', 'topo', 'buffer -c -N 16', 'upsize -c -D {d}', 'dnsize -c -D {d}'],  # fast
}


def run(cmd, log):
    with open(log, 'w') as f:
        return subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT).returncode


# ---- 1. read ------------------------------------------------------------------------------------
t0 = time.time()
with open(a.work + '/read.ys', 'w') as f:
    par = ' '.join('-G ' + p for p in a.param)
    f.write(f'read_slang --std 1800-2017 --top {a.top} {par} {" ".join(a.rtl)} --keep-hierarchy --empty-blackboxes\n'
            f'hierarchy -top {a.top}\nwrite_rtlil {a.work}/rtl.il\n')
# which RTL this is: the sum of rtl/*.sv in alphabetical order without vg_sram.sv, which ram/ replaces
with open(a.out + '/rtl.sum', 'w') as f:
    own = sorted(x for x in a.rtl if os.path.dirname(x) == '/rtl')
    f.write(hashlib.sha1(b''.join(open(x, 'rb').read() for x in own)).hexdigest()[:12] + '\n')
if run(['yosys', '-q', '-m', 'slang', '-s', a.work + '/read.ys'], a.work + '/read.log'):
    sys.exit('reading the RTL failed:\n' + open(a.work + '/read.log').read()[-3000:])

# ---- 2. merge modules with the same contents ------------------------------------------------------
mods, name = collections.OrderedDict(), None
attr = []
for line in open(a.work + '/rtl.il'):
    if line.startswith('attribute ') and name is None:
        continue
    if line.startswith('module '):
        name = line.split()[1]
        mods[name] = []
    elif line.startswith('end') and name:
        name = None
    elif name and not line.lstrip().startswith('attribute \\src') and not line.lstrip().startswith('attribute \\hdlname'):
        mods[name].append(line.replace('$' + a.top + '.', '$@.'))
kids = {m: [l.split()[1] for l in b if l.startswith('  cell \\')] for m, b in mods.items()}
kids = {m: [k.replace('$@.', '$' + a.top + '.') for k in v] for m, v in kids.items()}
rep = {}     # module -> representative
key = {}     # representative -> sum of its logic
seen = {}
count = collections.Counter()
AUTO = re.compile(r'\$[^\s\[\]{}]+')
OUTPUT = {'\\Y', '\\Q', '\\RD_DATA', '\\DATA', '\\CO', '\\X'}      # of the cells of yosys
sha = lambda x: hashlib.sha256(x.encode()).hexdigest()


def logic(body, kid):
    """Sum of what a module does.  The names $.. and the order of the lines change with every other module
    of the design, so a wire $.. gets its name from the logic that drives it, back to the named wires and
    registers.  Equal sums mean equal logic.  What is not understood keeps its number: it is then
    different from everything else, which only costs time.  kid: what stands for a module inside."""
    attr, wires, drivers, cells, rest = [], {}, collections.defaultdict(list), [], []
    lines = iter(body)
    for l in lines:
        w = l.split()
        if w[0] == 'attribute':
            attr.append(l.strip())
            continue
        if w[0] == 'wire' and w[-1][0] == '$':
            wires[w[-1]] = ' '.join(w[:-1] + attr)
        elif w[0] == 'wire':
            w = [x for n, x in enumerate(w) if w[n - 1] not in ('input', 'output', 'inout')]   # position
            rest.append(' '.join(w + attr))
        elif w[0] == 'cell':
            par, con = [], {}
            for l in lines:
                x = l.split(None, 2)
                if x[0] == 'end':
                    break
                if x[0] == 'connect':
                    con[x[1]] = x[2].strip()
                else:
                    par.append(l.strip())
            child = w[1] in mods
            out = {q for q in con if (q in outs(w[1]) if child else q in OUTPUT)}
            name = w[2] if w[2][0] == '\\' else ''
            cells.append((' '.join([kid(w[1]) if child else w[1], name] + sorted(par + attr)), con, out))
            for q in out:
                for s in set(AUTO.findall(con[q])):
                    drivers[s].append((len(cells) - 1, q))
        elif w[0] == 'connect' and AUTO.match(w[1]) is None:
            rest.append(l.strip())
        elif w[0] == 'connect':        # connect $wire value
            cells.append(('=', {'q': w[1], 'd': l.strip()[len('connect ') + len(w[1]):]}, {'q'}))
            drivers[w[1]].append((len(cells) - 1, 'q'))
        else:
            rest.append(l.strip())
        attr = []
    name, busy = {}, set()

    def inputs(c):
        return {s for q, x in cells[c][1].items() if q not in cells[c][2] for s in AUTO.findall(x)}

    def text(c, x):
        return AUTO.sub(lambda s: name.get(s[0], s[0]), x)

    def value(c):          # a cell without the names of its outputs
        k, con, out = cells[c]
        return k + ''.join(f'|{q}={text(c, con[q])}' for q in sorted(con) if q not in out)
    for s in sorted(wires):
        todo = [s]
        while todo:
            x = todo[-1]
            if x in name:
                todo.pop()
                continue
            need = [y for c, _ in drivers[x] for y in inputs(c) if y not in name]
            if x not in busy and need:
                busy.add(x)
                todo += [y for y in need if y not in busy]
                if any(y in busy for y in need):
                    name[x] = x    # a loop without a named wire
                continue
            if not drivers[x] or x not in wires or any(y not in name for y in need):
                name[x] = x
            else:
                pos = lambda q, c: AUTO.sub(lambda s: '@' if s[0] == x else '?' + wires.get(s[0], s[0]), cells[c][1][q])
                name[x] = '$' + sha(wires[x] + ''.join(sorted(f'|{q} {pos(q, c)} {value(c)}' for c, q in drivers[x])))[:24]
            todo.pop()
    full = [value(c) + ''.join(f'|{q}>{text(c, cells[c][1][q])}' for q in sorted(cells[c][2])) for c in range(len(cells))]
    return sha('\n'.join(sorted(full + [AUTO.sub(lambda s: name.get(s[0], s[0]), x) for x in rest])))


def outs(m):
    return {l.split()[-1] for l in mods[m] if re.match(r'  wire .*(output|inout) ', l)}


base = lambda m: re.sub(r'\$.*', '', m[1:])


def ports(m):
    return [l for l in mods[m] if re.match(r'  wire .*(input|output|inout) ', l)]


def face(m):
    """What a module looks like from outside."""
    return base(m) + ' '.join(sorted(re.sub(r'(input|output|inout) \d+ ', r'\1 ', l.strip()) for l in ports(m)))


def canon(m):
    """Representative of m; modules with the same logic have the same one."""
    if m in rep:
        return rep[m]
    body = []
    for l in mods[m]:
        if l.startswith('  cell \\'):
            w = l.split()
            w[1] = canon(w[1].replace('$@.', '$' + a.top + '.')) if w[1].replace('$@.', '$' + a.top + '.') in mods else w[1]
            l = '  ' + ' '.join(w) + '\n'
        body.append(l)
    mods[m] = body
    h = base(m) + logic(body, lambda k: key[k])
    if h not in seen:
        seen[h] = m
        key[m] = h
    rep[m] = seen[h]
    return rep[m]


sys.setrecursionlimit(10000)
top = '\\' + a.top
canon(top)


def visit(m, n=1):
    count[m] += n
    for l in mods[m]:
        if l.startswith('  cell \\') and l.split()[1] in mods:
            visit(l.split()[1], n)


visit(top)
used = [m for m in count if not BOX.match(m)]
# unique, readable names; the number of a variant comes from its contents and stays when others change
num = collections.Counter(base(m) for m in used)
own = {m: logic(mods[m], face) for m in used}
twice = collections.Counter((base(m), own[m]) for m in used)
short = {}
for m in used:
    h = own[m] if twice[base(m), own[m]] == 1 else sha(key[m])     # the difference is further inside
    short[m] = base(m) + (f'_{int(h[:8], 16) % 100000}' if num[base(m)] > 1 else '')
if len(set(short.values())) < len(used):
    sys.exit('two modules with the same name')
# for the cache: what is inside another module does not matter
logic_of = {m: short[m] + logic(mods[m], lambda k: short.get(k, k) + face(k)) for m in used}
print(f'{len(mods)} modules, {len(used)} different, {time.time()-t0:.0f} s', flush=True)


# ---- 3. map -------------------------------------------------------------------------------------
def il(m):
    """RTLIL of one module, with its children as empty shells."""
    out, kid = ['autoidx 1000000\n'], set()
    body = []
    for l in mods[m]:
        if l.startswith('  cell \\'):
            w = l.split()
            if w[1] in mods:
                kid.add(w[1])
                w[1] = '\\' + short.get(w[1], w[1][1:])
                l = '  ' + ' '.join(w) + '\n'
        body.append(l.replace('$@.', '$'))
    for k in sorted(kid):
        out += ['attribute \\blackbox 1\n', f'module \\{short.get(k, k[1:])}\n', *ports(k), 'end\n']
    return ''.join(out + [f'module \\{short[m]}\n', *body, 'end\n'])


MACLIB = ''.join(f'read_liberty {l}\n' for l in a.macros)


def slack(d, m):
    """Worst slack of the paths inside the module; 0.35 ns are kept at its inputs and outputs."""
    with open(d + '/sta.tcl', 'w') as f:
        f.write(f'read_liberty {LIB}\n{MACLIB}read_verilog {d}/net.v\nlink_design {short[m]}\n'
                f'create_clock -name clk -period {a.period} [get_ports clk]\n'
                f'set_input_delay 0.35 -clock clk [all_inputs -no_clocks]\nset_output_delay 0.35 -clock clk [all_outputs]\n'
                f'foreach p {{rst_n arst_n {QUIET.get(base(m), QUIET_ALL)}}} {{\n'
                '  foreach q [list $p "$p\\[*\\]"] {\n'
                '    set c [get_ports -quiet $q]\n    if {[llength $c]} { set_false_path -from $c }\n  }\n}\n'
                'report_worst_slack -max -digits 3\n'
                # a latch that is still open when the data arrive has slack 0; what counts is the flip-flop behind it
                'set ff [concat [all_registers -data_pins -edge_triggered] [all_outputs]]\n'
                'set p [find_timing_paths -path_delay max -to $ff]\n'
                'if {[llength $p]} { puts "flip-flop slack [get_property [lindex $p 0] slack]" }\n'
                'report_checks -path_delay max -digits 3 -fields fanout -to $ff\n'
                'report_checks -path_delay max -digits 3 -fields fanout\nexit\n'
                if has_clk(m) else
                f'read_liberty {LIB}\nread_verilog {d}/net.v\nlink_design {short[m]}\nset_max_delay {a.period} -from [all_inputs]\n'
                'report_worst_slack -max -digits 3\nexit\n')
    run(['sta', '-no_splash', '-exit', d + '/sta.tcl'], d + '/sta.txt')
    t = open(d + '/sta.txt').read()
    r, f = re.search(r'worst slack max (-?[\d.]+)', t), re.search(r'flip-flop slack (-?[\d.]+)', t)
    if f and (not r or float(r[1]) >= 0):
        return float(f[1])
    return float(r[1]) if r else 9.0


def has_clk(m):
    return any(re.search(r'input \d+ \\clk$', l.rstrip()) for l in ports(m))


LATCH = open(HERE + '/mem_latch.v').read()
open(a.work + '/icg.v', 'w').write(
    'module CLKGATE_X1(input CK, input E, output GCK); endmodule\n'
    'module BUF_X4(input A, output Z); endmodule\nmodule BUF_X8(input A, output Z); endmodule\n')


def mapone(m, rc):
    src = il(m)
    lat = LATCH if '\n  memory ' in src else ''
    d = f'{CACHE}/{hashlib.sha256((logic_of[m] + rc + str(a.period) + str(STEPS[rc[1]]) + lat).encode()).hexdigest()[:20]}'
    if os.path.exists(d + '/done'):
        s, ar = open(d + '/done').read().split()
        return m, rc, float(s), float(ar), d, 0
    t = time.time()
    os.makedirs(d, exist_ok=True)
    open(d + '/in.il', 'w').write(src)
    open(d + '/abc.scr', 'w').write('\n'.join(STEPS[rc[1]]).replace('{d}', str(int(a.period * 600))) + '\n')
    open(d + '/abc.sdc', 'w').write('set_driving_cell BUF_X4\nset_load 5\n')
    open(d + '/map.ys', 'w').write(f'''read_rtlil {d}/in.il
hierarchy -top {short[m]}
proc
opt_clean
opt -fast
wreduce
peepopt
opt_clean
booth
alumacc
opt -fast
memory -nomap -nordff -nosat
simplemap t:$mux
opt_expr -mux_bool
opt -fast
read_verilog -lib -nooverwrite {a.work}/icg.v
techmap -map {HERE}/mem_latch.v t:$mem_v2 r:WR_PORTS=1 %i r:RD_PORTS<4 %i r:SIZE>3 %i r:WIDTH>7 %i
bmuxmap
opt -fast
memory_map
opt -fast
techmap -map +/techmap.v {ADDER[rc[0]]}
opt -fast
dfflibmap -liberty {LIB}
techmap -map {PDK}/cells_latch.v
opt -fast
abc -liberty {LIB} -script {d}/abc.scr -constr {d}/abc.sdc
setundef -zero
splitnets
hilomap -hicell LOGIC1_X1 Z -locell LOGIC0_X1 Z
opt_clean -purge
write_verilog -noattr -noexpr -nohex -nodec -simple-lhs {d}/net.v
tee -o {d}/stat.txt stat -liberty {LIB}
''')
    if run(['timeout', str(a.limit), 'yosys', '-t', '-d', '-s', d + '/map.ys'], d + '/map.log'):
        return m, rc, None, 0, d, time.time() - t
    # shells of the children are only needed here
    ar = re.findall(r"Chip area for .*: +([\d.]+)", open(d + '/stat.txt').read())
    s = slack(d, m)
    open(d + '/done', 'w').write(f'{s} {ar[-1] if ar else 0}')
    return m, rc, s, float(ar[-1]) if ar else 0.0, d, time.time() - t


best, tried, fail = {}, collections.defaultdict(list), []
sel = [m for m in used if re.search(a.only, short[m])]
sel.sort(key=lambda m: len(mods[m]) if a.small_first else -len(mods[m]))
for i, rc in enumerate(a.recipes.split(',')):
    todo = [m for m in sel if m not in best or best[m][0] < a.goal]
    if not todo:
        break
    # what runs out of memory beside the others is repeated alone
    for jobs in (a.jobs, 1):
        again = []
        with cf.ThreadPoolExecutor(jobs) as ex:
            for f in cf.as_completed([ex.submit(mapone, m, rc) for m in todo]):
                m, r, s, ar, d, sec = f.result()
                if s is None and jobs > 1 and sec < a.limit:
                    again.append(m)
                    print(f'  {short[m]:20s} {r} failed after {sec:.0f} s, will be repeated', flush=True)
                    continue
                if s is None:
                    fail.append((short[m], r))
                    print(f'  {short[m]:20s} {r} FAILED after {sec:.0f} s: {d}/map.log', flush=True)
                    continue
                tried[m].append((r, s, ar))
                old = best.get(m)
                if old is None or (ar < old[1] if min(s, old[0]) >= a.goal else s > old[0]):
                    best[m] = (s, ar, d, r)
                print(f'  {short[m]:20s} {r} slack {s:6.3f}  area {ar:9.0f}  x{count[m]:<3d} {sec:.0f} s', flush=True)
        todo = again
        if not todo:
            break

print(f'\n{"module":22s} {"copies":>6s} {"slack":>7s} {"area um2":>10s} {"all copies":>11s}  recipe')
tot = 0
for m in sorted(best, key=lambda m: best[m][0]):
    s, ar, d, r = best[m]
    tot += ar * count[m]
    print(f'{short[m]:22s} {count[m]:6d} {s:7.3f} {ar:10.0f} {ar*count[m]:11.0f}  {r}  {d}')
print(f'total area of the cells {tot:.0f} um2, {time.time()-t0:.0f} s')
if fail and any(m not in best for m in sel):
    sys.exit('some modules have no netlist')

# ---- 4. join ------------------------------------------------------------------------------------
if a.only:
    sys.exit()
FF = re.compile(r'  (S?DFF\w*|DL[HL]_X\d|CLKGATE\w*) (\S+) \(')
OUT = re.compile(r'    \.(Q|QN|GCK)\((.*?) ?\)')


def renamed(path):
    """Netlist of a module; flip-flops and latches are named after the net they drive."""
    text = open(path).read().split('\n')
    names, i = set(re.findall(r'^  \w+ (\w+) \(', '\n'.join(text), re.M)), 0
    while i < len(text):
        m = FF.match(text[i])
        if m:
            j, net = i + 1, ''
            while text[j] != '  );':
                o = OUT.match(text[j])
                if o and (not net or o[1] == 'Q') and not re.fullmatch(r'_\d+_|', o[2]):
                    net = o[2]
                j += 1
            if net:
                n = b = 'r_' + re.sub(r'\W+', '_', net).strip('_')
                k = 0
                while n in names:
                    k += 1
                    n = f'{b}_{k}'
                names.add(n)
                text[i] = f'  {m[1]} {n} ('
            i = j
        i += 1
    return '\n'.join(text)


CELL = re.compile(r'^  (\w+) (\\\S+ |\w+) *\(\n(.*?)\n  \);', re.S | re.M)


def races(t):
    """Latches of a netlist whose data depend on their own enable through logic gates."""
    use, data = collections.defaultdict(list), collections.defaultdict(set)
    for c in CELL.finditer(t):
        p = dict(re.findall(r'\.(\w+)\((.*?)\)', c[3]))
        if c[1].startswith(('DLH', 'DLL')):
            data[p.get('G', p.get('GN'))].add(p['D'])
        elif not c[1].startswith(('DFF', 'SDFF', 'CLKGATE', 'vg_')):
            for k, n in p.items():
                if k not in ('Z', 'ZN'):
                    use[n].append(p.get('Z', p.get('ZN')))
    n = 0
    for e, d in data.items():
        seen, todo = {e}, [e]
        while todo:
            for o in use.get(todo.pop(), ()):
                if o not in seen:
                    seen.add(o)
                    todo.append(o)
        n += len(d & seen)
    return n


with open(f'{a.out}/{a.top}.v', 'w') as f:
    for m in used:
        t = renamed(best[m][2] + '/net.v')
        f.write(t)
        if 'DL' in t and races(t):
            sys.exit(f'{short[m]}: {races(t)} latches have their own enable in their data')
        if short[m] == 'vg_ctx':
            copies = re.findall(r'^  (\S+) (\\\S+ |\w+) *\($', t, re.M)
        if short[m] == 'vg_regs':
            ff = re.findall(r'^  S?DFF\w* (r_(?:' + '|'.join(STATIC) + r')(?:_\d+)*) \(', t, re.M)
            pre = '' if a.top == 'vg_regs' else 'u_regs/' if a.top == 'vg_core' else 'u_core/u_regs/'
            static = [pre + n for n in ff]
    if a.top != 'vg_regs':          # the registers q of every vg_copy in vg_ctx
        esc = lambda n: re.sub(r'([\[\]])', r'\\\1', n.strip().lstrip('\\'))
        for m in used:
            if base(m) == 'vg_copy':
                t = renamed(best[m][2] + '/net.v')
                ff = re.findall(r'^  S?DFF\w* (r_q(?:_\d+)*) \(', t, re.M)
                static += [f'{pre[:-len("u_regs/")]}u_ctx/{esc(i)}/{n}' for k, i in copies if k == short[m] for n in ff]
    open(a.out + '/static.txt', 'w').write('\n'.join(static) + '\n')

# ---- 5. timing of the whole design ------------------------------------------------------------------
if not a.sta:
    sys.exit()
with open(a.out + '/sta.tcl', 'w') as f:
    f.write(f'''read_liberty {LIB}
{MACLIB}read_verilog {a.out}/{a.top}.v
link_design {a.top}
source {a.sdc}
puts "== worst paths"
report_worst_slack -max -digits 3
report_tns -digits 3
report_checks -path_delay max -digits 3 -fields fanout -group_count 1
puts "== end points"
report_checks -path_delay max -digits 3 -group_count 400 -format end
puts "== check"
report_check_types -max_slew -max_cap -violators
check_setup
exit
''')
os.environ.update(PERIOD=str(a.period), STATIC_CELLS=a.out + '/static.txt')
run(['sta', '-no_splash', '-exit', a.out + '/sta.tcl'], a.out + '/timing.rpt')
rpt = open(a.out + '/timing.rpt').read()
print(''.join(re.findall(r'(?:static flip-flops|worst slack|tns).*\n', rpt)), end='')

#!/usr/bin/env python3
"""Reports of a run: timing, area, gate count, design rules, and a picture of the layout.  Runs
inside the vg-pnr image.

usage: report.py --build /build --out /build/report --blocks til ras ...

results: report.md      the tables; blocks that are not finished show as "-"
         report.json    the same numbers
         layout.png     the chip, or the finished blocks at their places; blocks/<b>.png in detail
"""
import argparse, collections, glob, json, os, re, sys, time

ap = argparse.ArgumentParser()
ap.add_argument('--build', default='/build')
ap.add_argument('--out', default='/build/report')
ap.add_argument('--blocks', nargs='+', required=True)
ap.add_argument('--period', type=float, default=float(os.environ.get('PERIOD', 2.0)))
ap.add_argument('--no-image', action='store_true')
a = ap.parse_args()
PDK = os.environ['PDK']
B = a.build + '/blocks'
os.makedirs(a.out + '/blocks', exist_ok=True)
NAND2 = 0.798          # um2 of NAND2_X1, the unit of a gate equivalent
read = lambda p: open(p).read() if os.path.exists(p) else ''


# ---- gate count of the synthesis netlist --------------------------------------------------------------
lib = read(PDK + '/lib/NangateOpenCellLibrary_typical.lib')
area = {m[1]: float(m[2]) for m in re.finditer(r'\n\s*cell \((\w+)\) \{.*?\n\s*area\s*:\s*([\d.]+)', lib, re.S)}
INST = re.compile(r'  ([A-Za-z]\w*) (\\\S+ |\w+) *\($')


def netlist(path):
    """Cells of a netlist through the hierarchy: {module: Counter of library cells}."""
    c, m = collections.defaultdict(collections.Counter), None
    kids = collections.defaultdict(list)
    for l in open(path):
        if l.startswith('module '):
            m = re.match(r'module (\S+?) ?\(', l)[1]
            c[m]
            continue
        g = INST.match(l)
        if g and m:
            c[m][g[1]] += 1
            kids[m].append((g[1], g[2].strip().lstrip('\\')))
    memo = {}

    def tot(x):
        if x not in memo:
            r = collections.Counter()
            for k, n in c[x].items():
                if k in c:
                    for q, z in tot(k).items():
                        r[q] += n * z
                else:
                    r[k] += n
            memo[x] = r
        return memo[x]
    return tot, kids


def kind(t):
    return 'flip-flops' if t.startswith(('DFF', 'SDFF')) else 'latches' if t.startswith(('DLH', 'DLL')) else \
        'clock gates' if t.startswith('CLKGATE') else 'SRAM macros' if t.startswith('vg_ram_') else 'logic'


def summary(cnt):
    s = collections.Counter()
    for t, n in cnt.items():
        s[kind(t)] += n
        s['area'] += n * area.get(t, 0)
    s['gates'] = round(s['area'] / NAND2)
    s['cells'] = sum(s[k] for k in ('flip-flops', 'latches', 'clock gates', 'logic'))
    return s


res = {'period': a.period, 'blocks': {}}
syn = a.build + '/synth/out/vg_top.v'
if os.path.exists(syn):
    tot, kids = netlist(syn)
    res['synthesis'] = dict(summary(tot('vg_top')))
    res['macros'] = {t: n for t, n in tot('vg_top').items() if t.startswith('vg_ram_')}
    # units: instances of the modules that only connect others are opened
    units = collections.Counter()

    def walk(m, path):
        for t, n in kids[m]:
            if t in ('vg_core', 'vg_shade'):
                walk(t, path + n + '/')
            elif t in kids or t in area:
                s = summary(tot(t)) if t in kids else {'gates': area[t] / NAND2}
                units[path + n if t in kids else path + 'glue'] += s['gates']
    walk('vg_top', '')
    res['units'] = {k: round(v) for k, v in units.most_common(24)}


# ---- blocks -------------------------------------------------------------------------------------------
def last(pattern, text, conv=float):
    m = re.findall(pattern, text)
    return conv(m[-1]) if m else None


def routed(d, top):
    """Results of pnr.tcl in folder d."""
    logs = sorted(glob.glob(d + '/run*.log'), key=os.path.getmtime)
    t = ''.join(read(l) for l in logs)
    r = {}
    if '=== timing after routing' in t:
        t = t[t.rindex('=== timing after routing'):]
        r['setup'] = last(r'worst slack max (-?[\d.]+)', t)
        r['hold'] = last(r'worst slack min (-?[\d.]+)', t)
        r['tns'] = last(r'tns max (-?[\d.]+)', t)
        m = re.findall(r'(?:Design|design) area ([\d.e+]+) u?m?\^?2? ?(?:um\^2 )?([\d.]+)%', t)
        if m:
            r['cell area'], r['utilisation'] = float(m[-1][0]), float(m[-1][1])
        m = re.search(r'\nTotal +([\d.e+-]+) +([\d.e+-]+) +([\d.e+-]+) +([\d.e+-]+)', t)
        if m:
            r['power'] = float(m[4])
        r['violations slew'] = len(re.findall(r'\(VIOLATED\)', t))
    drc = read(d + '/route_drc.rpt')
    if os.path.exists(d + '/route_drc.rpt'):
        r['router violations'] = drc.count('violation type')
    m = re.search(r'\nDIEAREA \( (-?\d+) (-?\d+) \) \( (\d+) (\d+) \)', read_head(d + f'/{top}.def'))
    if m:
        r['width'], r['height'] = int(m[3]) / 2000, int(m[4]) / 2000
    return r


def read_head(p):
    if not os.path.exists(p):
        return ''
    with open(p) as f:
        return f.read(4000)


def rules(b):
    m = re.match(r'\S+ (\d+) violations', read(f'{a.build}/drc/{b}.txt'))
    return int(m[1]) if m else None


for b in a.blocks + ['top']:
    top = 'vg_top' if b == 'top' else b
    r = routed(f'{B}/{b}/out', top)
    r['drc'] = rules(b)
    if b != 'top' and os.path.exists(f'{B}/{b}/info.json'):
        i = json.load(open(f'{B}/{b}/info.json'))
        r['cells'], r['macros'], r['ports'] = i['cells'], len(i['macros']), i['ports']
    res['blocks'][b] = r
sta = [p for p in (a.build + '/sta/flat.txt', a.build + '/sta/model.txt') if os.path.exists(p)]
sta = read(max(sta, key=os.path.getmtime)) if sta else ''          # the newer one
if sta:
    res['chip sta'] = {'setup': last(r'worst slack max (-?[\d.]+)', sta), 'hold': last(r'worst slack min (-?[\d.]+)', sta),
                       'tns': last(r'tns max (-?[\d.]+)', sta)}
json.dump(res, open(a.out + '/report.json', 'w'), indent=1)

# ---- text -----------------------------------------------------------------------------------------------
f3 = lambda v: '-' if v is None else f'{v:.3f}'
num = lambda v, k=1.0, n=0: '-' if v is None else f'{v * k:,.{n}f}'
o = [f'# vg_top in Nangate 45 nm\n\nGoal: {1000 / a.period:.0f} MHz ({a.period} ns), typical corner (1.1 V, 25 °C). '
     f'Written {time.strftime("%Y-%m-%d %H:%M")} by `make -C syn report`.\n']
if 'synthesis' in res:
    s = res['synthesis']
    o.append('## Synthesis\n\n| | |\n|---|---:|')
    for k in ('cells', 'flip-flops', 'latches', 'clock gates', 'logic', 'SRAM macros'):
        o.append(f'| {k} | {s.get(k, 0):,} |')
    o.append(f'| cell area without SRAMs | {s["area"] / 1e6:.3f} mm² |\n| gate equivalents (NAND2_X1, {NAND2} µm²) | {s["gates"]:,} |')
    o.append('\nSRAM macros: ' + ', '.join(f'{n} × {t[7:]}' for t, n in sorted(res['macros'].items())) + ' (words × bits).')
    o.append('\n| unit | gate equivalents |\n|---|---:|')
    o += [f'| {k} | {v:,} |' for k, v in res['units'].items()]
o.append('\n## Place and route\n\nSetup and hold: worst slack in ns with extracted wires. Rules: violations of the FreePDK45 deck.\n\n'
         '| block | µm × µm | cells | SRAMs | utilisation | setup | hold | power, mW | rules |\n|---|---|---:|---:|---:|---:|---:|---:|---:|')
for b, r in res['blocks'].items():
    size = f'{r["width"]:.0f} × {r["height"]:.0f}' if 'width' in r else '-'
    o.append(f'| {"chip" if b == "top" else b} | {size} | {num(r.get("cells"))} | {r.get("macros", "")} | '
             f'{num(r.get("utilisation"))} % | {f3(r.get("setup"))} | {f3(r.get("hold"))} | {num(r.get("power"), 1000)} | '
             f'{num(r.get("drc"))} |')
worst = [r['setup'] for r in list(res['blocks'].values()) + [res.get('chip sta', {})] if r.get('setup') is not None]
if worst:
    w = min(worst)
    o.append(f'\nWorst setup slack of what is finished: {w:.3f} ns, so {1000 / (a.period - w):.0f} MHz.')
o.append('\n![layout](layout.png)')
open(a.out + '/report.md', 'w').write('\n'.join(o) + '\n')
print('\n'.join(o))

# ---- pictures --------------------------------------------------------------------------------------------
if a.no_image:
    sys.exit()
import klayout.db as db
import klayout.lay as lay


def picture(gds, png, width):
    v = lay.LayoutView()
    v.set_config('background-color', '#000000')
    v.set_config('grid-visible', 'false')
    v.set_config('text-visible', 'false')
    v.load_layout(gds, True)
    if os.path.exists(PDK + '/FreePDK45.lyp'):
        v.load_layer_props(PDK + '/FreePDK45.lyp')
    v.max_hier()
    v.zoom_fit()
    bb = v.active_cellview().cell.dbbox()
    v.save_image(png, width, round(width * bb.height() / bb.width()))
    print(png)


for b in a.blocks:
    g = f'{B}/{b}/out/{b}.gds'
    if os.path.exists(g) and not (os.path.exists(f'{a.out}/blocks/{b}.png') and os.path.getmtime(f'{a.out}/blocks/{b}.png') > os.path.getmtime(g)):
        picture(g, f'{a.out}/blocks/{b}.png', 2000)
g = f'{B}/top/out/vg_top.gds'
if os.path.exists(g):
    picture(g, a.out + '/layout.png', 4000)

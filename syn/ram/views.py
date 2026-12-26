#!/usr/bin/env python3
"""Layout, LEF and Liberty views of the SRAM macros for place and route.  Runs inside the vg-pnr image.

Layout: copied; in vg_ram_64x128 one connection that OpenRAM puts too close to its neighbour is moved.
The signal pins grow to the grid of the router, by less than 5 nm on a side: OpenRAM works on a grid
of 2.5 nm, and a router that knows only a rounded shape comes too close to the real one.

LEF: OpenRAM blocks metal1 to metal4 of the whole macro, also above the signal pins, which are metal3
pads some um inside the edge: no router could reach them.  In fact only a few per cent of metal4
are used.  Here metal1 and metal2 stay blocked, the blockages of metal3 and metal4 are the shapes
of the layout, and a signal pin is the complete metal3 (and metal4) shape it belongs to.

Liberty: OpenRAM limits the load of an output to 0.84 fF, less than one gate and its wire, and its
delays do not depend on the load.  The output stage of the sense amplifier is an inverter of 540 nm
(p) and 270 nm (n), so the load dependence and the limit are those of INV_X1 (630 nm, 415 nm) scaled
to these widths.  They are added to the delay OpenRAM gives, which makes the macros slower.

usage: views.py <folder with name.gds name.lef name.lib> <output folder> [name ...]
"""
import os, re, sys
import klayout.db as db

M2, V2, M3, V3, M4 = (13, 0), (14, 0), (15, 0), (16, 0), (17, 0)


def boxes(region):
    """Rectangles that cover a region."""
    return [p.bbox() for p in region.decompose_trapezoids_to_region(db.Polygon.TD_htrapezoids).each()]


def repair(ly):
    """The metal3 bridge from an address flip-flop runs 10 nm beside a wire of the channel below the
    macro (70 nm needed).  It is moved down by 60 nm, to the middle between two wires."""
    top, y, dy = ly.top_cell(), 24.89, -0.06
    ends = (232.6175, 233.91)
    same = lambda b, *v: all(abs(p - q) < 1e-3 for p, q in zip((b.left, b.bottom, b.right, b.top), v))
    gone = [i for i in top.each_inst() if 'contact' in i.cell.name and
            any(same(i.dbbox(), x - .07, y - .07, x + .07, y + .07) for x in ends)]
    m3 = [s for s in top.shapes(ly.layer(*M3)).each() if same(s.dbbox(), ends[0], y - .035, ends[1], y + .035)]
    assert len(gone) == 2 and len(m3) == 1, 'layout differs from the one this correction was made for'
    for i in gone:
        i.delete()
    m3[0].delete()
    y += dy
    top.shapes(ly.layer(*M3)).insert(db.DBox(ends[0] - .07, y - .035, ends[1] + .07, y + .035))
    for x in ends:
        top.shapes(ly.layer(*V2)).insert(db.DBox(x - .035, y - .035, x + .035, y + .035))
        top.shapes(ly.layer(*M2)).insert(db.DBox(x - .035, y - .07, x + .035, y - dy + .07))


def convert(src, dst, name):
    ly = db.Layout()
    ly.read(f'{src}/{name}.gds')
    if name == 'vg_ram_64x128':
        repair(ly)
    top, d = ly.top_cell(), ly.dbu
    reg = {k: db.Region(top.begin_shapes_rec(ly.layer(*k))).merged() for k in (M3, V3, M4)}
    text = open(f'{src}/{name}.lef').read()
    head, obs = text.split('   OBS\n')
    tail = obs[obs.index('   END\n') + len('   END\n'):]
    used = {M3: db.Region(), M4: db.Region()}
    um = lambda b: '%.4f %.4f %.4f %.4f' % (b.left * d, b.bottom * d, b.right * d, b.top * d)
    g = round(0.005 / d)

    def snap(b):
        """The router needs shapes on its grid of 5 nm: all grow, the pins also in the layout."""
        lo, hi = (lambda v: v // g * g), (lambda v: -(-v // g) * g)
        return db.Box(lo(b.left), lo(b.bottom), hi(b.right), hi(b.top))

    def shapes(region, layer):
        """LEF text of a pin on one layer; adds the metal to the layout."""
        b = [snap(x) for x in boxes(region)]
        for x in b:
            top.shapes(ly.layer(*layer)).insert(x)
        return ''.join(f'         RECT  {um(x)} ;\n' for x in b)

    n4 = 0

    def pin(m):
        nonlocal n4
        body = m[0]
        rects = [(l, db.DBox(*map(float, r.split())).to_itype(d))
                 for l, rs in re.findall(r'LAYER\s+(\S+) ;((?:\s*RECT[^;]*;)+)', body)
                 for r in re.findall(r'RECT\s+([^;]*?)\s*;', rs)]
        if re.search(r'USE (POWER|GROUND)', body):
            for l, b in rects:
                k = M3 if l == 'metal3' else M4
                used[k].insert(b)
            return body
        assert all(l == 'metal3' for l, _ in rects), (name, m[1])
        r3 = reg[M3].interacting(db.Region([b for _, b in rects]))
        r4 = reg[M4].interacting(reg[V3].interacting(r3))
        used[M3].insert(r3)
        used[M4].insert(r4)
        out = '         LAYER metal3 ;\n' + shapes(r3, M3)
        if not r4.is_empty():
            n4 += 1
            out += '         LAYER metal4 ;\n' + shapes(r4, M4)
        return re.sub(r'(      PORT\n).*?(      END\n)', lambda x: x[1] + out + x[2], body, flags=re.S)

    head, n = re.subn(r'   PIN (\S+)\n.*?   END \1 *\n', pin, head, flags=re.S)
    size = re.search(r'SIZE\s+([\d.]+)\s+BY\s+([\d.]+)', head)
    new = '   OBS\n'
    for l in ('metal1', 'metal2'):
        new += f'   LAYER  {l} ;\n      RECT  0.14 0.14 {float(size[1])-0.14:.4f} {float(size[2])-0.14:.4f} ;\n'
    cnt = []
    for l, k in (('metal3', M3), ('metal4', M4)):
        b = boxes(reg[k] - used[k])
        cnt.append(len(b))
        new += f'   LAYER  {l} ;\n' + ''.join(f'      RECT  {um(snap(x))} ;\n' for x in b)
    open(f'{dst}/{name}.lef', 'w').write(head + new + '   END\n' + tail)
    opt = db.SaveLayoutOptions()
    opt.dbu = 0.0001        # that of the standard cells; layouts with different units do not merge
    ly.write(f'{dst}/{name}.gds', opt)
    print(f'{name}: {n} pins ({n4} also on metal4), blockages {cnt[0]} on metal3, {cnt[1]} on metal4')


LOAD = (0.0004, 0.015, 0.030)                              # pF
SLOPE = {'cell_rise': 2.8, 'cell_fall': 1.9, 'rise_transition': 2.7, 'fall_transition': 1.7}  # ns/pF


def liberty(src, dst, name):
    text = open(f'{src}/{name}.lib').read()
    text = re.sub(r'(lu_table_template\(CELL_TABLE\)\{.*?index_2\(")[^"]*', lambda m: m[1] + ', '.join(map(str, LOAD)),
                  text, count=1, flags=re.S)
    # Slew between 30 and 70 % as in the cell library (OpenRAM: 10 and 90 %, twice as long).  With
    # different limits OpenSTA converts the slew of a net once for every SRAM on it, one on top of the other.
    text, n = re.subn(r'(slew_lower_threshold_pct_\w+\s*:\s*)10\.0', r'\g<1>30.0', text)
    text, k = re.subn(r'(slew_upper_threshold_pct_\w+\s*:\s*)90\.0', r'\g<1>70.0', text)
    half = lambda m: m[1] + ', '.join('%g' % (float(v) / 2) for v in m[2].split(',')) + m[3]
    text, i = re.subn(r'(index_1\(")([^"]*)(")', half, text)
    text, j = re.subn(r'(CONSTRAINT_TABLE\)\{.*?index_2\(")([^"]*)(")', half, text, flags=re.S)
    text = re.sub(r'(max_transition\s*: )0\.5', r'\g<1>0.2', text)
    assert (n, k, i, j) == (2, 2, 2, 1), (name, n, k, i, j)
    a = text.index('    bus(dout1){')
    b = text.index('\n    }\n', a)
    out = re.sub(r'max_capacitance : \S+;', f'max_capacitance : {LOAD[-1]};', text[a:b])
    out = re.sub(r'min_capacitance : \S+;', 'min_capacitance : 0;', out)

    def table(m):
        base = float(re.search(r'"([\d.]+)', m[2])[1])
        row = '"' + ', '.join('%.4f' % (base + SLOPE[m[1]] * c) for c in LOAD) + '"'
        return f'{m[1]}(CELL_TABLE) {{\n            values({row},{row},{row});\n            }}'

    out, n = re.subn(r'(cell_rise|cell_fall|rise_transition|fall_transition)\(CELL_TABLE\) \{(.*?)\}', table, out, flags=re.S)
    assert n == 4, (name, n)
    open(f'{dst}/{name}.lib', 'w').write(text[:a] + out + text[b:])


src, dst = sys.argv[1:3]
os.makedirs(dst, exist_ok=True)
for n in sys.argv[3:] or sorted(f[:-4] for f in os.listdir(src) if f.endswith('.gds')):
    convert(src, dst, n)
    liberty(src, dst, n)

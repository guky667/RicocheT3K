"""Generates every copy of the control table (src/controls.py). Used by build.py and manual.py.

Each target keeps its hand-written text around one generated region; regen() swaps that region
and returns the file's new text, so a file with no changes comes back byte for byte the same.
"""
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
# Run the table's source directly: no import, so no __pycache__ that could serve a stale copy
_ns = {}
exec(compile((ROOT / 'src' / 'controls.py').read_text(), 'src/controls.py', 'exec'), _ns)
C, ENUM = _ns['C'], _ns['ENUM']

UNIT_LONG = {
    'st': 'units:unit [ a units:Unit ; rdfs:label "semitones" ; units:symbol "st" ; units:render "%.1f st" ]',
    'Hz': 'units:unit [ a units:Unit ; rdfs:label "hertz" ; units:symbol "Hz" ; units:render "%.0f Hz" ]',
    'ms_int': 'units:unit [ a units:Unit ; rdfs:label "milliseconds" ; units:symbol "ms" ; units:render "%d ms" ]',
}
UNIT_SHORT = {'pc': 'units:unit units:pc', 'ms': 'units:unit units:ms'}


def _num(c, v):
    return '%.1f' % v if c['kind'] == 'float' else '%d' % v


def _cf(v):
    return '%.1ff' % v if v == round(v, 1) else '%gf' % v


def _cc_name(c):
    """Short name used in the C++ comments."""
    return {'glide': 'GLIDE mode'}.get(c['sym'], c['short'])


# ---- src/lv2/ricochet3k.ttl: the control port blocks (ports 2..13) ----
def ttl_ports():
    blocks = []
    for c in C:
        lines = ['    a lv2:InputPort , lv2:ControlPort ; lv2:index %d ; lv2:symbol "%s" ; '
                 'pg:group <urn:guky667:ricochet3k#g_%s> ; lv2:name "%s" ;' % (c['port'], c['sym'], c['group'], c['name'])]
        if c['comment']:
            lines.append('    rdfs:comment "%s" ;' % c['comment'])
        rng = 'lv2:default %s ; lv2:minimum %s ; lv2:maximum %s' % (_num(c, c['default']), _num(c, c['lo']), _num(c, c['hi']))
        if c['kind'] == 'momentary':
            lines += ['    lv2:portProperty lv2:integer , lv2:toggled , mod:preferMomentaryOnByDefault ;', '    ' + rng]
        elif c['kind'] == 'toggle':
            lines.append('    lv2:portProperty lv2:integer , lv2:toggled ; ' + rng)
        elif c['kind'] == 'int':
            lines.append('    lv2:portProperty lv2:integer ; ' + rng)
        else:
            lines.append('    ' + rng)
        if c['steps']:
            lines[-1] += ' ;'
            lines.append('    pprops:rangeSteps %d' % c['steps'])
        if c['unit'] in UNIT_SHORT:
            lines[-1] += ' ; ' + UNIT_SHORT[c['unit']]
        elif c['unit']:
            lines[-1] += ' ;'
            lines.append('    ' + UNIT_LONG[c['unit']])
        blocks.append('\n'.join(lines))
    return '\n  ] , [\n'.join(blocks)


def _ttl_region(text):
    first, last = C[0]['port'], C[-1]['port']
    a = text.index('    a lv2:InputPort , lv2:ControlPort ; lv2:index %d ;' % first)
    b = text.index('lv2:index %d ;' % (last + 1))
    b = text.rindex('\n  ] , [', a, b)
    return a, b


# ---- src/engine.cpp: kCc ----
def engine_cc():
    rows = []
    for c in C:
        row = '  {%d, %d, %s, %s, %s, %s},' % (c['port'], c['cc'], _cf(c['lo']), _cf(c['hi']),
                                             str(c['fine']).lower(), str(c['instant']).lower())
        note = _cc_name(c) + {'buffer': ' (ms)'}.get(c['sym'], '') + (' (momentary)' if c['kind'] == 'momentary' else '')
        rows.append(row.ljust(44) + '// ' + note)
    return 'constexpr int kNumCc = %d, kResyncCc = 26;\nconstexpr CcMap kCc[kNumCc] = {\n%s\n};' % (len(C), '\n'.join(rows))


# ---- bela/RicocheT3K/R3kControls.h: enum + kCtlInfo ----
def gem_enum():
    return 'enum Ctl { %s, kNumCtl };' % ', '.join(ENUM)


def gem_info():
    rows = []
    for c in C:
        row = '  {"%s", %s, %s, %s, %s, %s},' % (c['short'], _cf(c['lo']), _cf(c['hi']), _cf(c['default']), _cf(c['grid']),
                                                str(c['kind'] in ('toggle', 'momentary')).lower())
        if c['sym'] == 'buffer':
            row += '  // ms'
        rows.append(row)
    return 'constexpr CtlInfo kCtlInfo[kNumCtl] = {\n%s\n};' % '\n'.join(rows)


# ---- bela/RicocheT3K/R3kMidiMap.h: kCcInfo ----
def gem_cc():
    rows = []
    for c in C:
        row = '  {%d, %s, %s},' % (c['cc'], str(c['fine']).lower(), str(c['instant']).lower())
        extra = '(+%d LSB)' % (c['cc'] + 32) if c['fine'] else ('(momentary)' if c['kind'] == 'momentary' else '')
        note = _cc_name(c).ljust(13) + extra if extra else _cc_name(c)
        rows.append(row.ljust(23) + '// ' + note)
    return 'constexpr CcInfo kCcInfo[kNumCtl] = {\n%s\n};' % '\n'.join(rows)


# ---- manual: the MIDI CC table (3 columns, filled top to bottom) ----
def manual_cc_table():
    n = len(C)
    per = (n + 2) // 3
    cols = [C[i * per:(i + 1) * per] for i in range(3)]
    head = '<tr><th>Control</th><th>CC</th><th>Control</th><th>CC</th><th>Control</th><th>CC</th></tr>'
    rows = [head]
    for r in range(per):
        cells = ''
        for col in cols:
            if r < len(col):
                c = col[r]
                cc = '%d + %d' % (c['cc'], c['cc'] + 32) if c['fine'] else '%d' % c['cc']
                cells += '<td>%s</td><td>%s</td>' % (c['label'], cc)
        rows.append('<tr>%s</tr>' % cells)
    return '\n'.join(rows)


def manual_subs():
    """Placeholders for tools/manual.py: @@CC_TABLE@@ and @@RANGE_<symbol>@@."""
    subs = {'@@CC_TABLE@@': manual_cc_table()}
    for c in C:
        subs['@@RANGE_%s@@' % c['sym'].upper()] = c['range']
    return subs


def _swap(text, start_pat, gen, path):
    """Replace the region that starts at start_pat (regex, at a line start) and ends at the next '\n};'."""
    m = re.search(start_pat, text, re.M)
    if not m:
        sys.exit(f'{path}: cannot find {start_pat!r}')
    end = text.index('\n};', m.start()) + 3
    return text[:m.start()] + gen + text[end:]


def regen():
    """{path: new text} for every source file that carries a copy of the table."""
    out = {}
    p = ROOT / 'src' / 'lv2' / 'ricochet3k.ttl'
    t = p.read_text()
    a, b = _ttl_region(t)
    out[p] = t[:a] + ttl_ports() + t[b:]

    p = ROOT / 'src' / 'engine.cpp'
    out[p] = _swap(p.read_text(), r'^constexpr int kNumCc = ', engine_cc(), p)

    p = ROOT / 'bela' / 'RicocheT3K' / 'R3kControls.h'
    t = re.sub(r'^enum Ctl \{.*\};$', gem_enum(), p.read_text(), count=1, flags=re.M)
    out[p] = _swap(t, r'^constexpr CtlInfo kCtlInfo\[', gem_info(), p)

    p = ROOT / 'bela' / 'RicocheT3K' / 'R3kMidiMap.h'
    out[p] = _swap(p.read_text(), r'^constexpr CcInfo kCcInfo\[', gem_cc(), p)
    return out

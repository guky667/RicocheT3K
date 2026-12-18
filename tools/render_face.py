"""Renders the pedal face from src/modgui with every control at its default, the way mod-ui draws it.

Usage:
  python3 tools/render_face.py            write build/face.png (2x) for a look
  python3 tools/render_face.py --update   also refresh images/face.png, the modgui screenshot and
                                          thumbnail in src/modgui, and src/manual/shot.jpg
Pass key=value pairs to render other control values, e.g. glide=1 mix=50 pitch2=12.
  python3 tools/render_face.py --lab      the RicocheT3K Lab face (src/lab/modgui); with --update it refreshes
                                          lab/face.png and the lab screenshot + thumbnail
Needs Google Chrome or Chromium (set CHROME), rdflib and Pillow.
"""
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys

import rdflib
from PIL import Image

ROOT = pathlib.Path(__file__).resolve().parent.parent
LAB = '--lab' in sys.argv  # RicocheT3K Lab: src/lab/modgui, lab/ricochet3klab.ttl (from tools/build_lab.py)
GUI = ROOT / 'src' / ('lab/modgui' if LAB else 'modgui')
STEM = 'ricochet3klab' if LAB else 'ricochet3k'
TTL = ROOT / 'lab' / 'ricochet3klab.ttl' if LAB else ROOT / 'src' / 'lv2' / 'ricochet3k.ttl'
BUILD = ROOT / 'build' / 'lab' if LAB else ROOT / 'build'
W, H = (320, 606) if LAB else (320, 580)
FRAMES, KNOB = 65, 60  # knob sprite: 65 frames, drawn 60 px wide
LV2 = rdflib.Namespace('http://lv2plug.in/ns/lv2core#')
UNITS = rdflib.Namespace('http://lv2plug.in/ns/extensions/units#')


def ports():
    g = rdflib.Graph().parse(TTL, format='turtle')
    out = {}
    for p in g.subjects(LV2['symbol'], None):
        if g.value(p, LV2['default']) is None:
            continue
        unit = g.value(p, UNITS.unit)
        render = g.value(unit, UNITS.render) if isinstance(unit, rdflib.BNode) else None
        out[str(g.value(p, LV2.symbol))] = dict(
            lo=float(g.value(p, LV2.minimum)), hi=float(g.value(p, LV2.maximum)), val=float(g.value(p, LV2['default'])),
            integer=(p, LV2.portProperty, LV2.integer) in g,
            unit=None if isinstance(unit, rdflib.BNode) or unit is None else str(unit).split('#')[-1],
            render=None if render is None else str(render),
            points={float(g.value(s, rdflib.RDF.value)): str(g.value(s, rdflib.RDFS.label)) for s in g.objects(p, LV2.scalePoint)})
    return out


def shown(p):
    """The value text mod-ui puts under a knob."""
    v = p['val']
    if p['points']:
        return p['points'].get(v, '')
    if p['render']:
        return p['render'] % v
    if p['unit'] == 'ms':
        return '%.2f ms' % v
    if p['unit'] == 'pc':
        return ('%d%%' % v) if p['integer'] else ('%.2f%%' % v)
    return '%g' % v


def page(ps):
    html = (GUI / f'icon-{STEM}.html').read_text().replace('{{{cns}}}', '').replace('{{{ns}}}', '')
    html = re.sub(r'\{\{#effect.*?\{\{/effect[^}]*\}\}', '', html)
    css = (GUI / f'stylesheet-{STEM}.css').read_text().replace('{{{cns}}}', '').replace('{{{ns}}}', '').replace('/resources/', '')
    js = (GUI / f'script-{STEM}.js').read_text()
    knobs = {s: [round((p['val'] - p['lo']) / (p['hi'] - p['lo']) * (FRAMES - 1)), shown(p)] for s, p in ps.items()}
    start = [{'symbol': s, 'value': p['val']} for s, p in ps.items()]
    return f'''<!doctype html><html><head><style>body{{margin:0;background:rgb(22,24,28);font-family:sans-serif}}{css}</style></head>
<body><div class="mod-pedal" id="face" style="display:inline-block">{html}</div><script>
var F=({js});var root=document.getElementById('face');var errs=[];
try {{ F({{type:'start',icon:[root],ports:{json.dumps(start)}}},{{set_port_value:function(){{}}}}); }} catch(e) {{ errs.push(e.message); }}
var K={json.dumps(knobs)};
for (var k in K) {{
  var el=root.querySelector('.r3k-k[mod-port-symbol="'+k+'"]'); if (el) el.style.backgroundPosition=(-K[k][0]*{KNOB})+'px 0';
  var vi=root.querySelector('i[mod-role="input-control-value"][mod-port-symbol="'+k+'"]'); if (vi) vi.textContent=K[k][1];
}}
document.title='ERRS['+errs.join('|')+']';
</script></body></html>'''


def chrome():
    for c in (os.environ.get('CHROME'), 'google-chrome', 'chromium', 'chromium-browser'):
        if c and shutil.which(c):
            return shutil.which(c)
    sys.exit('Chrome or Chromium not found (set CHROME)')


def main(args):
    ps = ports()
    for a in args:
        if '=' in a and not a.startswith('--'):
            k, v = a.split('=', 1)
            ps[k]['val'] = float(v)
    BUILD.mkdir(parents=True, exist_ok=True)
    for f in (f'{STEM}-knob.png', f'{STEM}-fs.png'):
        shutil.copy(GUI / f, BUILD / f)
    (BUILD / 'face.html').write_text(page(ps))
    shot = BUILD / 'face.png'
    base = [chrome(), '--headless=new', '--no-sandbox', '--disable-gpu', '--hide-scrollbars', '--virtual-time-budget=2000']
    subprocess.run(base + [f'--window-size={W},{H}', '--force-device-scale-factor=2', f'--screenshot={shot}',
                           (BUILD / 'face.html').as_uri()], check=True, capture_output=True)
    title = subprocess.run(base + ['--dump-dom', (BUILD / 'face.html').as_uri()], capture_output=True, text=True).stdout
    errs = re.search(r'<title>ERRS\[(.*?)\]</title>', title)
    if errs and errs.group(1):
        sys.exit(f'modgui script error: {errs.group(1)}')
    print(f'wrote {shot.relative_to(ROOT)}')
    if '--update' in args and LAB:
        big = Image.open(shot).convert('RGB')
        big.save(ROOT / 'lab' / 'face.png')
        small = big.resize((W, H), Image.LANCZOS)
        small.quantize(256).save(GUI / f'screenshot-{STEM}.png', optimize=True)
        small.resize((35, 66), Image.LANCZOS).quantize(256).save(GUI / f'thumbnail-{STEM}.png', optimize=True)
        print('updated lab/face.png and the lab modgui screenshot + thumbnail')
    elif '--update' in args:
        big = Image.open(shot).convert('RGB')
        big.save(ROOT / 'images' / 'face.png')
        small = big.resize((W, H), Image.LANCZOS)
        small.quantize(256).save(GUI / 'screenshot-ricochet3k.png', optimize=True)
        small.resize((35, 64), Image.LANCZOS).quantize(256).save(GUI / 'thumbnail-ricochet3k.png', optimize=True)
        big.resize((300, 544), Image.LANCZOS).save(ROOT / 'src' / 'manual' / 'shot.jpg', quality=90)
        print('updated images/face.png, src/modgui screenshot + thumbnail, src/manual/shot.jpg')


if __name__ == '__main__':
    main(sys.argv[1:])

"""Builds the manual: src/manual/manual.tmpl.html -> build/manual.html -> docs/RicocheT3K-manual.pdf.

The version comes from src/lv2/ricochet3k.ttl, the presets table from src/lv2/presets.ttl and the
Range column + MIDI CC table from src/controls.py,
so neither is typed twice. Run python3 tools/build.py afterwards to embed the new PDF.

Usage: python3 tools/manual.py [--html-only]
Needs Google Chrome or Chromium (set CHROME to its path if it isn't on PATH).
"""
import base64
import os
import pathlib
import re
import shutil
import subprocess
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import controls_gen  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = ROOT / 'src'
BUILD = ROOT / 'build'


def b64(path):
    return base64.b64encode(path.read_bytes()).decode()


def version():
    ttl = (SRC / 'lv2' / 'ricochet3k.ttl').read_text()
    minor = re.search(r'lv2:minorVersion (\d+)', ttl).group(1)
    micro = re.search(r'lv2:microVersion (\d+)', ttl).group(1)
    return f'{minor}.{micro}'


def presets():
    """(label, {symbol: value}) in file order."""
    ttl = (SRC / 'lv2' / 'presets.ttl').read_text()
    out = []
    for block in re.split(r'\n(?=<urn:)', ttl)[1:]:
        label = re.search(r'rdfs:label "([^"]*)"', block).group(1)
        vals = {s: float(v) for s, v in re.findall(r'lv2:symbol "(\w+)" ; pset:value (-?[\d.]+)', block)}
        out.append((label, vals))
    return out


# Glide curve examples drawn as small SVGs (same curve as the plugin: k = 1 + 3|c|)
def fwd(t, c):
    k = 1 + 3 * min(1, abs(c))
    return 1 - (1 - t) ** k if c > 0 else (t ** k if c < 0 else t)


def mini(c):
    w, h = 120, 70
    d = ' '.join('%s%.1f %.1f' % ('L' if i else 'M', 6 + i / 60 * (w - 12), h - 6 - fwd(i / 60, c) * (h - 12)) for i in range(61))
    return ('<svg viewBox="0 0 %d %d" width="%d" height="%d"><line x1="6" y1="%d" x2="%d" y2="%d" stroke="#ccc"/>'
            '<line x1="6" y1="%d" x2="%d" y2="6" stroke="#999" stroke-dasharray="3 3"/>'
            '<path d="%s" fill="none" stroke="#a6740c" stroke-width="2.5"/></svg>') % (w, h, w, h, h - 6, w - 6, h - 6, h - 6, w - 6, d)


EXAMPLES = [(-100, 'Dive bomb', 'Hangs near the original note, then snaps to the target.'),
            (-50, 'Lazy start', 'Gentle start that speeds up toward the end.'),
            (0, 'Even sweep', 'Constant speed. The plain glide.'),
            (50, 'Quick lift', 'Jumps ahead early, then eases into the note.'),
            (100, 'Whammy snap', 'Most of the move happens at once, then it settles.')]
COLUMNS = ['pitch', 'mix', 'pitch2', 'step', 'glide', 'rise', 'curve', 'fall', 'tone', 'buffer']


def sign(x):
    return '+' if x > 0 else ('&minus;' if x < 0 else '')


def cell(v, k):
    x = v[k]
    if k in ('pitch', 'pitch2'): return sign(x) + '%g st' % abs(x)
    if k == 'mix': return '%g%%' % x
    if k == 'step': return 'STEP' if x else 'FLOAT'
    if k == 'glide': return 'GLIDE' if x else 'ACTIVE'
    if k in ('rise', 'fall'): return '%g ms' % x
    if k == 'curve': return sign(x) + '%g%%' % abs(x)
    if k == 'tone': return '%g Hz' % x
    if k == 'buffer': return f'{int(x)} ms'


def html():
    curves = ''.join('<div class="cv">%s<b>%s%d%%</b><span class="t">%s</span><span>%s</span></div>'
                     % (mini(c / 100), sign(c), abs(c), t, d) for c, t, d in EXAMPLES)
    rows = ''.join('<tr><td><b>%s</b></td>%s</tr>' % (label, ''.join('<td>%s</td>' % cell(v, k) for k in COLUMNS))
                   for label, v in presets())
    subs = {
        '@@VERSION@@': version(),
        '@@SHOT@@': b64(SRC / 'manual' / 'shot.jpg'),
        '@@CURVES@@': curves,
        '@@ROWS@@': rows,
        '@@DW_SHIFT@@': b64(ROOT / 'images' / 'dwarf-page1-shift.jpg'),
        '@@DW_BUFFER@@': b64(ROOT / 'images' / 'dwarf-page1-tone-buffer.jpg'),
        '@@DW_GLIDE@@': b64(ROOT / 'images' / 'dwarf-page2-glide.jpg'),
    }
    subs.update(controls_gen.manual_subs())
    page = (SRC / 'manual' / 'manual.tmpl.html').read_text()
    for k, v in subs.items():
        page = page.replace(k, v)
    left = re.findall(r'@@\w+@@', page)
    if left:
        sys.exit(f'unfilled placeholders: {left}')
    return page


def chrome():
    for c in (os.environ.get('CHROME'), 'google-chrome', 'chromium', 'chromium-browser'):
        if c and shutil.which(c):
            return shutil.which(c)
    sys.exit('Chrome or Chromium not found (set CHROME)')


if __name__ == '__main__':
    BUILD.mkdir(exist_ok=True)
    out = BUILD / 'manual.html'
    out.write_text(html())
    print(f'wrote {out.relative_to(ROOT)} (version {version()})')
    if '--html-only' not in sys.argv:
        pdf = ROOT / 'docs' / 'RicocheT3K-manual.pdf'
        subprocess.run([chrome(), '--headless=new', '--no-sandbox', '--disable-gpu', '--no-pdf-header-footer',
                        f'--print-to-pdf={pdf}', out.as_uri()], check=True, capture_output=True)
        print(f'wrote {pdf.relative_to(ROOT)}')

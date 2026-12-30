"""Assembles ricochet3k.mk from src/ (and the manual PDF in docs/).

First it refreshes every copy of the control table (src/controls.py, see tools/controls_gen.py):
the control ports in src/lv2/ricochet3k.ttl and kCc in src/engine.cpp.

Usage:
  python3 tools/build.py          write ricochet3k.mk
  python3 tools/build.py --check  exit 1 if it is out of date with src/
  python3 tools/build.py --split  (one-off) refill src/ from the current ricochet3k.mk

Text blocks are copied verbatim. Binary blocks are base64 with 76-character lines.
The recipe is make: a single '$' in any text block would be eaten, so it is refused.
"""
import base64
import pathlib
import re
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import controls_gen  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parent.parent
TEMPLATE = ROOT / 'src' / 'recipe.mk.in'
MK = ROOT / 'ricochet3k.mk'

# define block -> file (text) ; *_B64 blocks hold the file base64-encoded
BLOCKS = {
    'CPP': 'src/engine.cpp',
    'MANIFEST_TTL': 'src/lv2/manifest.ttl',
    'PRESETS_TTL': 'src/lv2/presets.ttl',
    'PLUGIN_TTL': 'src/lv2/ricochet3k.ttl',
    'MODGUI_TTL': 'src/lv2/modgui.ttl',
    'MODGUI_HTML': 'src/modgui/icon-ricochet3k.html',
    'MODGUI_CSS': 'src/modgui/stylesheet-ricochet3k.css',
    'MODGUI_JS': 'src/modgui/script-ricochet3k.js',
    'SCREENSHOT_B64': 'src/modgui/screenshot-ricochet3k.png',
    'THUMBNAIL_B64': 'src/modgui/thumbnail-ricochet3k.png',
    'KNOB_SVG': 'src/modgui/ricochet3k-knob.svg',
    'FS_B64': 'src/modgui/ricochet3k-fs.png',
    'MANUAL_B64': 'docs/RicocheT3K-manual.pdf',
}
DEFINE = r'^define RICOCHET3K_{}\n(.*?)\nendef'


def body(name, path):
    if name.endswith('_B64'):
        return base64.encodebytes(path.read_bytes()).decode().rstrip('\n')
    text = path.read_text().rstrip('\n')
    if '$' in text.replace('$$', ''):
        sys.exit(f'{path}: a single $ would be eaten by make')
    return text


def build():
    mk = TEMPLATE.read_text()
    for name, rel in BLOCKS.items():
        marker = f'@@{name}@@'
        if mk.count(marker) != 1:
            sys.exit(f'template must contain {marker} exactly once')
        mk = mk.replace(marker, body(name, ROOT / rel))
    return mk


def split():
    mk = MK.read_text()
    for name, rel in BLOCKS.items():
        m = re.search(DEFINE.format(name), mk, re.S | re.M)
        path = ROOT / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        if name.endswith('_B64'):
            path.write_bytes(base64.b64decode(''.join(m.group(1).split())))
        else:
            path.write_text(m.group(1) + '\n')
        mk = mk[:m.start(1)] + f'@@{name}@@' + mk[m.end(1):]
    TEMPLATE.write_text(mk)


if __name__ == '__main__':
    arg = sys.argv[1] if len(sys.argv) > 1 else ''
    if arg == '--split':
        split()
    elif arg == '--check':
        for path, text in controls_gen.regen().items():
            if path.read_text() != text:
                sys.exit(f'{path.relative_to(ROOT)} differs from src/controls.py: edit the table, then run python3 tools/build.py')
        if build() != MK.read_text():
            sys.exit('ricochet3k.mk is out of date: run python3 tools/build.py and commit the result')
        print('ricochet3k.mk is up to date with src/')
    else:
        for path, text in controls_gen.regen().items():
            if path.read_text() != text:
                path.write_text(text)
                print(f'updated {path.relative_to(ROOT)} from src/controls.py')
        MK.write_text(build())
        print(f'wrote {MK.name}')

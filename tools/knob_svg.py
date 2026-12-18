"""Writes src/modgui/ricochet3k-knob.svg: the knob film strip (65 frames of 128 px, left to right).

Matte black body, violet value ring, green pointer (guky667 colours). Plain SVG text, so it goes into
the recipe without base64 and stays sharp at any zoom. Run it again after changing the look.
"""
import math
import pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent
N, S = 65, 128
VIOLET, GREEN = '#7d6bff', '#97ff38'
A0, A1 = 135.0, 405.0          # degrees clockwise from 3 o'clock: 7:30 to 4:30
R_ARC, W_ARC, R_BODY = 60.2, 5.8, 46.0
C = S / 2


def pt(r, deg):
    t = math.radians(deg)
    return C + r * math.cos(t), C + r * math.sin(t)


def arc(a, b):
    (x0, y0), (x1, y1) = pt(R_ARC, a), pt(R_ARC, b)
    return f'M{x0:.1f} {y0:.1f}A{R_ARC} {R_ARC} 0 {1 if b - a > 180 else 0} 1 {x1:.1f} {y1:.1f}'


ticks = ''.join(f'M{pt(R_BODY * .9, k * 10)[0]:.1f} {pt(R_BODY * .9, k * 10)[1]:.1f}L{pt(R_BODY * .99, k * 10)[0]:.1f} {pt(R_BODY * .99, k * 10)[1]:.1f}' for k in range(36))
defs = f'''<defs>
<radialGradient id="sh" cx=".5" cy=".5" r=".5"><stop offset=".55" stop-color="#000" stop-opacity=".6"/><stop offset="1" stop-color="#000" stop-opacity="0"/></radialGradient>
<radialGradient id="bd" cx=".5" cy=".38" r=".62"><stop offset="0" stop-color="#34353a"/><stop offset="1" stop-color="#111114"/></radialGradient>
<g id="k">
<path d="{arc(A0, A1)}" fill="none" stroke="#fff" stroke-opacity=".11" stroke-width="{W_ARC}"/>
<ellipse cx="{C}" cy="{C + 3}" rx="{R_BODY + 5}" ry="{R_BODY + 6}" fill="url(#sh)"/>
<circle cx="{C}" cy="{C}" r="{R_BODY}" fill="url(#bd)" stroke="#46484f" stroke-width="1"/>
<path d="{ticks}" stroke="#08080a" stroke-width="1.3"/>
</g></defs>'''
frames = []
for i in range(N):
    ang = A0 + (A1 - A0) * i / (N - 1)
    (x1, y1), (x2, y2) = pt(R_BODY * .25, ang), pt(R_BODY * .82, ang)
    ln = f'x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}"'
    val = f'<path d="{arc(A0, ang)}" fill="none" stroke="{VIOLET}" stroke-width="{W_ARC}"/>' if i else ''
    frames.append(f'<g transform="translate({i * S})"><use xlink:href="#k"/>{val}'
                  f'<line {ln} stroke="{GREEN}" stroke-opacity=".3" stroke-width="8" stroke-linecap="round"/>'
                  f'<line {ln} stroke="{GREEN}" stroke-width="4.5" stroke-linecap="round"/></g>')
svg = (f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
       f'width="{S * N}" height="{S}" viewBox="0 0 {S * N} {S}">\n{defs}\n' + '\n'.join(frames) + '\n</svg>\n')
out = ROOT / 'src' / 'modgui' / 'ricochet3k-knob.svg'
out.write_text(svg)
print(f'wrote {out.relative_to(ROOT)} ({len(svg) // 1024} KB)')

"""Draws the lab knob sprite (65 frames, 128 px): matte black body, violet value arc, green pointer."""
import math
import pathlib
from PIL import Image, ImageDraw, ImageFilter

ROOT = pathlib.Path(__file__).resolve().parent.parent
N, S, SS = 65, 128, 4
V, G = (125, 107, 255), (151, 255, 56)


def frame(i):
    s = S * SS
    im = Image.new('RGBA', (s, s), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    c = s / 2
    a0, a1 = 135, 405  # PIL degrees, clockwise from 3 o'clock: 7:30 -> 4:30
    ang = a0 + (a1 - a0) * i / (N - 1)
    r_arc, w_arc = s * 0.47, int(s * 0.045)
    box = [c - r_arc, c - r_arc, c + r_arc, c + r_arc]
    d.arc(box, a0, a1, fill=(255, 255, 255, 28), width=w_arc)
    if i > 0:
        d.arc(box, a0, ang, fill=V + (255,), width=w_arc)
    # shadow + body
    sh = Image.new('RGBA', (s, s), (0, 0, 0, 0))
    ImageDraw.Draw(sh).ellipse([c - s * .37, c - s * .35, c + s * .37, c + s * .39], fill=(0, 0, 0, 170))
    im = Image.alpha_composite(im, sh.filter(ImageFilter.GaussianBlur(s * .025)))
    d = ImageDraw.Draw(im)
    rb = s * 0.36
    for k in range(40):  # soft radial shading, light from the top
        t = k / 39
        r = rb * (1 - t * 0.98)
        g = int(18 + 30 * t)
        d.ellipse([c - r, c - r - t * s * .02, c + r, c + r - t * s * .02], fill=(g, g, g + 4, 255))
    d.ellipse([c - rb, c - rb, c + rb, c + rb], outline=(70, 72, 80, 255), width=int(s * .008))
    # knurled edge ticks
    for k in range(36):
        t = math.radians(k * 10)
        x1, y1 = c + math.cos(t) * rb * .9, c + math.sin(t) * rb * .9
        x2, y2 = c + math.cos(t) * rb * .99, c + math.sin(t) * rb * .99
        d.line([x1, y1, x2, y2], fill=(8, 8, 10, 255), width=int(s * .01))
    # pointer
    t = math.radians(ang)
    x1, y1 = c + math.cos(t) * rb * .25, c + math.sin(t) * rb * .25
    x2, y2 = c + math.cos(t) * rb * .82, c + math.sin(t) * rb * .82
    glow = Image.new('RGBA', (s, s), (0, 0, 0, 0))
    ImageDraw.Draw(glow).line([x1, y1, x2, y2], fill=G + (150,), width=int(s * .06))
    im = Image.alpha_composite(im, glow.filter(ImageFilter.GaussianBlur(s * .02)))
    d = ImageDraw.Draw(im)
    d.line([x1, y1, x2, y2], fill=G + (255,), width=int(s * .035))
    return im.resize((S, S), Image.LANCZOS)


sprite = Image.new('RGBA', (S * N, S), (0, 0, 0, 0))
for i in range(N):
    sprite.paste(frame(i), (i * S, 0))
out = ROOT / 'src' / 'lab' / 'modgui' / 'ricochet3klab-knob.png'
sprite.save(out, optimize=True)
print(out, out.stat().st_size)

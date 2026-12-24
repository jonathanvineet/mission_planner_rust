#!/usr/bin/env python3
"""Generate the Mission Planner RS application icon in every format the installers need.

The design is original: a dark rounded tile, a green compass ring with cardinal ticks, an orange
flight path through three waypoints, and a white vehicle arrow in the middle. The same geometry
is written as SVG (for Linux hicolor/scalable) and rasterised with Pillow, so no SVG renderer
is required.

Outputs (next to this script, in out/):
  icon.svg, icon-{16..1024}.png, icon.ico (16-256), icon.icns (16-1024)
and copies icon-256.png to crates/mp-app/assets/icon-256.png for the window icon.

Usage:  python3 packaging/icon/make_icons.py      (needs Pillow: pip install pillow)
"""

from __future__ import annotations

import math
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
ROOT = HERE.parent.parent
APP_ASSET = ROOT / "crates" / "mp-app" / "assets" / "icon-256.png"

# Geometry on a 1024x1024 canvas.
TILE = (64, 64, 960, 960)
TILE_RADIUS = 200
BG = "#16222b"
BG_EDGE = "#2b3d49"
GREEN = "#5fb83a"
ORANGE = "#f2a33a"
WHITE = "#f4f6f7"
INK = "#0b1218"
CENTER = (512, 512)
RING_R = 330
RING_W = 40
PATH = [(232, 742), (392, 566), (648, 654), (790, 300)]
WP_R = 38
ARROW = [(512, 300), (648, 690), (512, 606), (376, 690)]
SIZES = [16, 24, 32, 48, 64, 128, 256, 512, 1024]


def ticks():
    """Cardinal tick marks on the ring: (x1, y1, x2, y2)."""
    out = []
    for deg in (0, 90, 180, 270):
        a = math.radians(deg)
        r1, r2 = RING_R + RING_W / 2 + 10, RING_R + RING_W / 2 + 70
        out.append((CENTER[0] + r1 * math.sin(a), CENTER[1] - r1 * math.cos(a), CENTER[0] + r2 * math.sin(a), CENTER[1] - r2 * math.cos(a)))
    return out


def svg() -> str:
    x0, y0, x1, y1 = TILE
    parts = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1024 1024" width="1024" height="1024">',
        f'  <rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" rx="{TILE_RADIUS}" fill="{BG}" stroke="{BG_EDGE}" stroke-width="12"/>',
        f'  <circle cx="{CENTER[0]}" cy="{CENTER[1]}" r="{RING_R}" fill="none" stroke="{GREEN}" stroke-width="{RING_W}"/>',
    ]
    for (a, b, c, d) in ticks():
        parts.append(f'  <line x1="{a:.1f}" y1="{b:.1f}" x2="{c:.1f}" y2="{d:.1f}" stroke="{GREEN}" stroke-width="28" stroke-linecap="round"/>')
    pts = " ".join(f"{x},{y}" for x, y in PATH)
    parts.append(f'  <polyline points="{pts}" fill="none" stroke="{ORANGE}" stroke-width="26" stroke-linecap="round" stroke-linejoin="round"/>')
    for (x, y) in PATH[1:]:
        parts.append(f'  <circle cx="{x}" cy="{y}" r="{WP_R}" fill="{ORANGE}" stroke="{WHITE}" stroke-width="10"/>')
    apts = " ".join(f"{x},{y}" for x, y in ARROW)
    parts.append(f'  <polygon points="{apts}" fill="{WHITE}" stroke="{INK}" stroke-width="14" stroke-linejoin="round"/>')
    parts.append("</svg>")
    return "\n".join(parts) + "\n"


def render(size: int):
    from PIL import Image, ImageDraw

    ss = 4 if size < 512 else 2
    n = size * ss
    k = n / 1024.0

    def s(v):
        return v * k

    img = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    x0, y0, x1, y1 = TILE
    d.rounded_rectangle([s(x0), s(y0), s(x1), s(y1)], radius=s(TILE_RADIUS), fill=BG, outline=BG_EDGE, width=max(1, round(s(12))))
    cx, cy = s(CENTER[0]), s(CENTER[1])
    r_out, r_in = s(RING_R + RING_W / 2), s(RING_R - RING_W / 2)
    d.ellipse([cx - r_out, cy - r_out, cx + r_out, cy + r_out], fill=GREEN)
    d.ellipse([cx - r_in, cy - r_in, cx + r_in, cy + r_in], fill=BG)
    for (a, b, c, e) in ticks():
        w = s(28)
        d.line([s(a), s(b), s(c), s(e)], fill=GREEN, width=round(w))
        for (px, py) in ((a, b), (c, e)):
            d.ellipse([s(px) - w / 2, s(py) - w / 2, s(px) + w / 2, s(py) + w / 2], fill=GREEN)
    w = s(26)
    d.line([(s(x), s(y)) for x, y in PATH], fill=ORANGE, width=round(w), joint="curve")
    for (x, y) in PATH:
        d.ellipse([s(x) - w / 2, s(y) - w / 2, s(x) + w / 2, s(y) + w / 2], fill=ORANGE)
    for (x, y) in PATH[1:]:
        r = s(WP_R)
        d.ellipse([s(x) - r, s(y) - r, s(x) + r, s(y) + r], fill=ORANGE, outline=WHITE, width=max(1, round(s(10))))
    d.polygon([(s(x), s(y)) for x, y in ARROW], fill=WHITE, outline=INK, width=max(1, round(s(14))))
    return img.resize((size, size), Image.LANCZOS)


def main() -> int:
    try:
        import PIL  # noqa: F401
    except ImportError:
        print("Pillow is required: pip install pillow", file=sys.stderr)
        return 1
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "icon.svg").write_text(svg())
    images = {}
    for size in SIZES:
        im = render(size)
        im.save(OUT / f"icon-{size}.png", optimize=True)
        images[size] = im
    images[256].save(OUT / "icon.ico", sizes=[(s, s) for s in (16, 24, 32, 48, 64, 128, 256)])
    images[1024].save(OUT / "icon.icns", sizes=[(s, s) for s in (16, 32, 64, 128, 256, 512, 1024)])
    APP_ASSET.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(OUT / "icon-256.png", APP_ASSET)
    print(f"wrote {len(SIZES)} PNGs, icon.svg, icon.ico, icon.icns to {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

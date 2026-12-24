"""Render the README grid from verified simulator commands. Requires Pillow."""
import json
import math
import sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont, GifImagePlugin
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gallery import ROOT, replay

HEADINGS = ("Rearrangement", "Multiple goals", "Movable obstacles", "Narrow passages")
# Body, goal fill, outline. Only assigned objects consume a color.
COLORS = [
    ("#74b6ff", "#dcecff", "#1458b5"),
    ("#ffb357", "#ffead2", "#af4a09"),
    ("#bf96f5", "#f1e4ff", "#7134b2"),
    ("#ff859f", "#ffe1ea", "#ad2051"),
]
GRAY = ("#c2cbd2", None, "#657786")
WALL = "#32485c"
CELL_W, CELL_H, HEADER, MARGIN = 296, 182, 60, 12
WIDTH, HEIGHT = CELL_W * 4 + 2 * MARGIN, CELL_H * 6 + HEADER + MARGIN
S = 2
FRAMES = 168


def plot(draw, trace, index, progress):
    scene, frames = trace["initial"], trace["frames"]
    w, h = scene["size"]
    scale = S * min((CELL_W - 14) / w, (CELL_H - 12) / h)
    cx = (MARGIN + (index % 4 + 0.5) * CELL_W) * S
    cy = (HEADER + (index // 4 + 0.5) * CELL_H) * S

    def xy(x, y):
        return (round(cx + (x - w / 2) * scale), round(cy + (h / 2 - y) * scale))

    t = round(progress * (len(frames) - 1))
    f = frames[t]
    draw.rectangle([xy(0, h), xy(w, 0)], fill="#f4f7fa", outline=WALL, width=3)
    for poly in scene["walls"]:
        draw.polygon([xy(*p) for p in poly], fill=WALL)
    colors = iter(COLORS)
    bodies = [(o, next(colors) if o["goal"] else GRAY) for o in scene["objects"]]
    outlines = []
    for obj, (fill, tint, outline) in bodies:
        g = obj["goal"]
        if not g:
            continue
        x, y = g["center"]
        if g["kind"] == "circle":
            r = g["radius"]
            path = [
                xy(x + r * math.cos(a), y + r * math.sin(a))
                for a in np.arange(0, math.tau, math.pi / 32)
            ]
        else:
            a, b = g["half"]
            path = [
                xy(x - a, y - b),
                xy(x + a, y - b),
                xy(x + a, y + b),
                xy(x - a, y + b),
            ]
        draw.polygon(path, fill=tint)
        outlines.append((path + [path[0]], outline))

    trail = [xy(*s[0]) for s in frames[max(0, t - 18) : t + 1]]
    draw.line(trail, fill="#62ab9e", width=3)
    for (o, (fill, _, ink)), (x, y, a) in zip(bodies, f[1:]):
        c, s = math.cos(a), math.sin(a)
        polys = [
            [xy(x + c * u - s * v, y + s * u + c * v) for u, v in part]
            for part in o["parts"]
        ]
        for p in polys:
            draw.line(p + [p[0]], fill=ink, width=5, joint="curve")
        for p in polys:
            draw.polygon(p, fill=fill)
    for path, ink in outlines:
        length = 0
        for (x, y), (u, v) in zip(path, path[1:]):
            d = math.hypot(u - x, v - y)
            if not d:
                continue
            a = -(length % 13)
            while a < d:
                if a + 7 > 0:
                    draw.line(
                        [
                            (x + (u - x) * q / d, y + (v - y) * q / d)
                            for q in (max(a, 0), min(a + 7, d))
                        ],
                        fill=ink,
                        width=3,
                    )
                a += 13
            length += d
    x, y = xy(*f[0])
    r = round(0.14 * scale)
    draw.ellipse(
        (x - r, y - r, x + r, y + r), fill="#06bc85", outline="#003e35", width=3
    )
    draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill="white")


def frame(traces, progress):
    im = Image.new("RGB", (WIDTH * S, HEIGHT * S), "white")
    draw = ImageDraw.Draw(im)
    font = ImageFont.truetype("DejaVuSans-Bold.ttf", S * 23)
    for col, title in enumerate(HEADINGS):
        x = (MARGIN + (col + 0.5) * CELL_W) * S
        draw.text((x, HEADER * S / 2), title, font=font, fill="#16364b", anchor="mm")
    for i, trace in enumerate(traces):
        plot(draw, trace, i, progress)
    return im.resize((WIDTH, HEIGHT), Image.Resampling.BOX)


def load():
    cases = json.loads((ROOT / "results/examples.json").read_text())
    traces = [replay(c["items"][c["showcase"]]) for c in cases if "showcase" in c]
    if len(traces) != 24 or any(r["result"] != "success" for r in traces):
        raise ValueError("Expected 24 successful rollouts")
    return traces


def main():
    traces = load()
    first = frame(traces, 0)
    palette = first.quantize(colors=200)
    palette.putpalette(palette.getpalette()[:600] + [255, 255, 255] * 56)
    # Keep a single palette. Each subsequent frame updates only changed pixels.
    with (ROOT / "docs/grid.gif").open("wb") as out:
        for chunk in GifImagePlugin.getheader(palette, info={"loop": 0})[0]:
            out.write(chunk)
        prev = None
        for i in range(FRAMES + 1):
            im = first if i == 0 else frame(traces, i / FRAMES)
            pixels = np.asarray(im.quantize(palette=palette, dither=Image.Dither.NONE))
            if 255 in pixels:
                raise ValueError("Palette slot 255 reserved for transparency")
            update = pixels if prev is None else np.where(pixels == prev, 255, pixels)
            prev = pixels
            diff = Image.fromarray(update)
            diff.putpalette(palette.getpalette())
            delay = 950 if i == 0 else 1900 if i == FRAMES else 80
            for chunk in GifImagePlugin.getdata(
                diff, duration=delay, disposal=1, transparency=255
            ):
                out.write(chunk)
        out.write(b";")


if __name__ == "__main__":
    main()

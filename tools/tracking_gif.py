"""Plot the closed-loop vision experiment in pixel and angle coordinates (Pillow 10.1+)."""
import argparse
import csv
from functools import lru_cache
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


@lru_cache(maxsize=24)
def face(size, bold):
    for name in (("DejaVuSans-Bold.ttf", "arialbd.ttf") if bold else
                 ("DejaVuSans.ttf", "arial.ttf")):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def label(draw, x, y, label_text, size, color, bold=False, align="lm"):
    draw.text((x, y), label_text, fill=color, font=face(size, bold), anchor=align)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path, help="New GIF path")
    args = parser.parse_args()
    with args.trace.open(newline="", encoding="utf-8-sig") as src:
        rows = list(csv.DictReader(src))
    images, duration = render(rows)
    with args.output.open("xb") as dst:
        images[0].save(dst, format="GIF", append_images=images[1:], loop=0,
                       save_all=True, duration=duration, optimize=True)


def palette(image):
    return image.quantize(96, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)


def render(rows):
    if len(rows) != 200 or any(r["origin"] != "simulation" for r in rows):
        raise ValueError("Expected the 200-frame vision simulation")
    navy, muted, grid = "#15263e", "#597088", "#dce5ed"
    blue, plum, green = "#1759ba", "#874499", "#007460"
    base = Image.new("RGB", (904, 400), "#fafbfd")
    pen = ImageDraw.Draw(base)
    label(pen, 24, 31, "Target reacquisition", 25, navy, True)
    label(pen, 316, 32, "SIMULATION    /    25 fps camera", 15, green, True)
    pen.rounded_rectangle((24, 68, 361, 373), 12, fill=navy)
    label(pen, 44, 94, "Marker offset from optical center", 16, "#e5f1fb", True)
    for x in range(72, 313, 40):
        pen.line((x, 128, x, 328), fill="#66849e" if x == 192 else "#29435c")
    for y in range(128, 329, 40):
        pen.line((52, y, 332, y), fill="#66849e" if y == 228 else "#29435c")
    pen.ellipse((181, 217, 203, 239), outline="#f6c983", width=2)
    label(pen, 44, 350, "Grid 20 px", 14, "#c0d9e9")
    label(pen, 384, 90, "Distance to center  /  px", 17, navy, True)
    label(pen, 384, 227, "Simulated camera angles  /  deg", 17, navy, True)
    label(pen, 726, 227, "Yaw", 15, blue, True)
    label(pen, 802, 227, "Pitch", 15, plum, True)

    def tx(row):
        return 420 + round(56 * float(row["capture_s"]))

    def point(row):
        if row["valid"] != "1":
            return None
        return (192 + 2 * float(row["du"]), 228 + 2 * float(row["dv"]))

    offsets = [point(r) for r in rows]
    distance = [math.hypot(x[0] - 192, x[1] - 228) / 2 if x else None for x in offsets]
    for s in range(9):
        x = 420 + s * 56
        pen.line((x, 114, x, 198), fill=grid)
        pen.line((x, 255, x, 347), fill=grid)
        if s % 2 == 0:
            label(pen, x, 365, f"{s} s", 14, muted, False, "mm")
    for y, name in ((115, "80"), (195, "0"), (256, "+5"), (301, "0"), (346, "-5")):
        pen.line((420, y, 868, y), fill=grid)
        label(pen, 406, y, name, 13, muted, False, "rm")
    for idx, row in enumerate(rows):
        if offsets[idx] is None:
            x = tx(row)
            pen.rectangle((x-1, 114, x+1, 198), fill="#fbe2d2")
    for series, baseline, scale, color in ((distance, 195, 1, green),
            ([float(r["truth_yaw_deg"]) for r in rows], 301, 9, blue),
            ([float(r["truth_pitch_deg"]) for r in rows], 301, 9, plum)):
        for i in range(1, len(rows)):
            start_value, end_value = series[i-1], series[i]
            if start_value is not None and end_value is not None:
                pen.line([(tx(rows[i-1]), baseline - scale * start_value),
                          (tx(rows[i]), baseline - scale * end_value)], fill=color, width=3)
    frames = []
    for i in range(1, len(rows), 2):
        img = base.copy()
        pen = ImageDraw.Draw(img)
        row = rows[i]
        label(pen, 878, 32, f"Frame {i+1:03d}    /    {float(row['capture_s']):.2f} s",
              18, navy, True, "rm")
        x = tx(row)
        for y, stop in ((111, 199), (252, 347)):
            pen.line((x, y, x, stop), fill=navy, width=2)
        if offsets[i] is None:
            label(pen, 332, 350, "Occluded", 16, "#ffb697", True, "rm")
        else:
            for j in range(max(1, i - 12), i + 1):
                if offsets[j - 1] and offsets[j]:
                    pen.line(offsets[j - 1:j + 1], fill="#66a9bb", width=2)
            u, v = offsets[i]
            pen.ellipse((u-6, v-6, u+6, v+6), fill="#52e5c1")
            label(pen, 332, 350, f"{distance[i]:.1f} px", 17, "#52e5c1", True, "rm")
        frames.append(palette(img))
    return frames, 80


if __name__ == "__main__":
    main()

"""Render KITTI 07 frames 0–99 from the fixed-lag scan_map output."""

import argparse
import csv
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

WIDTH, HEIGHT = 1000, 560
TOP, BOTTOM = 62, 454
BG, GRID, WHITE, MUTED, MAP, SCAN, PATH, BORDER = (
    "#08131f", "#112639", "#edf6ff", "#9eb6cc",
    "#5ce2d4", "#ffd166", "#ff795d", "#2a4359",
)


def font(size, style=""):
    return ImageFont.truetype(f"DejaVuSans{style}.ttf", size)


def project(points):
    """Fixed oblique view in the first scan's coordinate system."""
    x, y, z = points.T
    u = 0.955 * (y - 25) + 0.296 * (x - 3)
    v = 0.955 * (x - 3) - 0.296 * (y - 25)
    return np.column_stack((500 + 12.1 * u, 260 + 12.1 * (0.73 * v - 0.684 * z))).round().astype(int)


def world(points, pose):
    return points @ pose[:, :3].T + pose[:, 3]


def read_scan(cache, frame):
    with (cache / f"{frame:06d}.bin").open("rb") as stream:
        count, _ = np.fromfile(stream, dtype="<u4", count=2)
        return np.fromfile(stream, dtype="<f8", count=3 * int(count)).reshape(int(count), 3)


def map_layer(canvas, points):
    x, y = project(points).T
    keep = (x >= 0) & (x < WIDTH) & (y >= TOP) & (y < BOTTOM)
    # Higher returns win when several points project to the same pixel.
    height = np.clip((points[keep, 2] + 1.85) * 8 + 6, 0, 51).astype(np.uint8)
    np.maximum.at(canvas, (y[keep], x[keep]), height + 2)


def render(cache, results, output):
    poses = np.loadtxt(results / "ba.txt").reshape(-1, 3, 4)
    online = np.loadtxt(results / "ba_online.txt").reshape(-1, 3, 4)
    with (results / "ba_windows.csv").open() as stream:
        windows = list(csv.DictReader(stream))
    spans = [(int(w["first"]), int(w["last"])) for w in windows]
    if len(poses) != 100 or online.shape != poses.shape or spans != [(i, min(i+5, 99)) for i in range(0, 99, 5)]:
        raise ValueError("Expected 100 KITTI 07 poses and six-scan windows with one shared scan")
    revisions = 1000 * np.linalg.norm(poses[:, :, 3] - online[:, :, 3], axis=1)
    scans = [read_scan(cache, i) for i in range(100)]
    title, label, small, number = font(23, "-Bold"), font(16), font(14, "-Bold"), font(19, "Mono")
    ramp = np.array([[29, 51, 76], [52, 89, 125], [57, 153, 181], [84, 226, 211], [195, 254, 229]])
    heights = np.array([np.interp(np.arange(52), [0, 12, 23, 38, 51], c) for c in ramp.T]).T
    colors = np.zeros((256, 3), dtype=np.uint8)
    colors[2:54] = heights
    for k, color in enumerate([BG, GRID, WHITE, MUTED, MAP, SCAN, PATH, BORDER]):
        rgb = Image.new("RGB", (1, 1), color).getpixel((0, 0))
        colors[54 + k*24:78 + k*24] = np.linspace(colors[0], rgb, 24)
        if k < 2:
            colors[k] = rgb
    palette = Image.new("P", (WIDTH, HEIGHT))
    palette.putpalette(colors.tobytes())
    grid = ImageDraw.Draw(palette)
    for i in range(-60, 100, 10):
        for line in [[[i, -90, -1.7], [i, 130, -1.7]], [[-90, i, -1.7], [130, i, -1.7]]]:
            grid.line(project(np.array(line)).flatten().tolist(), fill=1)
    base = np.array(palette)
    frames = []
    completed = 0
    for i in range(100):
        first, last = spans[completed]
        # Freeze only the scans preceding the shared boundary pose.
        if i == last:
            for j in range(first, last):
                map_layer(base, world(scans[j], poses[j]))
            completed += 1
        start = last if i == last else first
        layer = base.copy()
        for j in range(start, i):
            map_layer(layer, world(scans[j], online[j]))
        indexed = palette.copy()
        indexed.frombytes(layer.tobytes())
        rgb = indexed.convert("RGB")
        d = ImageDraw.Draw(rgb)
        points = project(world(scans[i], online[i]))
        for offset in [(0, 0), (1, 0), (0, 1)]:
            d.point((points + offset).flatten().tolist(), fill=SCAN)
        path = np.concatenate((poses[:start], online[start:i+1]))
        line = project(path[:, :, 3]).flatten().tolist()
        if i:
            d.line(line, fill=BG, width=8)
            d.line(line, fill=PATH, width=4)
        x, y = line[-2:]
        d.ellipse((x-10, y-10, x+10, y+10), fill=BG, outline=WHITE, width=2)
        arrow = np.array([[1.2, 0, 0], [-0.55, 0.7, 0], [-0.28, 0, 0], [-0.55, -0.7, 0]])
        d.polygon(project(world(arrow, path[-1])).flatten().tolist(), fill=WHITE)
        d.rectangle((0, 0, WIDTH, TOP-1), fill=BG)
        d.rectangle((0, BOTTOM, WIDTH, HEIGHT), fill=BG)
        for row in [TOP-1, BOTTOM]:
            d.line((0, row, WIDTH, row), fill=BORDER)
        d.text((24, 30), "LiDAR SLAM", WHITE, title, anchor="lm")
        d.text((207, 30), "iSAM2 fixed lag", MAP, label, anchor="lm")
        for left, color, name in [(406, MAP, "Map"), (493, SCAN, "Current scan"), (650, PATH, "Trajectory")]:
            d.ellipse((left, 25, left+10, 35), fill=color)
            d.text((left+18, 30), name, WHITE, label, anchor="lm")
        d.text((976, 30), f"KITTI 07 / {i:03}", MUTED, number, anchor="rm")
        d.text((24, 480), "BA WINDOW", MUTED, small, anchor="lm")
        d.text((398, 480), f"{first//5+1:02} / {len(spans)}", MAP, small, anchor="rm")
        for j in range(6):
            left = 24 + j*64
            k = first + j
            edge = SCAN if k == i else MAP if k == first else BORDER
            d.rounded_rectangle((left, 499, left+54, 536), radius=6, fill=GRID, outline=edge, width=2)
            if k <= i:
                d.text((left+27, 517), f"{k:03}", edge if k in (first, i) else WHITE, number, anchor="mm")
        d.line((432, 474, 432, 535), fill=BORDER)
        values = ["—"] * 3
        if completed:
            w = windows[completed-1]
            a, b = spans[completed-1]
            d.text((976, 480), f"Frames {a:03}–{b:03}", MAP, small, anchor="rm")
            if int(w["optimized"]):
                values = [w["planes"], w["lines"], f"{revisions[a:b].max():.1f} mm"]
            else:
                values = [w["planes"], w["lines"], "Skipped"]
        d.text((468, 480), "LAST BA UPDATE", MUTED, small, anchor="lm")
        for left, name, value in zip([468, 620, 754], ["Planes", "Lines", "Max shift"], values):
            d.text((left, 518), name, MUTED, label, anchor="lm")
            d.text((left+len(name)*9+14, 518), value, WHITE, number, anchor="lm")
        d.rectangle((0, HEIGHT-4, WIDTH*(i+1)//100-1, HEIGHT-1), fill=MAP)
        frame = rgb.quantize(palette=palette, dither=Image.Dither.NONE)
        # Keep the stable map pixels out of the animated GIF deltas.
        pixels = np.array(frame)
        if i:
            frame.frombytes(np.where(pixels == previous, 255, pixels).astype(np.uint8).tobytes())
        previous = pixels
        frames.append(frame)
    frames[0].save(output, save_all=True, append_images=frames[1:], loop=0, disposal=1,
                   duration=[100]*99 + [1400], transparency=255, optimize=False)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("cache", "results", "output"):
        parser.add_argument(arg, type=Path)
    render(**vars(parser.parse_args()))

#!/usr/bin/env python3
"""Read rate and decode time of the qr_reader backends on synthetic frames.

The Phase 4 codes (10 cm, the rulebook's own A-E) drawn on a wall as the front
webcam would see them: 640x480, ~60 deg HFOV (Logitech C270), a little optical
blur, at a range of distances and view angles, lit or dim with sensor noise,
sharp or with motion blur. Two walls:
  real   smooth blotchy texture, dark edges and shadows, mild noise
  hard   per-pixel noise sigma 18 everywhere, worse than any camera we have
No ROS, only OpenCV, so it runs on the laptop and in the Nano's image:

    python3 scripts/qr_bench.py                 # every backend, both walls
    python3 scripts/qr_bench.py --backends crop --walls real
    python3 scripts/qr_bench.py --video out.avi # also write the frames (node test)

Per cell: fraction of the trials (letter, spot, noise) read right. The empty
wall line is what the CPU pays for most of the flight.
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'hydrone_vision'))
from hydrone_vision.qr_reader import LETTERS, Reader  # noqa: E402

W, H, HFOV = 640, 480, 60.0
F = (W / 2) / math.tan(math.radians(HFOV / 2))
SIDE = 0.10


CODES = os.path.join(os.path.dirname(__file__), '..', 'src', 'hydrone_vision', 'test', 'qr_codes')
MODULES = 21        # version 1, what a single letter is


def qr_image(text):
    """The rulebook's code (Fig. 11), 8 px per module, with a 4-module white margin."""
    img = cv2.imread(os.path.join(CODES, f'{text}.png'), cv2.IMREAD_GRAYSCALE)
    ys, xs = np.nonzero(img < 128)
    code = img[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    code = cv2.resize(code, (MODULES * 8, MODULES * 8), interpolation=cv2.INTER_NEAREST)
    code = np.where(code < 128, 0, 255).astype(np.uint8)
    return cv2.copyMakeBorder(code, 32, 32, 32, 32, cv2.BORDER_CONSTANT, value=255)


def wall_image(kind, rng):
    if kind == 'hard':
        return rng.normal(150, 18, (H, W))
    # blotches a few cm wide, plus some dark edges (passages, shadows, screws)
    w = cv2.resize(rng.normal(0, 1, (H // 24, W // 24)), (W, H), interpolation=cv2.INTER_CUBIC)
    w = 140 + 22 * w
    for _ in range(rng.integers(2, 6)):
        x, y = rng.integers(0, W), rng.integers(0, H)
        cv2.rectangle(w, (int(x), int(y)), (int(x + rng.integers(3, 120)), int(y + rng.integers(3, 120))),
                      float(rng.uniform(30, 90)), -1)
    return w


def scene(text, dist, yaw_deg, dim, blur, rng, kind='real'):
    wall = wall_image(kind, rng)
    big = qr_image(text)
    side = SIDE * F / dist * (MODULES + 8) / MODULES   # 10 cm is the code, the margin is extra paper
    n = big.shape[0]
    cx, cy = rng.uniform(W * 0.3, W * 0.7), rng.uniform(H * 0.3, H * 0.7)
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    # a square turned yaw about its vertical axis: the far edge shrinks with depth
    hw = side / 2
    zl, zr = dist - hw * s * dist / F, dist + hw * s * dist / F
    sl, sr = dist / zl, dist / zr
    dst = np.float32([[cx - hw * c, cy - hw * sl], [cx + hw * c, cy - hw * sr],
                      [cx + hw * c, cy + hw * sr], [cx - hw * c, cy + hw * sl]])
    src = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
    M = cv2.getPerspectiveTransform(src, dst)
    mask = cv2.warpPerspective(np.full_like(big, 255), M, (W, H))
    code = cv2.warpPerspective(big, M, (W, H), flags=cv2.INTER_AREA)
    img = np.where(mask > 128, code, wall).astype(np.float32)
    img = cv2.GaussianBlur(img, (0, 0), 0.7)          # the lens, never perfectly sharp
    img = img * dim + rng.normal(0, 4 / dim ** 0.5, img.shape)
    if blur:
        k = np.zeros((blur, blur), np.float32)
        k[blur // 2] = 1.0 / blur
        img = cv2.filter2D(img, -1, k)
    return img.clip(0, 255).astype(np.uint8)


def empty_wall(kind, rng):
    img = cv2.GaussianBlur(wall_image(kind, rng).astype(np.float32), (0, 0), 0.7)
    return (img + rng.normal(0, 4, img.shape)).clip(0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--backends', default='crop,opencv,wechat')
    ap.add_argument('--walls', default='real,hard')
    ap.add_argument('--trials', type=int, default=10)
    ap.add_argument('--video', default='')
    a = ap.parse_args()
    dists = [0.5, 0.75, 1.0, 1.25, 1.5, 2.0]
    conds = [('front, lit', 0, 1.0, 0), ('45 deg, lit', 45, 1.0, 0),
             ('front, dim', 0, 0.35, 0), ('front, blur 3px', 0, 1.0, 3),
             ('front, blur 7px', 0, 1.0, 7)]
    out = None
    if a.video:
        out = cv2.VideoWriter(a.video, cv2.VideoWriter_fourcc(*'MJPG'), 5, (W, H), False)
    first = True
    for kind in a.walls.split(','):
        for be in a.backends.split(','):
            print(f'\n{be}, {kind} wall: read rate per distance (m), {a.trials} trials each')
            print(f"{'':18s}" + ''.join(f'{d:>7.2f}' for d in dists))
            ms = []
            for name, yaw, dim, blur in conds:
                row = []
                for d in dists:
                    rng = np.random.default_rng(int(d * 100) + yaw + blur)
                    hits = 0
                    for i in range(a.trials):
                        t = LETTERS[i % len(LETTERS)]
                        img = scene(t, d, yaw, dim, blur, rng, kind)
                        r = Reader(be)
                        t0 = time.perf_counter()
                        new, _ = r.read(img)
                        ms.append(1000 * (time.perf_counter() - t0))
                        hits += new == [t]
                        if out is not None and first:
                            out.write(img)
                    row.append(hits / a.trials)
                print(f'{name:18s}' + ''.join(f'{v:>7.0%}' for v in row))
            first = False
            print(f'{"code in view":18s} median {np.median(ms):.0f} ms, p90 {np.percentile(ms, 90):.0f} ms')
            rng = np.random.default_rng(0)
            r, ms = Reader(be), []
            for _ in range(20):
                img = empty_wall(kind, rng)
                t0 = time.perf_counter()
                r.read(img)
                ms.append(1000 * (time.perf_counter() - t0))
            print(f'{"empty wall":18s} median {np.median(ms):.0f} ms, p90 {np.percentile(ms, 90):.0f} ms')
    if out is not None:
        out.release()
        print(f'\nframes written to {a.video}')


if __name__ == '__main__':
    main()

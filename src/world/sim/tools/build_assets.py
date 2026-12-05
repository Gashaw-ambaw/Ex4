"""Rebuilds the simulator mat and road mask from the K6 product image (run by hand, not used at run time).

Usage: python -m src.world.sim.tools.build_assets PRODUCT_IMAGE.png [OUT_DIR]
"""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

PX_PER_CM = 10
TRACK_W_CM, TRACK_H_CM = 152, 101
START_STRIP_PX = (slice(780, 960), slice(520, 650))  # the checkered start strip reads as off-road, force it
OUT_DIR = Path(__file__).resolve().parents[1] / "assets"


def resize_mat(product: np.ndarray) -> np.ndarray:
    """Crop the mat from the product image and resize it to the real 152 x 101 cm ratio."""
    im = product[:700]
    ys, xs = np.where((im.min(axis=2) < 235).astype(np.uint8))
    crop = im[ys.min() : ys.max() + 1, xs.min() : xs.max() + 1]
    out = cv2.resize(crop, (TRACK_W_CM * PX_PER_CM, TRACK_H_CM * PX_PER_CM), interpolation=cv2.INTER_LINEAR)
    out[out.min(axis=2) > 235] = (60, 55, 50)  # white corners -> dark carpet colour
    return out


def whiten_dashes(mat: np.ndarray) -> np.ndarray:
    """Dashes are drawn as outlines in the product image: fill them and make them plain white."""
    hsv = cv2.cvtColor(mat, cv2.COLOR_BGR2HSV)
    g = cv2.cvtColor(mat, cv2.COLOR_BGR2GRAY)
    w = cv2.morphologyEx(((g > 170) & (hsv[..., 1] < 70)).astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(w, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in contours:
        if cv2.contourArea(c) < 1500:
            cv2.drawContours(w, [c], -1, 1, -1)
    w = cv2.dilate(w, np.ones((3, 3), np.uint8))
    out = mat.copy()
    out[w > 0] = (235, 235, 235)
    return out


def road_mask(mat: np.ndarray) -> np.ndarray:
    """Dark, low-saturation pixels of the one road connected to the start strip (1 = road)."""
    hsv = cv2.cvtColor(mat, cv2.COLOR_BGR2HSV)
    g = cv2.cvtColor(mat, cv2.COLOR_BGR2GRAY)
    r = ((g < 125) & (hsv[..., 1] < 90)).astype(np.uint8)
    r[:38] = 0
    r[-38:] = 0
    r[:, :38] = 0
    r[:, -38:] = 0
    n, lab, st, _ = cv2.connectedComponentsWithStats((1 - r).astype(np.uint8), connectivity=4)
    for i in range(1, n):  # fill small non-road holes (dashes, chevrons); thin curb lines stay barriers
        if st[i, 4] < 700:
            r[lab == i] = 1
    r = cv2.morphologyEx(r, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    _, lab, _, _ = cv2.connectedComponentsWithStats(r)
    road = (lab == lab[880, 570]).astype(np.uint8)
    road[START_STRIP_PX] = 1
    return road


def main(product_path: Path, out_dir: Path) -> None:
    raw = resize_mat(cv2.imread(str(product_path)))
    out_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_dir / "mat.jpg"), whiten_dashes(raw), [cv2.IMWRITE_JPEG_QUALITY, 90])
    cv2.imwrite(str(out_dir / "road_mask.png"), road_mask(raw))
    print("wrote mat.jpg and road_mask.png to", out_dir)


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]) if len(sys.argv) > 2 else OUT_DIR)

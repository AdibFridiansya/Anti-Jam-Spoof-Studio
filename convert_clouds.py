"""Convert a black-background Earth cloud texture into a clean white RGBA PNG.

Usage:
    python convert_clouds.py              # Downloads assets/earth_clouds.jpg if missing, then converts
    python convert_clouds.py --download   # Force re-download of assets/earth_clouds.jpg from NASA mirror
"""

from __future__ import annotations

import argparse
import io
import urllib.request
from pathlib import Path

from PIL import Image

BASE_DIR = Path(__file__).resolve().parent
ASSETS_DIR = BASE_DIR / "assets"
SRC_JPG = ASSETS_DIR / "earth_clouds.jpg"
DST_PNG = ASSETS_DIR / "earth_clouds_transparent.png"

CLOUD_SOURCE_URL = (
    "https://raw.githubusercontent.com/turban/webgl-earth/master/images/fair_clouds_4k.png"
)
TARGET_SIZE = (2048, 1024)
BLACK_CUTOFF = 14
GAMMA = 0.95


def download_earth_clouds_jpg(dst: Path = SRC_JPG) -> None:
    """Download satellite cloud texture and save as 2K black-background JPEG."""
    ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    print(f"Downloading {CLOUD_SOURCE_URL} ...")
    req = urllib.request.Request(
        CLOUD_SOURCE_URL,
        headers={"User-Agent": "Anti-Jam-Spoof-Studio/1.0"},
    )
    with urllib.request.urlopen(req, timeout=60) as resp:
        raw = resp.read()

    src_img = Image.open(io.BytesIO(raw)).convert("RGBA")
    bg = Image.new("RGBA", src_img.size, (0, 0, 0, 255))
    composited = Image.alpha_composite(bg, src_img).convert("RGB")
    resized = composited.resize(TARGET_SIZE, Image.Resampling.LANCZOS)
    resized.save(dst, format="JPEG", quality=95)
    print(
        f"Saved {dst} ({resized.size[0]}x{resized.size[1]}, "
        f"{dst.stat().st_size / 1024:.1f} KB)"
    )


def convert_to_transparent_png(
    src: Path = SRC_JPG,
    dst: Path = DST_PNG,
    black_cutoff: int = BLACK_CUTOFF,
    gamma: float = GAMMA,
) -> None:
    """Convert black-background cloud JPG into pure-white PNG with clean alpha."""
    if not src.exists():
        raise FileNotFoundError(f"Source image not found: {src}")

    img = Image.open(src).convert("L")
    span = max(1, 255 - black_cutoff)
    lut = [
        0
        if v <= black_cutoff
        else min(255, max(0, int(round((((v - black_cutoff) / span) ** gamma) * 255))))
        for v in range(256)
    ]
    alpha = img.point(lut, mode="L")

    white = Image.new("L", img.size, 255)
    out = Image.merge("RGBA", (white, white, white, alpha))
    dst.parent.mkdir(parents=True, exist_ok=True)
    out.save(dst, format="PNG", optimize=True)

    hist = alpha.histogram()
    total_px = img.size[0] * img.size[1]
    zero_alpha_pct = (hist[0] / total_px) * 100.0 if total_px else 0.0
    print(
        f"Converted {dst} | size={out.size[0]}x{out.size[1]} | mode={out.mode} | "
        f"file={dst.stat().st_size / 1024:.1f} KB | "
        f"alpha==0: {zero_alpha_pct:.2f}% | alpha_extrema={alpha.getextrema()}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Convert earth_clouds.jpg into white transparent earth_clouds_transparent.png"
    )
    parser.add_argument(
        "--download",
        action="store_true",
        help="Force re-download of assets/earth_clouds.jpg before converting",
    )
    parser.add_argument(
        "--src",
        type=Path,
        default=SRC_JPG,
        help="Input black-background cloud texture (default: assets/earth_clouds.jpg)",
    )
    parser.add_argument(
        "--dst",
        type=Path,
        default=DST_PNG,
        help="Output transparent PNG (default: assets/earth_clouds_transparent.png)",
    )
    args = parser.parse_args()

    if args.download or (args.src == SRC_JPG and not args.src.exists()):
        download_earth_clouds_jpg(args.src)

    convert_to_transparent_png(args.src, args.dst)


if __name__ == "__main__":
    main()

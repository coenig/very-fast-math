"""
stitch_pngs.py  –  Combine all cex-birdseye images from a run_i folder into one PNG.

The folder structure under each iteration_j has one sub-folder per config
(e.g. _config_vehwidth=8), and within that a numbered CEX folder ("0") containing
cex-birdseye/cex-birdseye_k.png images.

The config priority order is read from morty/envmodel_config.tpl.json (key
"UCD_CONFIG_PRIOS" inside "#TEMPLATE").  For each iteration, we walk that list and
pick the first config whose "0/" subfolder exists.  If no config has a CEX, the
iteration row is a red placeholder.

Layout (full mosaic):
  - One row per iteration_j  (rows ordered by j ascending)
  - Images within each row ordered left-to-right by k (cex-birdseye_k.png)
  - All images are scaled to a common height; missing cells are left blank.

Layout (column mosaics, --column-mosaics):
  - One file per distinct k value: mosaic_k.png
  - Each file stacks iterations vertically, showing only the k-th image of that iteration.

Usage:
  python3 morty/stitch_pngs.py <path/to/run_i> \\
      [--out output.png] [--row-height 120] \\
      [--exclude-image path/to/placeholder.png] \\
      [--column-mosaics] [--column-out-dir path/to/dir]
"""

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

import numpy as np
from PIL import Image

if __package__:
    from .morty_helper import load_morty_config
else:
    from morty_helper import load_morty_config

# Brown background color found in preview2 images.
_BG_COLOR = np.array([101, 67, 33], dtype=np.uint8)
_BG_TOLERANCE = 10  # per-channel tolerance for the crop


def crop_background(img: Image.Image) -> Image.Image:
    """Crop away the uniform brown border from the image."""
    a = np.array(img.convert("RGB"))
    mask = np.any(np.abs(a.astype(int) - _BG_COLOR) > _BG_TOLERANCE, axis=2)
    rows = np.any(mask, axis=1)
    cols = np.any(mask, axis=0)
    if not rows.any():
        return img  # entire image is background — leave as-is
    r0, r1 = int(rows.argmax()), int(len(rows) - rows[::-1].argmax())
    c0, c1 = int(cols.argmax()), int(len(cols) - cols[::-1].argmax())
    return img.crop((c0, r0, c1, r1))


def file_hash(path: Path) -> str:
    return hashlib.md5(path.read_bytes()).hexdigest()


def parse_config_prios(raw: str) -> list[str]:
    """Parse a semicolon-separated config-prios string into an ordered list."""
    return [c.strip() for c in raw.split(";") if c.strip()]


_TPL_JSON = Path(__file__).resolve().parent / "envmodel_config.tpl.json"


def load_config_prios_from_template() -> list[str]:
    """Read UCD_CONFIG_PRIOS from the template JSON next to this script."""
    data = load_morty_config(_TPL_JSON)
    raw = data["#TEMPLATE"]["UCD_CONFIG_PRIOS"]
    return parse_config_prios(raw)


def resolve_config(iteration_dir: Path, config_prios: list[str]) -> Path | None:
    """Return the path to the first config's '0' folder that exists, or None."""
    for cfg in config_prios:
        candidate = iteration_dir / cfg / "0"
        if candidate.is_dir():
            return candidate
    return None


# Sentinel: an iteration whose images should be replaced by a red placeholder.
_BLIND = object()


def collect_iterations(
    run_dir: Path, config_prios: list[str], exclude_hash: str | None = None
) -> dict[int, list[tuple[int, Path]] | object]:
    """Return {iteration_index: [(k, path), ...]} sorted by k.

    For each iteration, walk config_prios in order and use the first config
    that has a '0/' subfolder.  Images are read from <config>/0/cex-birdseye/.
    If no config has a CEX ('0/' folder), the iteration maps to _BLIND."""
    result: dict[int, list[tuple[int, Path]] | object] = {}
    for item in run_dir.iterdir():
        m = re.fullmatch(r"iteration_(\d+)", item.name)
        if not m or not item.is_dir():
            continue
        j = int(m.group(1))

        cex_dir = resolve_config(item, config_prios)
        if cex_dir is None:
            result[j] = _BLIND
            continue

        birdseye_dir = cex_dir / "cex-birdseye"
        if not birdseye_dir.is_dir():
            result[j] = _BLIND
            continue

        images: list[tuple[int, Path]] = []
        for f in birdseye_dir.iterdir():
            fm = re.fullmatch(r"cex-birdseye_(\d+)\.png", f.name)
            if fm:
                if exclude_hash is None or file_hash(f) != exclude_hash:
                    images.append((int(fm.group(1)), f))
        if images:
            result[j] = sorted(images, key=lambda x: x[0])
        else:
            result[j] = _BLIND
    return result


def make_red_image(width: int, height: int) -> Image.Image:
    return Image.new("RGB", (width, height), (220, 30, 30))


def add_border(img: Image.Image, thickness: int = 1, color: tuple = (0, 0, 0)) -> Image.Image:
    """Return a new image with a solid border of `thickness` pixels around `img`."""
    w, h = img.size
    bordered = Image.new(img.mode, (w + 2 * thickness, h + 2 * thickness), color)
    bordered.paste(img, (thickness, thickness))
    return bordered


def build_column_mosaics(
    iterations: dict[int, list[tuple[int, Path]] | object],
    row_height: int,
    out_dir: Path,
) -> None:
    """For each distinct k, save a mosaic_k.png with one iteration per row."""
    # Build a mapping: k -> {j: path}  (blind iterations are excluded from the column map
    # but still contribute a red row to every column mosaic).
    col_map: dict[int, dict[int, Path]] = {}
    for j, imgs in iterations.items():
        if imgs is _BLIND:
            continue
        for k, path in imgs:  # type: ignore[union-attr]
            col_map.setdefault(k, {})[j] = path

    if not col_map:
        return

    out_dir.mkdir(parents=True, exist_ok=True)
    sorted_js = sorted(iterations.keys())

    # Reference width: use the most common resized width across all real images.
    ref_width = 200  # fallback

    for k in sorted(col_map.keys()):
        rows: list[Image.Image] = []
        for j in sorted_js:
            if iterations[j] is _BLIND:
                rows.append(add_border(make_red_image(ref_width, row_height - 2)))
                continue
            if j not in col_map[k]:
                continue
            img = crop_background(Image.open(col_map[k][j]).convert("RGBA"))
            scale = (row_height - 2) / img.height
            new_w = max(1, round(img.width * scale))
            cell = add_border(img.resize((new_w, row_height - 2), Image.LANCZOS).convert("RGB"))
            ref_width = cell.width  # update running reference
            rows.append(cell)

        if not rows:
            continue

        canvas_w = max(img.width for img in rows)
        canvas_h = len(rows) * row_height
        canvas = Image.new("RGBA", (canvas_w, canvas_h), (255, 255, 255, 255))
        y = 0
        for img in rows:
            canvas.paste(img, (0, y))
            y += row_height

        dest = out_dir / f"mosaic_{k}.png"
        canvas.convert("RGB").save(dest)

    print(f"Saved {len(col_map)} column mosaic(s) to: {out_dir}")


def build_iteration_mosaics(
    run_dir: Path,
    iterations: dict[int, list[tuple[int, Path]] | object],
    row_height: int,
) -> None:
    """For each iteration_j, save a mosaic.png inside that folder with images stacked vertically."""
    saved = 0
    for j in sorted(iterations.keys()):
        iter_dir = run_dir / f"iteration_{j}"
        if iterations[j] is _BLIND:
            img = add_border(make_red_image(200, row_height - 2))
            canvas = Image.new("RGB", img.size, (255, 255, 255))
            canvas.paste(img, (0, 0))
            canvas.save(iter_dir / "mosaic.png")
            saved += 1
            continue

        cells: list[Image.Image] = []
        for _k, path in iterations[j]:  # type: ignore[union-attr]
            img = crop_background(Image.open(path).convert("RGBA"))
            scale = (row_height - 2) / img.height
            new_w = max(1, round(img.width * scale))
            cells.append(add_border(img.resize((new_w, row_height - 2), Image.LANCZOS).convert("RGB")))

        if not cells:
            continue

        canvas_w = max(c.width for c in cells)
        canvas_h = len(cells) * row_height
        canvas = Image.new("RGB", (canvas_w, canvas_h), (255, 255, 255))
        y = 0
        for cell in cells:
            canvas.paste(cell, (0, y))
            y += row_height
        canvas.save(iter_dir / "mosaic.png")
        saved += 1

    print(f"Saved {saved} iteration mosaic(s) into their respective folders under {run_dir}")


def build_mosaic(
    iterations: dict[int, list[tuple[int, Path]] | object], row_height: int
) -> Image.Image:
    # Load & resize all images to a uniform height, keep aspect ratio.
    # Blind iterations get a single red placeholder image for the whole row.
    rows: list[list[Image.Image]] = []
    ref_width = 200  # fallback width for red rows before any real image is seen
    for j in sorted(iterations.keys()):
        if iterations[j] is _BLIND:
            rows.append([add_border(make_red_image(ref_width, row_height - 2))])
            continue
        row_imgs: list[Image.Image] = []
        for _k, path in iterations[j]:  # type: ignore[union-attr]
            img = crop_background(Image.open(path).convert("RGBA"))
            scale = (row_height - 2) / img.height
            new_w = max(1, round(img.width * scale))
            cell = add_border(img.resize((new_w, row_height - 2), Image.LANCZOS).convert("RGB"))
            ref_width = cell.width
            row_imgs.append(cell)
        rows.append(row_imgs)

    if not rows:
        raise ValueError("No images found.")

    # Canvas dimensions.
    row_widths = [sum(img.width for img in row) for row in rows]
    canvas_w = max(row_widths)
    canvas_h = len(rows) * row_height
    canvas = Image.new("RGBA", (canvas_w, canvas_h), (255, 255, 255, 255))

    # Paste rows.
    y = 0
    for row in rows:
        x = 0
        for img in row:
            canvas.paste(img, (x, y))
            x += img.width
        y += row_height

    return canvas.convert("RGB")

# Run like this:
# python3 morty/stitch_pngs.py examples/gp/detailed_archive/run_0 \
#     --exclude-image morty/waiting.png --column-mosaics --iteration-mosaics

def main() -> None:
    parser = argparse.ArgumentParser(description="Mosaic all cex-birdseye images from a run_i folder.")
    parser.add_argument("run_dir", type=Path, help="Path to a run_i directory.")
    parser.add_argument("--config-prios", type=str, default=None,
                        help='Override config priority list (semicolon-separated). '
                             'Default: read UCD_CONFIG_PRIOS from morty/envmodel_config.tpl.json')
    parser.add_argument("--out", type=Path, default=None,
                        help="Output PNG path. Defaults to <run_dir>/mosaic.png")
    parser.add_argument("--row-height", type=int, default=120,
                        help="Height in pixels for each iteration row. Default: 120")
    parser.add_argument("--exclude-image", type=Path, default=None,
                        help="Path to a PNG whose duplicates should be excluded from the mosaic.")
    parser.add_argument("--column-mosaics", action="store_true",
                        help="Produce per-column mosaics (mosaic_k.png), one per distinct k.")
    parser.add_argument("--column-out-dir", type=Path, default=None,
                        help="Directory for column mosaics. Defaults to <run_dir>/column_mosaics/")
    parser.add_argument("--iteration-mosaics", action="store_true",
                        help="Produce per-iteration mosaics saved as mosaic.png inside each iteration_j folder.")
    args = parser.parse_args()

    run_dir: Path = args.run_dir.resolve()
    if not run_dir.is_dir():
        sys.exit(f"Error: '{run_dir}' is not a directory.")

    if args.config_prios:
        config_prios = parse_config_prios(args.config_prios)
    else:
        config_prios = load_config_prios_from_template()
        print(f"Loaded UCD_CONFIG_PRIOS from {_TPL_JSON.name}")
    if not config_prios:
        sys.exit("Error: config priority list is empty.")
    print(f"Config priority order: {config_prios}")

    out_path: Path = args.out if args.out else run_dir / "mosaic.png"

    exclude_hash: str | None = None
    if args.exclude_image:
        exclude_path: Path = args.exclude_image.resolve()
        if not exclude_path.is_file():
            sys.exit(f"Error: --exclude-image '{exclude_path}' not found.")
        exclude_hash = file_hash(exclude_path)
        print(f"Excluding images matching: {exclude_path.name} (md5={exclude_hash})")

    iterations = collect_iterations(run_dir, config_prios, exclude_hash)
    if not iterations:
        sys.exit(f"No iterations with cex-birdseye images found under '{run_dir}'.")

    print(f"Found {len(iterations)} iteration(s). Building mosaic …")
    if args.iteration_mosaics:
        build_iteration_mosaics(run_dir, iterations, args.row_height)
        
    if args.column_mosaics:
        col_dir = args.column_out_dir if args.column_out_dir else run_dir / "column_mosaics"
        build_column_mosaics(iterations, args.row_height, col_dir)
    
    if not args.iteration_mosaics and not args.column_mosaics:
        mosaic = build_mosaic(iterations, args.row_height)
        mosaic.save(out_path)
        print(f"Saved: {out_path}  ({mosaic.width}x{mosaic.height} px)")


if __name__ == "__main__":
    main()

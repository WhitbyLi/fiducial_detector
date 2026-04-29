#!/usr/bin/env python3
"""
Print a calibration chessboard to PDF. Page size matches the board + margin (not A4).

Requires: pip install reportlab

Convention matches OpenCV and fiducial_detector ChessboardDetector:
  --width / --height = number of squares (cells) in horizontal / vertical
  number of inner corners = (width - 1) * (height - 1)
Defaults: 9x6 squares, 25 mm per square, output file chessboard.pdf in the
current working directory (overridable with -o / --output).
"""

from __future__ import annotations

import argparse
import sys
from typing import List

from reportlab.lib.units import mm
from reportlab.pdfgen import canvas


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Generate a chessboard PDF sized to the pattern (custom page, not A4)."
    )
    p.add_argument(
        "--width",
        "-W",
        type=int,
        default=9,
        metavar="N",
        help="Number of squares along the horizontal direction (must be >= 3). Default: %(default)s.",
    )
    p.add_argument(
        "--height",
        "-H",
        type=int,
        default=6,
        metavar="N",
        help="Number of squares along the vertical direction (must be >= 3). Default: %(default)s.",
    )
    p.add_argument(
        "--square-size",
        "-s",
        type=float,
        default=25.0,
        metavar="MM",
        help="Length of one square side in millimeters (physical print scale). Default: %(default)s.",
    )
    p.add_argument(
        "--output",
        "-o",
        type=str,
        default="chessboard.pdf",
        help="Path to the output .pdf file. Default: %(default)s",
    )
    p.add_argument(
        "--margin",
        "-m",
        type=float,
        default=5.0,
        metavar="MM",
        help="White border around the board, in millimeters (default: %(default)s).",
    )
    return p.parse_args()


def _validate(cols: int, rows: int, square_mm: float, margin_mm: float) -> List[str]:
    err: List[str] = []
    if cols < 3 or rows < 3:
        err.append("width and height must be at least 3 (OpenCV needs >= 2x2 inner corners).")
    if square_mm <= 0:
        err.append("square size must be positive.")
    if margin_mm < 0:
        err.append("margin must be non-negative.")
    return err


def generate_chessboard_pdf(
    path: str,
    cols: int,
    rows: int,
    square_mm: float,
    margin_mm: float,
) -> None:
    m = margin_mm * mm
    s = float(square_mm) * mm
    board_w = cols * s
    board_h = rows * s
    page_w = 2.0 * m + board_w
    page_h = 2.0 * m + board_h

    with open(path, "wb") as out_f:
        c = canvas.Canvas(out_f, pagesize=(page_w, page_h))

        # White background
        c.setFillColorRGB(1.0, 1.0, 1.0)
        c.rect(0, 0, page_w, page_h, stroke=0, fill=1)

        # row r=0 = top of page when viewed (OpenCV: first inner corners along top image row)
        c.setStrokeColorRGB(0.0, 0.0, 0.0)
        for r in range(rows):
            for col in range(cols):
                is_black = (col + r) % 2 == 0
                if not is_black:
                    continue
                left = m + col * s
                bottom = m + (rows - 1 - r) * s
                c.setFillColorRGB(0.0, 0.0, 0.0)
                c.rect(left, bottom, s, s, stroke=0, fill=1)

        # Small caption: bottom-left in the lower page margin (over white, below the board y=m)
        label = f"{cols}x{rows} chessboard, size={square_mm:g}mm"
        text_pt = 6.0
        c.setFont("Helvetica", text_pt)
        c.setFillColorRGB(0.25, 0.25, 0.25)
        # ~1.2 mm from page bottom; keep glyphs inside [0, m] (board starts at y=m)
        padding_bottom = 1.2 * mm
        cap = 0.7 * text_pt
        if m > padding_bottom + cap + 0.1 * text_pt:
            baseline_y = padding_bottom
        else:
            baseline_y = max(0.2 * text_pt, m - cap - 0.1 * text_pt) if m > 0 else 0.2 * text_pt
        c.drawString(m, baseline_y, label)

        c.showPage()
        c.save()


def main() -> int:
    args = _parse_args()
    errors = _validate(args.width, args.height, args.square_size, args.margin)
    if errors:
        for e in errors:
            print(f"Error: {e}", file=sys.stderr)
        return 1

    try:
        generate_chessboard_pdf(
            path=args.output,
            cols=args.width,
            rows=args.height,
            square_mm=args.square_size,
            margin_mm=args.margin,
        )
    except OSError as e:
        print(f"Error: could not write PDF: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

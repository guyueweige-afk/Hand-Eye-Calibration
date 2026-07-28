#!/usr/bin/env python3
"""Generate an exact-size A4 PDF for the official OpenCV ChArUco test.

Output:
    ~/official_charuco_board/opencv_charuco_11x8_15mm_11mm_A4_exact_size.pdf

Print settings:
    - Paper: A4 portrait
    - Scale: Actual Size / 100%
    - Disable Fit-to-page and Scale-to-printable-area
    - Verify the 100 mm reference line with a ruler

The PDF contains:
    - ChArUco board: 11 x 8 squares
    - Square length: 15 mm
    - Marker length: 11 mm
    - Dictionary: DICT_4X4_50
    - legacy_pattern=False
    - Checkerboard area: 165 x 120 mm
    - White margin: 10 mm
"""

from io import BytesIO
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib.utils import ImageReader
from reportlab.pdfgen import canvas


SQUARES_X = 11
SQUARES_Y = 8
SQUARE_LENGTH_M = 0.015
MARKER_LENGTH_M = 0.011
LEGACY_PATTERN = False

# 20 pixels per mm = 508 DPI, giving exact integer dimensions.
PIXELS_PER_MM = 20
WHITE_MARGIN_MM = 10

BOARD_WIDTH_MM = SQUARES_X * SQUARE_LENGTH_M * 1000.0
BOARD_HEIGHT_MM = SQUARES_Y * SQUARE_LENGTH_M * 1000.0
FULL_WIDTH_MM = BOARD_WIDTH_MM + 2 * WHITE_MARGIN_MM
FULL_HEIGHT_MM = BOARD_HEIGHT_MM + 2 * WHITE_MARGIN_MM

FULL_WIDTH_PX = round(FULL_WIDTH_MM * PIXELS_PER_MM)
FULL_HEIGHT_PX = round(FULL_HEIGHT_MM * PIXELS_PER_MM)
MARGIN_PX = round(WHITE_MARGIN_MM * PIXELS_PER_MM)

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)
board = cv2.aruco.CharucoBoard(
    (SQUARES_X, SQUARES_Y),
    SQUARE_LENGTH_M,
    MARKER_LENGTH_M,
    dictionary,
)
board.setLegacyPattern(LEGACY_PATTERN)

image = board.generateImage(
    (FULL_WIDTH_PX, FULL_HEIGHT_PX),
    marginSize=MARGIN_PX,
    borderBits=1,
)
image = np.asarray(image, dtype=np.uint8)

buffer = BytesIO()
Image.fromarray(image).save(buffer, format="PNG")
buffer.seek(0)

output_dir = Path.home() / "official_charuco_board"
output_dir.mkdir(parents=True, exist_ok=True)
pdf_path = (
    output_dir
    / "opencv_charuco_11x8_15mm_11mm_A4_exact_size.pdf"
)

page_width, page_height = A4
image_width = FULL_WIDTH_MM * mm
image_height = FULL_HEIGHT_MM * mm
x = (page_width - image_width) / 2
y = page_height - 18 * mm - image_height

pdf = canvas.Canvas(str(pdf_path), pagesize=A4, pageCompression=1)
pdf.setTitle("OpenCV ChArUco 11x8 - Exact-size A4")

pdf.drawImage(
    ImageReader(buffer),
    x,
    y,
    width=image_width,
    height=image_height,
    preserveAspectRatio=False,
)

text_y = y - 12 * mm
pdf.setFont("Helvetica-Bold", 10)
pdf.drawString(
    15 * mm,
    text_y,
    "OpenCV ChArUco - print at Actual Size / 100%",
)

pdf.setFont("Helvetica", 8.5)
notes = [
    "Board: 11 x 8 | square 15.000 mm | marker 11.000 mm",
    "Dictionary: DICT_4X4_50 | legacy_pattern=false",
    "Checkerboard area: 165.000 mm x 120.000 mm",
    "White margin: 10.000 mm",
    "Disable Fit-to-page and Scale-to-printable-area.",
]
for index, note in enumerate(notes):
    pdf.drawString(
        15 * mm,
        text_y - (5 + index * 4.5) * mm,
        note,
    )

ruler_y = text_y - 34 * mm
pdf.setLineWidth(0.35)
pdf.line(20 * mm, ruler_y, 120 * mm, ruler_y)
pdf.line(20 * mm, ruler_y - 2 * mm, 20 * mm, ruler_y + 2 * mm)
pdf.line(120 * mm, ruler_y - 2 * mm, 120 * mm, ruler_y + 2 * mm)
pdf.setFont("Helvetica", 8)
pdf.drawCentredString(
    70 * mm,
    ruler_y - 5 * mm,
    "100.000 mm reference",
)

short_y = ruler_y - 14 * mm
pdf.line(20 * mm, short_y, 35 * mm, short_y)
pdf.line(20 * mm, short_y - 2 * mm, 20 * mm, short_y + 2 * mm)
pdf.line(35 * mm, short_y - 2 * mm, 35 * mm, short_y + 2 * mm)
pdf.drawCentredString(
    27.5 * mm,
    short_y - 5 * mm,
    "15.000 mm reference",
)

pdf.showPage()
pdf.save()

metadata_path = output_dir / "opencv_charuco_11x8_metadata.txt"
metadata_path.write_text(
    "\n".join(
        [
            f"opencv_version={cv2.__version__}",
            "page=A4 portrait",
            "dictionary=DICT_4X4_50",
            f"squares_x={SQUARES_X}",
            f"squares_y={SQUARES_Y}",
            f"square_length_m={SQUARE_LENGTH_M}",
            f"marker_length_m={MARKER_LENGTH_M}",
            f"legacy_pattern={str(LEGACY_PATTERN).lower()}",
            f"checkerboard_width_mm={BOARD_WIDTH_MM:.3f}",
            f"checkerboard_height_mm={BOARD_HEIGHT_MM:.3f}",
            f"white_margin_mm={WHITE_MARGIN_MM:.3f}",
            "print_scale=100_percent_actual_size",
        ]
    )
    + "\n",
    encoding="utf-8",
)

print(f"OpenCV: {cv2.__version__}")
print(f"PDF: {pdf_path}")
print("Print at Actual Size / 100%.")
print("Verify the 100 mm line and one 15 mm square after printing.")


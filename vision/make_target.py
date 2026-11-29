"""Generate the calibration chessboard, to be printed at 100 percent scale.

The board is 10 by 7 squares, which gives 9 by 6 INNER corners. OpenCV counts
inner corners, not squares, and getting that wrong is the single most common
reason findChessboardCorners returns nothing.

Square size is set in millimetres and printed on the sheet, because the one
number that cannot be recovered later is how big the squares actually came
out of the printer. Measure one square with a ruler after printing and use
the measured value, not the nominal one: printers scale.
"""
import cv2
import numpy as np

SQUARES_X, SQUARES_Y = 10, 7          # squares, so 9 x 6 inner corners
SQUARE_MM = 25.0                      # nominal; MEASURE IT after printing
DPI = 300

px = int(SQUARE_MM / 25.4 * DPI)
w, h = SQUARES_X * px, SQUARES_Y * px

board = np.zeros((h, w), np.uint8)
for r in range(SQUARES_Y):
    for c in range(SQUARES_X):
        if (r + c) % 2 == 0:
            board[r*px:(r+1)*px, c*px:(c+1)*px] = 255

# White margin so the outer corners are detectable against the page.
margin = px
sheet = np.full((h + 2*margin, w + 2*margin), 255, np.uint8)
sheet[margin:margin+h, margin:margin+w] = board

label = f"{SQUARES_X}x{SQUARES_Y} squares  ({SQUARES_X-1}x{SQUARES_Y-1} inner corners)   square = {SQUARE_MM:.1f} mm nominal - MEASURE AFTER PRINTING"
cv2.putText(sheet, label, (margin, margin - 18),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, 0, 2, cv2.LINE_AA)

cv2.imwrite("calib/chessboard_9x6_25mm.png", sheet)
print(f"wrote calib/chessboard_9x6_25mm.png  ({sheet.shape[1]}x{sheet.shape[0]} px at {DPI} dpi)")
print("Print at 100 percent / actual size. Do not let the printer 'fit to page'.")

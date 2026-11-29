"""Self test: does calibrate.py recover a camera it has never been told about?

Renders the printed board from a set of known poses through a known intrinsic
matrix, writes the images, and lets the calibration run on them blind. If the
recovered focal length and principal point come back near the truth, the
detection and solve path works and any error on real photographs is the
photographs, not the code.

Distortion is set to zero here on purpose. A planar board under a pinhole
camera maps by a homography, which can be rendered exactly; adding lens
distortion would mean resampling through a distortion model and the test
would be checking my renderer rather than OpenCV's solver.
"""
import os
import cv2
import numpy as np

TRUE_K = np.array([[1200.0, 0.0, 960.0],
                   [0.0, 1200.0, 540.0],
                   [0.0, 0.0, 1.0]])
W, H = 1920, 1080
SQUARE_MM = 25.0
INNER = (9, 6)
OUT = "calib/synth"

os.makedirs(OUT, exist_ok=True)
board = cv2.imread("calib/chessboard_9x6_25mm.png", cv2.IMREAD_GRAYSCALE)
bh, bw = board.shape
# Pixels per mm in the printed sheet image, including its one-square margin.
ppm = bw / ((10 + 2) * SQUARE_MM)

# Board corners in mm, in the sheet's own frame, including the margin offset.
src = np.float32([[0, 0], [bw, 0], [bw, bh], [0, bh]])
corners_mm = np.float32([[-SQUARE_MM, -SQUARE_MM, 0],
                         [bw/ppm - SQUARE_MM, -SQUARE_MM, 0],
                         [bw/ppm - SQUARE_MM, bh/ppm - SQUARE_MM, 0],
                         [-SQUARE_MM, bh/ppm - SQUARE_MM, 0]])

rng = np.random.default_rng(20260912)
n = 0
for i in range(22):
    # Vary angle and distance, which is what makes a calibration well posed.
    rx, ry, rz = rng.uniform(-0.45, 0.45, 3)
    tz = rng.uniform(450, 900)
    tx, ty = rng.uniform(-60, 60), rng.uniform(-40, 40)
    R, _ = cv2.Rodrigues(np.float32([rx, ry, rz]))
    t = np.float32([[tx], [ty], [tz]])
    pts = (R @ corners_mm.T + t).T
    proj = (TRUE_K @ pts.T).T
    dst = (proj[:, :2] / proj[:, 2:3]).astype(np.float32)
    if dst.min() < -400 or dst[:, 0].max() > W + 400 or dst[:, 1].max() > H + 400:
        continue
    Hm = cv2.getPerspectiveTransform(src, dst)
    img = cv2.warpPerspective(board, Hm, (W, H), borderValue=255)
    cv2.imwrite(f"{OUT}/synth_{i:02d}.png", img)
    n += 1
print(f"rendered {n} synthetic views into {OUT}/")
print(f"truth: fx=fy={TRUE_K[0,0]:.1f}  cx={TRUE_K[0,2]:.1f}  cy={TRUE_K[1,2]:.1f}")

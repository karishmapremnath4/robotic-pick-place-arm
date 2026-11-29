"""Step 11: camera intrinsics from chessboard photographs.

WHAT THIS PRODUCES
  the intrinsic matrix K, the distortion coefficients, and the reprojection
  error. The error is the number that says whether the calibration is usable:
  it is the distance, in pixels, between where a corner actually appeared and
  where the fitted model says it should have appeared.

  under 0.5 px   good
  0.5 to 1.0 px  usable, but the board was probably not flat
  over 1.0 px    something is wrong. Usually the views are too similar to
                 each other, or the board bent, or the printer scaled it.

WHY THE PER IMAGE ERROR IS PRINTED TOO
  A mean hides a bad frame. One photograph taken at a steep angle or slightly
  out of focus can carry most of the error while the mean still looks fine,
  and that frame is dragging the whole fit. Printing per image error lets a
  bad one be found and dropped rather than averaged away.

USAGE
  put 15 to 25 photographs in calib/images/, then
      .venv/bin/python calibrate.py --square-mm 24.8
  using the square size MEASURED off the print, not the nominal 25.
"""
import argparse
import glob
import json
import sys

import cv2
import numpy as np

INNER = (9, 6)   # inner corners, not squares


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", default="calib/images")
    ap.add_argument("--square-mm", type=float, required=True,
                    help="measured square size in mm, off the printed sheet")
    ap.add_argument("--out", default="results/intrinsics.json")
    args = ap.parse_args()

    paths = sorted(sum([glob.glob(f"{args.images}/*.{e}")
                        for e in ("jpg", "jpeg", "png", "JPG", "JPEG", "PNG")], []))
    if not paths:
        print(f"no images in {args.images}/", file=sys.stderr)
        return 1

    # Board corners in millimetres, z = 0, in the board's own frame.
    objp = np.zeros((INNER[0] * INNER[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:INNER[0], 0:INNER[1]].T.reshape(-1, 2)
    objp *= args.square_mm

    obj_points, img_points, used = [], [], []
    size = None
    print(f"{len(paths)} images, looking for {INNER[0]}x{INNER[1]} inner corners\n")

    for p in paths:
        img = cv2.imread(p)
        if img is None:
            print(f"  {p.split('/')[-1]:28s} unreadable")
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(
            gray, INNER,
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            print(f"  {p.split('/')[-1]:28s} no board found")
            continue
        # Sub pixel refinement. Without it the corners are only as good as the
        # pixel grid, and the error floor sits around a pixel no matter what.
        corners = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        obj_points.append(objp)
        img_points.append(corners)
        used.append(p)
        print(f"  {p.split('/')[-1]:28s} ok")

    if len(obj_points) < 5:
        print(f"\nonly {len(obj_points)} usable images. Need at least 10, "
              f"ideally 15 to 25 at different angles and distances.",
              file=sys.stderr)
        return 1

    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        obj_points, img_points, size, None, None)

    print(f"\n{len(obj_points)} images used, {size[0]}x{size[1]} px")
    print(f"\nreprojection error (RMS over all corners): {rms:.4f} px")
    verdict = ("good" if rms < 0.5 else
               "usable" if rms < 1.0 else "TOO HIGH, see the notes in this file")
    print(f"  verdict: {verdict}\n")

    print("per image reprojection error, worst first:")
    per = []
    for i in range(len(obj_points)):
        proj, _ = cv2.projectPoints(obj_points[i], rvecs[i], tvecs[i], K, dist)
        # Reshape both to (N, 2) before differencing: OpenCV returns corner
        # arrays as (N, 1, 2) or (N, 2) depending on version, and cv2.norm
        # refuses to compare the two shapes.
        a = np.asarray(img_points[i], np.float64).reshape(-1, 2)
        b = np.asarray(proj, np.float64).reshape(-1, 2)
        e = float(np.sqrt(((a - b) ** 2).sum(axis=1)).mean())
        per.append((e, used[i].split("/")[-1]))
    for e, name in sorted(per, reverse=True):
        flag = "  <-- drop this one and rerun" if e > 2 * rms else ""
        print(f"  {e:7.4f} px   {name}{flag}")

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    print(f"\nintrinsics")
    print(f"  fx {fx:9.2f}   fy {fy:9.2f}   px")
    print(f"  cx {cx:9.2f}   cy {cy:9.2f}   px")
    print(f"  image centre is {size[0]/2:.1f}, {size[1]/2:.1f}; a principal "
          f"point far from it usually means too few views")
    print(f"\ndistortion k1 k2 p1 p2 k3")
    print("  " + "  ".join(f"{v:+.5f}" for v in dist.ravel()[:5]))

    out = {
        "image_width": int(size[0]), "image_height": int(size[1]),
        "square_mm": args.square_mm, "images_used": len(obj_points),
        "rms_reprojection_px": float(rms),
        "K": K.tolist(), "dist": dist.ravel().tolist(),
    }
    with open(args.out, "w") as f:
        json.dump(out, f, indent=2)
    print(f"\nwrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

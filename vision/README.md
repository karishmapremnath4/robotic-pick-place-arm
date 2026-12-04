# Vision

Steps 11 to 15 of the project. The plan and the reasoning are in
[docs/VISION_PLAN.md](../docs/VISION_PLAN.md).

The image processing here is real OpenCV, and it is built to run on real
photographs. It has not yet: the only images in `calib/` are synthetic, and
`results/intrinsics_synth.json` is named for that reason. The arm is still
simulated, as it is everywhere else in this project.

## Setup

    python3 -m venv .venv
    .venv/bin/pip install opencv-python numpy

## Step 11, camera calibration

    .venv/bin/python make_target.py        # writes calib/chessboard_9x6_25mm.png

Print it at **100 percent scale**, not fit to page, and tape it to something
flat. Then **measure one square with a ruler** and use that number, because
printers scale and the nominal 25 mm is rarely what comes out.

Photograph it 15 to 25 times, filling a good part of the frame, at different
angles and distances. Views that are too similar to each other make the solve
ill conditioned and the principal point drifts off the image centre. Put the
photographs in `calib/images/`, then

    .venv/bin/python calibrate.py --square-mm 24.8

substituting the measured square size.

### Does the solver work?

Before trusting it on real photographs, it is checked against a camera whose
answer is known. `selftest_calib.py` renders the same printed board from 22
known poses through a known intrinsic matrix and the calibration runs on
those images blind.

| | true | recovered | error |
|---|---|---|---|
| fx | 1200.00 | 1196.71 | 0.27% |
| fy | 1200.00 | 1196.81 | 0.27% |
| cx | 960.00 | 961.64 | 1.64 px |
| cy | 540.00 | 541.09 | 1.09 px |

RMS reprojection error 0.1616 px, and the distortion coefficients came back
near zero, which is correct: the synthetic camera had none.

So the detection and solve path is sound. Any error on real photographs is
the photographs, the print, or the lens, not the code.

    .venv/bin/python selftest_calib.py
    .venv/bin/python calibrate.py --images calib/synth --square-mm 25

### Reading the result

    under 0.5 px   good
    0.5 to 1.0 px  usable, the board was probably not perfectly flat
    over 1.0 px    something is wrong: views too similar, bent board, or the
                   printer scaled the sheet

The per image errors are printed worst first. A mean hides a bad frame, and
one blurred or steeply angled photograph can carry most of the error while
the mean still looks acceptable.

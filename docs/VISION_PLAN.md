# Steps 11 to 15: vision

## Why

Two of the limitations in the README are the same limitation:

> **Perception is range based, not vision.** A laser sweep and a height
> profile. No camera, no image processing.

> **One dimensional profiles merge adjacent objects** unless their heights
> differ. Handled by splitting runs at height steps, which works here and
> would not for two boxes of the same height pushed together.

The second is a real failure, not a cosmetic one. A laser sweeping a line
across a table sees a single run of returns at one height and has no way to
know whether that is one wide box or two narrow ones touching. Splitting on
height steps papers over it only while the boxes differ in height. Push two
identical boxes together and the survey reports one object in the wrong place,
the planner picks at the seam, and the grip fails for a reason nothing in the
firmware can explain.

A camera separates them, because the edge between two boxes is visible even
when the height is not.

So vision goes in to fix a known defect, and the laser stays. Two modalities
that fail differently is worth more than one that fails less often.

## Shape of the work

The firmware side of this project talks to simulated devices through bus
interfaces, and a real camera does not fit behind an I2C or SPI bus. So the
work splits in two and the split is deliberate:

    bench      a real webcam, real printed markers, real OpenCV. This is
               where the camera model is measured and where the numbers
               come from.
    firmware   a camera device model beside the laser, feeding the survey
               task, using the intrinsics measured on the bench.

Nothing claims to be what it is not. The image processing is real and runs on
real photographs. The arm is still simulated, exactly as it is today.

---

## Step 11 — Calibrate the camera

Print a chessboard, take about 20 photographs of it at different angles and
distances, solve for the intrinsic matrix and the distortion coefficients.

**Produces:** reprojection error in pixels, and the intrinsics themselves.
Under 0.5 px mean is a usable calibration; above 1 px means the board was not
flat or the images were too similar to each other.

**Why it is first:** every later number depends on it. A pose estimate from an
uncalibrated camera is wrong in a way that looks plausible, which is the worst
kind of wrong.

## Step 12 — Estimate marker pose, and find out where it stops working

Detect ArUco markers and solve for their 6 DOF pose. Then measure that pose
against markers placed at distances read off a ruler.

**Produces:** position error against true distance, as a table. Expect a few
millimetres at half a metre and worse further out.

**The part worth doing properly:** sweep the viewing angle. Pose from a planar
marker degrades badly as the marker turns away from the camera, and there is a
well known ambiguity where two different poses explain the same image almost
equally well. Find the angle where it breaks and write the number down.

## Step 13 — Hand eye calibration

Find the rigid transform from the camera frame to the arm base frame, so a
marker seen by the camera can be named in the coordinates the arm plans in.

**Produces:** residual error after the fit, in millimetres.

**Why it matters:** this is the step most student vision projects skip, and it
is the one that decides whether the arm actually reaches the thing it saw.
A perfect pose estimate in the wrong frame is useless.

## Step 14 — Vision survey, against the laser survey

Add a camera device model to the simulation and a vision path to the survey
task. Run both on the same scene and compare.

**Produces:** a table against the existing laser figures of 1 mm centres and
1.9 mm heights.

| Scene | Laser sweep | Vision |
|---|---|---|
| three boxes, different heights | 1 mm centres, 1.9 mm heights | |
| **two same height boxes, touching** | **merges them, known failure** | |
| one box, partially occluded | | |
| box outside the sweep line | | |

Row two is the point of the whole exercise. If vision separates them and the
laser does not, the limitation in the README gets struck out and replaced with
a measurement.

## Step 15 — Break the camera on purpose

The simulation already injects faults at the device: a stuck IMU, an encoder
reporting slip, a silent CAN node, a laser that holds its last good reading.
The camera gets the same treatment.

    underexposed      detection rate falls, pose noise rises
    overexposed       markers wash out entirely
    motion blur       during a move, which is when it matters
    partial occlusion a hand or a box edge across the marker
    camera silent     no frames at all

**Produces:** detection rate and pose error under each fault, and the time the
survey takes to fall back to the laser.

**The result to aim for:** the cell keeps working on the laser alone when the
camera is blinded, and keeps working on the camera alone when the laser goes
silent. Two sensors that fail for different reasons is the whole argument for
having both.

---

## What this adds that the project does not have

    real sensor data        first input in the project that is not
                            simulated. NOT YET DONE: the calibration has
                            only been run on synthetic images so far.
    camera calibration      intrinsics, distortion, reprojection error
    pose estimation         PnP, rotation representations, the planar ambiguity
    hand eye calibration    camera frame to robot frame
    sensor fusion rationale two modalities with different failure modes

## Honesty notes to keep in the README afterwards

- The images are real and the image processing is real. The arm is not.
- The camera device model in the simulation uses intrinsics measured on the
  bench, so the geometry is honest, but it renders an idealised scene. It does
  not reproduce sensor noise, rolling shutter, or lens flare.
- Marker based pose is the easy case. Markerless object detection is a
  different problem and is not attempted here.

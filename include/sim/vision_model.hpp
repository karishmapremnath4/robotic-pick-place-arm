// Smart camera on CAN, looking down at the table.
//
// WHY A SMART CAMERA AND NOT AN IMAGE
//
//   A camera that streams frames would have to arrive over USB or MIPI, and
//   nothing else in this firmware talks either. An industrial vision sensor
//   does not stream: a Cognex In-Sight or a Keyence IV runs the detection on
//   its own processor and reports results over a fieldbus, which is exactly
//   the shape the rest of this machine already has. So the device model
//   reports object edges, and the real image processing lives on the bench in
//   vision/ where it runs on real photographs.
//
// WHAT THE CAMERA CAN DO THAT THE LASER CANNOT
//
//   The laser sweeps a line and builds a height profile, so it separates two
//   objects by a step in HEIGHT. Two boxes of the same height pushed together
//   are one continuous raised run and the survey reports one wide object in
//   the wrong place. That failure is documented in the README and it is the
//   reason this exists.
//
//   A camera looking down separates them by LATERAL RESOLUTION instead. The
//   seam between two boxes is an intensity edge whether or not their heights
//   differ. The limit is how many millimetres one pixel covers at the working
//   distance, which falls straight out of the calibration:
//
//       mm per pixel = working distance / fx
//
//   With the fx measured in step 11 and a half metre working distance that is
//   a fraction of a millimetre, so the camera resolves a seam the laser
//   cannot see at all.
//
// WHAT IT CANNOT DO
//
//   Height. A single camera looking down measures position in the plane and
//   nothing about how tall a box is. The laser still owns that, which is the
//   argument for keeping both rather than replacing one with the other.
#pragma once

#include "sim/faults.hpp"
#include "sim/rng.hpp"
#include "sim/world.hpp"

namespace ppa {

struct CameraIntrinsics {
    // Defaults stand in until step 11 measures the real lens. They are the
    // values the self test recovered from a known camera, so they are a
    // plausible shape rather than an invented one.
    float fx{1196.7f};
    float fy{1196.8f};
    float cx{961.6f};
    float cy{541.1f};
    int width{1920};
    int height{1080};
};

struct CameraConfig {
    CameraIntrinsics k{};
    float mount_y{0.320f};      // lens height above the table, m
    float view_from_x{0.080f};  // field of view on the table, world x
    float view_to_x{0.400f};
    // Edge localisation noise, in pixels. A clean edge on a static scene
    // lands within a pixel or so; this is one sigma.
    float edge_noise_px{0.8f};
    // An edge pair closer than this many pixels is reported as one object.
    float min_separation_px{2.0f};
    // The visible boundary between two objects that are touching: the crease
    // and shadow line where two faces meet. This is the whole reason a camera
    // beats a height profile here, so it is a stated number rather than an
    // assumption buried in the code.
    //
    // Setting it to zero would say that two abutting boxes are optically
    // indistinguishable, which is only true for seamless, perfectly aligned,
    // identically lit surfaces. 0.8 mm is a cardboard edge under ordinary
    // lighting: about 3 pixels at this working distance, so resolvable, and
    // small enough that motion blur destroys it.
    float seam_m{0.0008f};
    // Below this exposure the detector starts missing edges entirely.
    float exposure_floor{0.45f};
    float exposure_ceiling{1.85f};
};

struct VisionDetection {
    float left_x{0.0f};    // world x of the object's left edge
    float right_x{0.0f};
    float centre_x{0.0f};
    float width_m{0.0f};
    bool valid{false};
};

struct VisionReport {
    static constexpr int kMax = kMaxBoxes + 1;
    VisionDetection obj[kMax]{};
    int count{0};
    bool frame_valid{false};   // false when the camera is silent or blinded
};

// Millimetres of table covered by one pixel at the working distance.
inline float mm_per_pixel(const CameraConfig& c) {
    return 1000.0f * c.mount_y / c.k.fx;
}

class VisionModel {
public:
    VisionModel(const CameraConfig& c, Rng& rng) : c_(c), rng_(rng) {}

    // One frame. Boxes are the truth; the model degrades them the way a lens
    // and a detector would, then reports edges.
    VisionReport capture(const Box* boxes, int n_boxes, const Faults& f);

    const CameraConfig& config() const { return c_; }

private:
    CameraConfig c_;
    Rng& rng_;
};

}  // namespace ppa

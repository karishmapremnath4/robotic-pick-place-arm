// Combining the laser sweep and the camera into one estimate of the table.
//
// WHY FUSE AT ALL
//
//   The two sensors do not measure the same thing well, and that is the whole
//   argument for carrying both.
//
//     laser   owns HEIGHT. It sweeps a line and reports a profile, so it is
//             the only sensor here that knows how tall a box is, which is
//             what the descent needs. Laterally it is coarse: 2 mm bins.
//
//     camera  owns LATERAL POSITION. One pixel covers a fraction of a
//             millimetre at the working distance, so it resolves a seam the
//             laser cannot see at all. It knows nothing about height,
//             because one camera looking down cannot.
//
//   So this is not redundancy. Each sensor supplies something the other
//   cannot, and the fused estimate is better in x than either alone while
//   still carrying the height only one of them has.
//
// HOW THE WEIGHTS ARE SET
//
//   Inverse variance. Two independent estimates of the same quantity combine
//   as
//
//       x_f     = (x_l/s_l^2 + x_c/s_c^2) / (1/s_l^2 + 1/s_c^2)
//       s_f^2   = 1 / (1/s_l^2 + 1/s_c^2)
//
//   which is the minimum variance unbiased combination, and the same algebra
//   the Kalman update in est/ uses. The point worth noticing is that s_f is
//   smaller than BOTH inputs, always. Adding a worse sensor still helps, as
//   long as its error is independent and its sigma is honest.
//
//   The sigmas are not guesses. The laser's comes from its bin size: a
//   reading quantised into 2 mm bins is uniform within the bin, so its
//   standard deviation is bin/sqrt(12). The camera's comes from its own
//   calibration: edge noise in pixels times millimetres per pixel, divided by
//   sqrt(2) because a centre is the mean of two independent edges.
//
// WHEN THEY DISAGREE
//
//   Averaging two sensors that disagree is how a cell confidently reaches
//   into the wrong place. So a disagreement larger than the combined sigma
//   allows is not averaged: it is reported.
//
//   The case that matters is already documented in this repository. Two boxes
//   of the same height pushed together are one continuous raised run, so the
//   laser reports a single wide object centred in the gap between them, and
//   the camera reports two. That is not noise. The camera is right, and the
//   fused report says so rather than splitting the difference.
#pragma once

#include "sim/vision_model.hpp"
#include "task/survey.hpp"

namespace ppa {

// Which sensors contributed to one fused object.
enum SourceBits : u8 {
    kSrcLaser = 1u << 0,
    kSrcCamera = 1u << 1,
};

struct FusedObject {
    float centre_x{0.0f};
    float sigma_x{0.0f};       // 1 sigma on centre_x, metres
    float top_y{0.0f};         // only meaningful when height_known
    float width_m{0.0f};
    bool height_known{false};  // false when the laser did not see this object
    bool disputed{false};      // the two sensors disagreed beyond the gate
    u8 sources{0};
};

struct FusionReport {
    FusedObject obj[kMaxObjects]{};
    int count{0};
    int n_both{0};
    int n_laser_only{0};
    int n_camera_only{0};
    int n_disputed{0};
    bool height_available{false};  // at least one object has a height
};

struct FusionConfig {
    // A reading quantised into bins of width w is uniform inside the bin, so
    // its standard deviation is w/sqrt(12), not w. Overstating a sensor's
    // sigma is safe; understating it makes the fused estimate overconfident.
    float sigma_laser_x_m{kBinM / 3.4641016f};   // sqrt(12)

    // Filled from the camera config at runtime, because it falls out of the
    // calibration rather than being chosen.
    float sigma_camera_x_m{0.00015f};

    // Association: a camera detection and a laser object are the same object
    // when they lie within this many combined sigmas of each other. Generous,
    // because the alternative to a slightly loose gate is two half-populated
    // reports of one box.
    float gate_sigma{40.0f};

    // Beyond this, the two are not measuring the same thing and the
    // disagreement is reported rather than averaged.
    float dispute_sigma{120.0f};

    // An absolute floor on the gate, so a pair of very confident sensors does
    // not fail to associate over a fraction of a millimetre.
    float gate_floor_m{0.012f};
};

// Sigma on a camera centre, from the calibration rather than from a guess.
// Two independent edges averaged, so the centre is sqrt(2) better than one.
inline float camera_sigma_x(const CameraConfig& c) {
    const float mm_px = mm_per_pixel(c);
    return (c.edge_noise_px * mm_px / 1.4142136f) * 0.001f;
}

FusionReport fuse(const Survey& laser, const VisionReport& cam,
                  const FusionConfig& cfg);

}  // namespace ppa

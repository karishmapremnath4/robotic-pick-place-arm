#include "task/fusion.hpp"

#include <cmath>

namespace ppa {

namespace {

// Nearest laser object to a camera detection, or -1. Nearest rather than
// index matched: the two sensors do not agree on how many objects there are,
// which is the entire reason this file exists, so matching by position in the
// list measures the bookkeeping instead of the sensors.
int nearest_laser(const Survey& s, float x, const bool* taken) {
    int best = -1;
    float best_d = 0.0f;
    for (int i = 0; i < s.object_count(); ++i) {
        if (taken[i]) continue;
        const float d = std::fabs(s.object(i).centre_x - x);
        if (best < 0 || d < best_d) { best = i; best_d = d; }
    }
    return best;
}

}  // namespace

FusionReport fuse(const Survey& laser, const VisionReport& cam,
                  const FusionConfig& cfg) {
    FusionReport out{};

    const float vl = cfg.sigma_laser_x_m * cfg.sigma_laser_x_m;
    const float vc = cfg.sigma_camera_x_m * cfg.sigma_camera_x_m;
    const float combined = std::sqrt(vl + vc);

    // Both gates are the larger of a sigma multiple and an absolute floor.
    // Two sensors this confident put a few sigmas inside a tenth of a
    // millimetre, and refusing to associate over that would split one box
    // into two half reports.
    const float gate = std::fmax(cfg.gate_sigma * combined, cfg.gate_floor_m);
    const float dispute = std::fmax(cfg.dispute_sigma * combined,
                                    cfg.gate_floor_m * 3.0f);

    bool taken[kMaxObjects] = {};
    const int n_laser = laser.object_count();

    // ---- camera detections first, each pulling in a laser object if it can
    if (cam.frame_valid) {
        for (int i = 0; i < cam.count && out.count < kMaxObjects; ++i) {
            if (!cam.obj[i].valid) continue;
            const float xc = cam.obj[i].centre_x;

            FusedObject f{};
            f.sources = kSrcCamera;
            f.width_m = cam.obj[i].width_m;

            const int j = nearest_laser(laser, xc, taken);
            const float d = (j >= 0)
                ? std::fabs(laser.object(j).centre_x - xc)
                : 0.0f;

            if (j >= 0 && d <= gate) {
                // Same object, seen by both. Inverse variance combine, and
                // take the height from the only sensor that has one.
                taken[j] = true;
                const float xl = laser.object(j).centre_x;
                f.centre_x = (xl / vl + xc / vc) / (1.0f / vl + 1.0f / vc);
                f.sigma_x = std::sqrt(1.0f / (1.0f / vl + 1.0f / vc));
                f.top_y = laser.object(j).top_y;
                f.height_known = true;
                f.sources |= kSrcLaser;
                ++out.n_both;
            } else if (j >= 0 && d <= dispute) {
                // Close enough to be the same object, too far apart to
                // average. Keep the camera's position, because lateral
                // position is what it is good at, and say the two disagreed.
                taken[j] = true;
                f.centre_x = xc;
                f.sigma_x = cfg.sigma_camera_x_m;
                f.top_y = laser.object(j).top_y;
                f.height_known = true;
                f.disputed = true;
                f.sources |= kSrcLaser;
                ++out.n_both;
                ++out.n_disputed;
            } else {
                // The laser never separated this one. The merged run it did
                // report will be matched by another camera detection or left
                // over, and either way this object has no height.
                f.centre_x = xc;
                f.sigma_x = cfg.sigma_camera_x_m;
                f.height_known = false;
                ++out.n_camera_only;
            }
            out.obj[out.count++] = f;
        }
    }

    // ---- laser objects the camera never saw
    for (int j = 0; j < n_laser && out.count < kMaxObjects; ++j) {
        if (taken[j]) continue;
        FusedObject f{};
        f.sources = kSrcLaser;
        f.centre_x = laser.object(j).centre_x;
        f.sigma_x = cfg.sigma_laser_x_m;
        f.top_y = laser.object(j).top_y;
        f.width_m = laser.object(j).width_m;
        f.height_known = true;
        ++out.n_laser_only;
        out.obj[out.count++] = f;
    }

    // When two camera detections both fell inside one merged laser run, the
    // laser's single object is consumed by the first of them and the second
    // comes out heightless. That is correct and it is worth flagging: the
    // laser did not resolve them, so neither of them is backed by a height
    // measurement that belongs to it alone.
    for (int i = 0; i < out.count; ++i) {
        if (out.obj[i].height_known) { out.height_available = true; break; }
    }

    return out;
}

}  // namespace ppa

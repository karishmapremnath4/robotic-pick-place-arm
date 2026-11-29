#include "sim/vision_model.hpp"

#include <algorithm>
#include <cmath>

namespace ppa {

namespace {

struct Edge {
    float x;
    bool rising;  // true at an object's left edge
};

// World x to image column. The camera looks straight down, so the mapping
// across the field of view is linear in x and the intrinsics only set the
// scale.
float x_to_px(const CameraConfig& c, float x) {
    const float span = c.view_to_x - c.view_from_x;
    return (x - c.view_from_x) / span * static_cast<float>(c.k.width);
}

float px_to_x(const CameraConfig& c, float px) {
    const float span = c.view_to_x - c.view_from_x;
    return c.view_from_x + px / static_cast<float>(c.k.width) * span;
}

}  // namespace

VisionReport VisionModel::capture(const Box* boxes, int n_boxes,
                                  const Faults& f) {
    VisionReport r{};

    if (f.cam_silent) return r;  // frame_valid stays false

    // Exposure. Outside the working band the detector stops finding edges at
    // all rather than finding them badly, which is how a real one behaves:
    // below the floor there is no contrast to threshold, above the ceiling
    // the highlights clip and the seam disappears into white.
    if (f.cam_exposure < c_.exposure_floor || f.cam_exposure > c_.exposure_ceiling) {
        return r;
    }
    // Inside the band, poor exposure costs edge precision rather than the
    // frame. Noise rises as contrast falls away from nominal.
    const float contrast = 1.0f - std::fabs(f.cam_exposure - 1.0f);
    const float noise_px = c_.edge_noise_px / std::max(0.25f, contrast);

    // Collect the edges of every box inside the field of view.
    Edge edges[2 * kMaxBoxes];
    int n_edges = 0;
    for (int i = 0; i < n_boxes && i < kMaxBoxes; ++i) {
        const Box& b = boxes[i];
        if (b.held) continue;  // in the gripper, not on the table
        const float l = static_cast<float>(b.x - b.half_w);
        const float rgt = static_cast<float>(b.x + b.half_w);
        if (rgt < c_.view_from_x || l > c_.view_to_x) continue;
        edges[n_edges++] = Edge{l, true};
        edges[n_edges++] = Edge{rgt, false};
    }
    if (n_edges == 0) {
        r.frame_valid = true;
        return r;
    }

    std::sort(edges, edges + n_edges,
              [](const Edge& a, const Edge& b) { return a.x < b.x; });

    // Occlusion hides a band on the left of the field, as a hand or a fixture
    // reaching in would. Edges behind it are simply not seen.
    const float occ_to = c_.view_from_x +
                         f.cam_occlusion_frac * (c_.view_to_x - c_.view_from_x);

    // Walk the edges, pairing a rising edge with the falling edge that closes
    // it. Two objects separated by less than the resolution limit merge, and
    // that limit is in PIXELS, which is the whole difference from the laser:
    // the camera does not care whether their heights match.
    const float blur = f.cam_blur_px;
    const float merge_px = c_.min_separation_px + blur;

    int depth = 0;
    float open_x = 0.0f;
    for (int i = 0; i < n_edges; ++i) {
        const Edge& e = edges[i];
        if (e.x < occ_to) {
            // Hidden behind the occluder. The edge never reaches the lens,
            // but an object straddling the boundary is still half visible:
            // the camera sees it emerging from behind whatever is in the way.
            // So the object opens at the occlusion boundary and is reported
            // clipped, narrower and with its centre shifted, which is what a
            // real detector returns. Leaving open_x unset here instead let a
            // stale value through and produced a nonsense 77 mm centre error.
            depth += e.rising ? 1 : -1;
            if (depth < 0) depth = 0;
            if (e.rising && depth == 1) open_x = occ_to;
            continue;
        }
        if (e.rising) {
            if (depth == 0) {
                // Does this edge merge with the object just closed?
                if (r.count > 0) {
                    // The optical boundary is at least the seam wide, even
                    // when the faces touch and the geometric gap is zero.
                    const float gap_m =
                        std::fmax(e.x - r.obj[r.count - 1].right_x, c_.seam_m);
                    const float gap_px =
                        gap_m / (c_.view_to_x - c_.view_from_x) *
                        static_cast<float>(c_.k.width);
                    if (gap_px < merge_px) {
                        // Reopen the previous object and absorb this one.
                        open_x = r.obj[r.count - 1].left_x;
                        --r.count;
                        ++depth;
                        continue;
                    }
                }
                open_x = e.x;
            }
            ++depth;
        } else {
            --depth;
            if (depth <= 0) {
                depth = 0;
                if (r.count >= VisionReport::kMax) break;
                // Edge localisation error, in pixels, converted back to world.
                const float jl = rng_.normal(noise_px + blur * 0.5f);
                const float jr = rng_.normal(noise_px + blur * 0.5f);
                const float l = px_to_x(c_, x_to_px(c_, open_x) + jl);
                const float rt = px_to_x(c_, x_to_px(c_, e.x) + jr);
                VisionDetection& d = r.obj[r.count++];
                d.left_x = l;
                d.right_x = rt;
                d.centre_x = 0.5f * (l + rt);
                d.width_m = rt - l;
                d.valid = true;
            }
        }
    }

    r.frame_valid = true;
    return r;
}

}  // namespace ppa

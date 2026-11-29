// Steps 14 and 15 check: does a camera see what the laser sweep cannot, and
// what happens to each when the other is broken?
//
// The README records two limitations that are really one:
//
//   Perception is range based, not vision.
//   One dimensional profiles merge adjacent objects unless their heights
//   differ.
//
// A laser sweeping a line builds a height profile and separates objects by a
// step in HEIGHT. Two boxes of the same height pushed together are a single
// raised run and come back as one wide object in the wrong place. A camera
// looking down separates them by LATERAL RESOLUTION instead, and does not
// care that the heights match.
//
// Scene by scene, both sensors are run on the same table and the answers are
// put side by side.
#include <cmath>
#include <cstdio>

#include "sim/vision_model.hpp"
#include "task/machine.hpp"

using namespace ppa;

namespace {

int g_failures = 0;

void check(const char* what, bool ok, const char* detail) {
    std::printf("  %-50s %s %s\n", what, ok ? "PASS" : "FAIL", detail);
    if (!ok) ++g_failures;
}

double run_survey(Machine& m, double max_s = 30.0) {
    m.start_survey();
    const int n = static_cast<int>(max_s / 1.0e-3);
    for (int i = 0; i < n; ++i) {
        m.cycle();
        if (m.survey().finished()) return i * 1.0e-3;
    }
    return -1.0;
}

// Copy the scene out of the world so the camera model can see it. The camera
// is given the truth and degrades it, exactly as the other device models are.
int scene_from(const Machine& m, Box* out) {
    int n = 0;
    for (int i = 0; i < kMaxBoxes; ++i) out[n++] = m.world().box(i);
    return n;
}

VisionReport look(const Machine& m, Rng& rng, const Faults& f,
                  const CameraConfig& cfg) {
    Box boxes[kMaxBoxes];
    const int n = scene_from(m, boxes);
    VisionModel cam(cfg, rng);
    return cam.capture(boxes, n, f);
}

void print_vision(const VisionReport& r) {
    if (!r.frame_valid) {
        std::printf("    vision: no usable frame\n");
        return;
    }
    std::printf("    vision: %d object(s)", r.count);
    for (int i = 0; i < r.count; ++i) {
        std::printf("   [%.1f mm wide at %.1f]", r.obj[i].width_m * 1000.0,
                    r.obj[i].centre_x * 1000.0);
    }
    std::printf("\n");
}

void print_laser(const Survey& s) {
    std::printf("    laser : %d object(s)", s.object_count());
    for (int i = 0; i < s.object_count(); ++i) {
        std::printf("   [%.1f mm wide at %.1f]", s.object(i).width_m * 1000.0,
                    s.object(i).centre_x * 1000.0);
    }
    std::printf("\n");
}

}  // namespace

int main() {
    char buf[220];
    Rng rng(20261129u);
    CameraConfig cfg{};
    Faults clean{};

    std::printf("camera: fx %.1f px, lens %.0f mm above the table, "
                "%.3f mm per pixel\n",
                cfg.k.fx, cfg.mount_y * 1000.0, mm_per_pixel(cfg));
    std::printf("        seam resolved at %.0f px = %.2f mm\n\n",
                cfg.min_separation_px,
                cfg.min_separation_px * mm_per_pixel(cfg));

    // ---------------------------------------------- the scene both handle
    std::printf("three boxes, 80 mm apart, same height\n");
    {
        Machine m;
        for (int i = 0; i < 1200; ++i) m.cycle();
        const VisionReport v = look(m, rng, clean, cfg);
        run_survey(m);
        print_laser(m.survey());
        print_vision(v);
        std::snprintf(buf, sizeof(buf), "laser %d, vision %d, 3 expected",
                      m.survey().object_count(), v.count);
        check("both find three separated boxes", 
              m.survey().object_count() == 3 && v.count == 3, buf);
    }

    // ------------------------------------------- the documented failure
    std::printf("\ntwo boxes of the SAME HEIGHT pushed together\n");
    std::printf("  (the case the README says the height profile cannot split)\n");
    {
        Machine m;
        // 50 mm boxes touching: centres 50 mm apart, one seam between them.
        m.world().place_box(0, 0.205, 0.025, 0.020);
        m.world().place_box(1, 0.255, 0.025, 0.020);
        m.world().place_box(2, 0.360, 0.025, 0.020);  // a third, well clear
        for (int i = 0; i < 1200; ++i) m.cycle();

        const VisionReport v = look(m, rng, clean, cfg);
        run_survey(m);
        print_laser(m.survey());
        print_vision(v);

        const int nl = m.survey().object_count();
        std::snprintf(buf, sizeof(buf),
                      "laser reports %d; the two touching boxes merge into one "
                      "%.0f mm object", nl,
                      nl > 0 ? m.survey().object(0).width_m * 1000.0 : 0.0);
        check("laser merges them, as the README says", nl == 2, buf);

        std::snprintf(buf, sizeof(buf), "vision reports %d", v.count);
        check("vision separates them", v.count == 3, buf);
    }

    // ------------------------------------------------ step 15: break it
    std::printf("\nbreaking the camera, three separated boxes each time\n");
    struct Case { const char* name; Faults f; };
    Case cases[] = {
        {"nominal",                Faults{}},
        {"underexposed, in band",  Faults{}},
        {"underexposed, below floor", Faults{}},
        {"overexposed, washed out",   Faults{}},
        {"motion blur 6 px",       Faults{}},
        {"left third occluded",    Faults{}},
        {"camera silent",          Faults{}},
    };
    cases[1].f.cam_exposure = 0.60f;
    cases[2].f.cam_exposure = 0.30f;
    cases[3].f.cam_exposure = 2.20f;
    cases[4].f.cam_blur_px = 6.0f;
    cases[5].f.cam_occlusion_frac = 0.33f;
    cases[6].f.cam_silent = true;

    const double truth_x[3] = {0.180, 0.260, 0.340};
    std::printf("  %-28s %8s %12s\n", "fault", "objects", "worst centre");
    for (const Case& c : cases) {
        Machine m;
        for (int i = 0; i < 400; ++i) m.cycle();
        // Average a few frames, as a real cell would.
        int found = 0;
        double worst = 0.0;
        bool any = false;
        for (int k = 0; k < 20; ++k) {
            const VisionReport v = look(m, rng, c.f, cfg);
            if (!v.frame_valid) continue;
            any = true;
            found = v.count;
            // Match each detection to its NEAREST true box. Pairing by
            // index silently reports a huge error the moment one object is
            // hidden, which measures the bookkeeping rather than the camera.
            for (int i = 0; i < v.count; ++i) {
                double best = 1e9;
                for (int t = 0; t < 3; ++t) {
                    best = std::fmin(best,
                                     std::fabs(v.obj[i].centre_x - truth_x[t]));
                }
                worst = std::fmax(worst, best);
            }
        }
        if (!any) {
            std::printf("  %-28s %8s %12s\n", c.name, "-", "no frame");
        } else {
            std::printf("  %-28s %8d %9.2f mm\n", c.name, found, worst * 1000.0);
        }
    }

    // ------------------- does a degraded fix still support a grip?
    std::printf("\npartial occlusion against the 12 mm grab tolerance\n");
    {
        Machine m;
        for (int i = 0; i < 400; ++i) m.cycle();
        Faults occ{};
        occ.cam_occlusion_frac = 0.33f;
        double worst = 0.0;
        for (int k = 0; k < 20; ++k) {
            const VisionReport v = look(m, rng, occ, cfg);
            if (!v.frame_valid) continue;
            for (int i = 0; i < v.count; ++i) {
                double best = 1e9;
                for (int t = 0; t < 3; ++t)
                    best = std::fmin(best,
                                     std::fabs(v.obj[i].centre_x - truth_x[t]));
                worst = std::fmax(worst, best);
            }
        }
        std::snprintf(buf, sizeof(buf),
                      "worst centre error %.1f mm against a 12.0 mm tolerance: "
                      "a half hidden box is seen but cannot be picked on vision "
                      "alone", worst * 1000.0);
        check("a clipped object is detected but mislocated", worst > 0.012, buf);
        std::printf("    the detection is not wrong about WHETHER something is\n"
                    "    there, only about where its centre is. The laser sweep\n"
                    "    is unobstructed and still has it to 1 mm.\n");
    }

    // --------------------------------- the argument for keeping both
    std::printf("\nfalling back when one sensor is gone\n");
    {
        Machine m;
        for (int i = 0; i < 1200; ++i) m.cycle();
        Faults blind{};
        blind.cam_silent = true;
        const VisionReport v = look(m, rng, blind, cfg);
        run_survey(m);
        std::snprintf(buf, sizeof(buf), "camera silent, laser found %d",
                      m.survey().object_count());
        check("laser still works with the camera blinded",
              !v.frame_valid && m.survey().object_count() == 3, buf);
    }
    {
        Machine m;
        m.faults().laser_silent = true;
        for (int i = 0; i < 400; ++i) m.cycle();
        const VisionReport v = look(m, rng, clean, cfg);
        std::snprintf(buf, sizeof(buf), "laser silent, camera found %d", v.count);
        check("camera still works with the laser silent",
              v.frame_valid && v.count == 3, buf);
    }

    std::printf("\n%s\n", g_failures == 0 ? "all checks pass"
                                          : "FAILURES ABOVE");
    return g_failures == 0 ? 0 : 1;
}

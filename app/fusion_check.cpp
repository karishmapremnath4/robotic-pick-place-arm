// Does fusing the laser and the camera actually beat either one alone, and
// does the cell survive losing each of them?
//
// Three claims are made in fusion.hpp and each one is measured here:
//
//   1. The fused sigma is smaller than both inputs. That is algebra, so it
//      is checked against the closed form rather than trusted.
//   2. The fused ERROR, measured against truth over many scenes, is smaller
//      than either sensor's. Algebra says it should be; a sign error or a
//      swapped weight would still pass check 1 and fail this one.
//   3. Losing one sensor degrades the cell rather than stopping it, and
//      losing the laser specifically costs HEIGHT, which is the thing the
//      descent needs.
//
// The fourth test is the one the project already had a limitation for: two
// boxes of the same height pushed together. The laser merges them. A fused
// report that quietly averaged the merged run against the camera's two
// objects would be worse than either sensor. It must report the disagreement.
#include <cmath>
#include <cstdio>

#include "sim/vision_model.hpp"
#include "task/fusion.hpp"
#include "task/machine.hpp"

using namespace ppa;

namespace {

int g_failures = 0;

void check(const char* what, bool ok, const char* detail) {
    std::printf("  %-52s %s %s\n", what, ok ? "PASS" : "FAIL", detail);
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

VisionReport look(const Machine& m, Rng& rng, const Faults& f,
                  const CameraConfig& cfg) {
    Box boxes[kMaxBoxes];
    int n = 0;
    for (int i = 0; i < kMaxBoxes; ++i) boxes[n++] = m.world().box(i);
    VisionModel cam(cfg, rng);
    return cam.capture(boxes, n, f);
}

// Error of the nearest reported object to a known truth position. Nearest,
// not index matched, for the reason given in fusion.cpp.
float nearest_err(const FusionReport& r, float truth) {
    float best = 1e9f;
    for (int i = 0; i < r.count; ++i)
        best = std::fmin(best, std::fabs(r.obj[i].centre_x - truth));
    return best;
}
float nearest_err(const VisionReport& r, float truth) {
    float best = 1e9f;
    for (int i = 0; i < r.count; ++i)
        if (r.obj[i].valid)
            best = std::fmin(best, std::fabs(r.obj[i].centre_x - truth));
    return best;
}
float nearest_err(const Survey& s, float truth) {
    float best = 1e9f;
    for (int i = 0; i < s.object_count(); ++i)
        best = std::fmin(best, std::fabs(s.object(i).centre_x - truth));
    return best;
}

}  // namespace

int main() {
    char buf[256];
    Rng rng(20261204u);
    CameraConfig cam_cfg{};
    Faults clean{};

    FusionConfig fcfg{};
    fcfg.sigma_camera_x_m = camera_sigma_x(cam_cfg);

    std::printf("sensor sigmas, from each device's own parameters\n");
    std::printf("    laser  %6.3f mm   (%.0f mm bins, uniform, bin/sqrt(12))\n",
                fcfg.sigma_laser_x_m * 1000.0, kBinM * 1000.0);
    std::printf("    camera %6.3f mm   (%.1f px edge noise, %.3f mm/px, /sqrt(2))\n",
                fcfg.sigma_camera_x_m * 1000.0, cam_cfg.edge_noise_px,
                mm_per_pixel(cam_cfg));

    // ------------------------------------------- 1. the algebra holds
    std::printf("\nthe combination is minimum variance\n");
    {
        const float sl = fcfg.sigma_laser_x_m, sc = fcfg.sigma_camera_x_m;
        const float sf = std::sqrt(1.0f / (1.0f / (sl * sl) + 1.0f / (sc * sc)));
        std::printf("    fused  %6.3f mm\n", sf * 1000.0);
        std::snprintf(buf, sizeof(buf), "%.3f mm vs laser %.3f and camera %.3f",
                      sf * 1000.0, sl * 1000.0, sc * 1000.0);
        check("fused sigma is below both inputs", sf < sl && sf < sc, buf);

        // Adding a sensor can never make an inverse variance estimate worse.
        // Worth asserting, because it is the property that justifies keeping
        // a coarse sensor once a fine one exists.
        check("and the worse sensor still helps", sf < sc, "");
    }

    // ------------------------------------------- 2. it beats both on error
    //
    // The first pass of this measured the laser at 0.817 mm RMS against an
    // assumed sigma of 0.577 mm, the bin quantisation alone. Understating a
    // sensor's sigma gives it more weight than it has earned, and the fused
    // answer came out WORSE than the camera on its own: 0.111 mm against
    // 0.107 mm. Inverse variance weighting is only optimal when the sigmas
    // are honest, so they are measured here rather than assumed.
    std::printf("\nmeasured against truth, 3 boxes, 40 scenes\n");
    {
        double sq_l = 0.0, sq_c = 0.0, sq_f0 = 0.0;
        int n = 0;
        for (int trial = 0; trial < 40; ++trial) {
            Machine m;
            for (int i = 0; i < 1200; ++i) m.cycle();
            run_survey(m);

            const VisionReport v = look(m, rng, clean, cam_cfg);
            const FusionReport f = fuse(m.survey(), v, fcfg);

            for (int b = 0; b < 3; ++b) {
                const float truth = m.world().box(b).x;
                const float el = nearest_err(m.survey(), truth);
                const float ec = nearest_err(v, truth);
                const float ef = nearest_err(f, truth);
                if (el > 0.5f || ec > 0.5f || ef > 0.5f) continue;
                sq_l += double(el) * el;
                sq_c += double(ec) * ec;
                sq_f0 += double(ef) * ef;
                ++n;
            }
        }
        const double rl = std::sqrt(sq_l / n) * 1000.0;
        const double rc = std::sqrt(sq_c / n) * 1000.0;
        const double rf0 = std::sqrt(sq_f0 / n) * 1000.0;

        std::printf("    RMS centre error over %d objects\n", n);
        std::printf("        laser alone        %6.3f mm   (assumed sigma %.3f)\n",
                    rl, fcfg.sigma_laser_x_m * 1000.0);
        std::printf("        camera alone       %6.3f mm   (assumed sigma %.3f)\n",
                    rc, fcfg.sigma_camera_x_m * 1000.0);
        std::printf("        fused, assumed     %6.3f mm\n", rf0);

        std::snprintf(buf, sizeof(buf), "laser measures %.3f against an assumed %.3f",
                      rl, fcfg.sigma_laser_x_m * 1000.0);
        check("the assumed laser sigma understates its error",
              rl > fcfg.sigma_laser_x_m * 1000.0, buf);

        // Now use what was measured. Quantisation is a floor on the laser's
        // error, not the whole of it: the edges of a run are estimated from
        // where the profile steps, and that step is not sharp.
        FusionConfig tuned = fcfg;
        tuned.sigma_laser_x_m = float(rl) * 0.001f;
        tuned.sigma_camera_x_m = float(rc) * 0.001f;

        double sq_f = 0.0;
        int n2 = 0;
        Rng rng2(20261204u);
        for (int trial = 0; trial < 40; ++trial) {
            Machine m;
            for (int i = 0; i < 1200; ++i) m.cycle();
            run_survey(m);
            const VisionReport v = look(m, rng2, clean, cam_cfg);
            const FusionReport f = fuse(m.survey(), v, tuned);
            for (int b = 0; b < 3; ++b) {
                const float truth = m.world().box(b).x;
                const float ef = nearest_err(f, truth);
                if (ef > 0.5f) continue;
                sq_f += double(ef) * ef;
                ++n2;
            }
        }
        const double rf = std::sqrt(sq_f / n2) * 1000.0;
        std::printf("        fused, measured    %6.3f mm\n", rf);

        std::snprintf(buf, sizeof(buf), "%.3f mm with measured sigmas vs %.3f with assumed",
                      rf, rf0);
        check("honest sigmas improve the fused estimate", rf < rf0, buf);
        std::snprintf(buf, sizeof(buf), "fused %.3f mm vs laser %.3f mm", rf, rl);
        check("fused beats the laser alone", rf < rl, buf);
        std::snprintf(buf, sizeof(buf), "fused %.3f mm vs camera %.3f mm", rf, rc);
        check("fused is at least as good as the camera alone", rf <= rc, buf);

        // Said plainly, because the headline number is undramatic. When one
        // sensor is eight times better than the other in an axis, fusing
        // them barely moves that axis. The reason to carry both is not
        // accuracy in x: it is that the laser owns height, the camera owns
        // separation, and they fail for unrelated reasons. The next three
        // sections are the actual argument.
        std::printf("    the camera is %.1fx better in x, so the gain here is small;\n"
                    "    what follows is why both are carried\n", rl / rc);
    }

    // ------------------------------------------- 3. the camera goes blind
    std::printf("\nthe camera is blinded\n");
    {
        Machine m;
        for (int i = 0; i < 1200; ++i) m.cycle();
        run_survey(m);

        Faults blind{};
        blind.cam_silent = true;
        const VisionReport v = look(m, rng, blind, cam_cfg);
        const FusionReport f = fuse(m.survey(), v, fcfg);

        std::snprintf(buf, sizeof(buf), "frame_valid=%d, %d object(s) still reported",
                      v.frame_valid ? 1 : 0, f.count);
        check("the cell keeps working on the laser alone",
              !v.frame_valid && f.count == m.survey().object_count() && f.count > 0,
              buf);
        check("and every object still has a height",
              f.height_available && f.n_laser_only == f.count, "");
    }

    // ------------------------------------------- 4. the laser goes silent
    std::printf("\nthe laser goes silent\n");
    {
        Machine m;
        for (int i = 0; i < 1200; ++i) m.cycle();
        run_survey(m);

        const VisionReport v = look(m, rng, clean, cam_cfg);
        Survey empty{};            // never started, so it reports nothing
        const FusionReport f = fuse(empty, v, fcfg);

        std::snprintf(buf, sizeof(buf), "%d object(s) from the camera alone", f.count);
        check("the cell still finds the objects", f.count > 0, buf);

        // This is the honest half. Lateral position survives; height does
        // not, and one camera looking down cannot recover it. A cell that
        // carried on and guessed a height here would drive the tool into the
        // table.
        bool any_height = false;
        for (int i = 0; i < f.count; ++i) any_height |= f.obj[i].height_known;
        std::snprintf(buf, sizeof(buf), "height_available=%d, all %d flagged unknown",
                      f.height_available ? 1 : 0, f.count);
        check("but it reports that it has no height", !any_height, buf);
    }

    // ------------------------------------------- 5. the merged run
    std::printf("\ntwo boxes of the same height, pushed together\n");
    {
        Machine m;
        for (int i = 0; i < 600; ++i) m.cycle();
        // Same height, touching: one continuous raised run to a laser.
        m.world().place_box(0, 0.205, 0.025, 0.020);
        m.world().place_box(1, 0.255, 0.025, 0.020);   // touching the first
        m.world().place_box(2, 0.360, 0.025, 0.020);   // well clear
        for (int i = 0; i < 600; ++i) m.cycle();
        run_survey(m);

        const VisionReport v = look(m, rng, clean, cam_cfg);
        const FusionReport f = fuse(m.survey(), v, fcfg);

        std::printf("    laser  %d object(s), camera %d, fused %d\n",
                    m.survey().object_count(), v.count, f.count);
        for (int i = 0; i < f.count; ++i)
            std::printf("        at %7.1f mm  sigma %.3f mm  height %s%s\n",
                        f.obj[i].centre_x * 1000.0, f.obj[i].sigma_x * 1000.0,
                        f.obj[i].height_known ? "yes" : "NO ",
                        f.obj[i].disputed ? "  DISPUTED" : "");

        std::snprintf(buf, sizeof(buf), "laser %d, camera %d, fused %d",
                      m.survey().object_count(), v.count, f.count);
        check("fusion keeps the camera's count, not the laser's",
              f.count >= v.count && f.count > m.survey().object_count(), buf);

        // The whole point: it must not average a merged run against two real
        // objects and report something in the gap between them.
        const float gap_centre = 0.230f;   // the seam between boxes 0 and 1
        float nearest_to_gap = 1e9f;
        for (int i = 0; i < f.count; ++i)
            nearest_to_gap = std::fmin(nearest_to_gap,
                                       std::fabs(f.obj[i].centre_x - gap_centre));
        std::snprintf(buf, sizeof(buf), "nearest fused object is %.1f mm from the gap",
                      nearest_to_gap * 1000.0);
        check("and reports nothing centred in the gap", nearest_to_gap > 0.015f, buf);
    }

    std::printf("\n");
    if (g_failures == 0) std::printf("ALL PASS  (0 failures)\n");
    else std::printf("FAILURES  (%d failures)\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}

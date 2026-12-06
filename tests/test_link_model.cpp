// Capsule link model, fitted model (include/puma/dh.hpp).
// Criteria fixed before the run (date: [fill in]):
//   1. Capsule endpoints equal the DH frame origins, to 1e-12 m, at 200 random poses (seed 3).
//   2. Link i length equals sqrt(a_i^2 + d_i^2) from dh.hpp, to 1e-9 m.
//   3. End of link i equals start of link i+1, to 1e-12 m.
//   4. Radius of link i equals LINK_RADII[i] * linkRadiusScale() exactly.
// Check 4 needs the scale hook from Section 3.7 in link_model.hpp. Without it, delete check 4.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <random>

#include "puma/collision/link_model.hpp"
#include "puma/dh.hpp"
#include "puma/kinematics.hpp"

int main() {
    std::mt19937 rng(3);
    std::array<std::uniform_real_distribution<double>, 6> dists;
    for (int i = 0; i < 6; ++i)
        dists[i] = std::uniform_real_distribution<double>(puma::PUMA560_DH[i].qmin,
                                                          puma::PUMA560_DH[i].qmax);

    double max_end_err = 0.0, max_len_err = 0.0, max_join_err = 0.0;
    bool radii_ok = true;

    for (int n = 0; n < 200; ++n) {
        puma::JointVector q;
        for (int i = 0; i < 6; ++i) q(i) = dists[i](rng);
        const auto caps = puma::linkCapsules(q);
        const auto frames = puma::forwardAllFrames(q);

        for (int i = 0; i < 6; ++i) {
            max_end_err = std::max(max_end_err,
                                   (caps[i].a - frames[i].block<3, 1>(0, 3)).norm());
            max_end_err = std::max(max_end_err,
                                   (caps[i].b - frames[i + 1].block<3, 1>(0, 3)).norm());

            const puma::DHLink& L = puma::PUMA560_DH[i];
            const double expected = std::sqrt(L.a * L.a + L.d * L.d);
            max_len_err = std::max(max_len_err,
                                   std::fabs((caps[i].b - caps[i].a).norm() - expected));

            if (caps[i].radius != puma::LINK_RADII[i] * puma::linkRadiusScale())
                radii_ok = false;
        }
        for (int i = 0; i + 1 < 6; ++i)
            max_join_err = std::max(max_join_err, (caps[i].b - caps[i + 1].a).norm());
    }

    int failed = 0;
    auto report = [&](bool ok, const char* name, double value, double tol) {
        std::printf("[%s] %-34s max %.3e (tolerance %.0e)\n",
                    ok ? "PASS" : "FAIL", name, value, tol);
        if (!ok) ++failed;
    };
    report(max_end_err < 1e-12, "endpoints_match_frame_origins", max_end_err, 1e-12);
    report(max_len_err < 1e-9, "length_is_sqrt_a2_plus_d2", max_len_err, 1e-9);
    report(max_join_err < 1e-12, "links_are_continuous", max_join_err, 1e-12);
    report(radii_ok, "radii_match_LINK_RADII_x_scale", radii_ok ? 0.0 : 1.0, 0.0);

    std::printf("\n%s (%d failed)\n", failed == 0 ? "ALL PASS" : "FAILURES", failed);
    return failed == 0 ? 0 : 1;
}
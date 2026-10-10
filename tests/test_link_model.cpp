#include <cmath>
#include <cstdio>

#include "puma/collision/link_model.hpp"
#include "puma/kinematics.hpp"

int main() {
    int failed = 0;
    auto report = [&](bool ok, const char* name) {
        std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
        if (!ok) ++failed;
    };

    puma::JointVector q;
    q << 0.2, 1.0, -0.8, 0.3, 0.5, 0.1;
    const auto caps = puma::linkCapsules(q);
    const auto frames = puma::forwardAllFrames(q);

    // Endpoints match frame origins (exact, same computation).
    bool endpoints_ok = true;
    for (int i = 0; i < 6; ++i) {
        endpoints_ok = endpoints_ok &&
            (caps[i].a - frames[i].block<3, 1>(0, 3)).norm() < 1e-12 &&
            (caps[i].b - frames[i + 1].block<3, 1>(0, 3)).norm() < 1e-12;
    }
    report(endpoints_ok, "endpoints_match_frame_origins");

    // Continuity: link i ends where link i+1 starts.
    bool continuous = true;
    for (int i = 0; i + 1 < 6; ++i) {
        continuous = continuous && (caps[i].b - caps[i + 1].a).norm() < 1e-12;
    }
    report(continuous, "links_are_continuous");

    // Radii are assigned in order.
    bool radii_ok = true;
    for (int i = 0; i < 6; ++i) radii_ok = radii_ok && caps[i].radius == puma::LINK_RADII[i];
    report(radii_ok, "radii_assigned_per_link");

    // Zero-pose sanity: link 2 runs along +x, length a2 = 0.4318.
    puma::JointVector z = puma::JointVector::Zero();
    const auto zc = puma::linkCapsules(z);
    report(std::fabs((zc[1].b - zc[1].a).norm() - 0.4318) < 1e-9,
           "zero_pose_link2_length_0.4318");

    // Wrist links 5 and 6 have zero length (no offset in the DH table).
    report((zc[4].b - zc[4].a).norm() < 1e-12 && (zc[5].b - zc[5].a).norm() < 1e-12,
           "wrist_links_zero_length");

    std::printf("\n%s (%d failed)\n", failed == 0 ? "ALL PASS" : "FAILURES", failed);
    return failed == 0 ? 0 : 1;
}

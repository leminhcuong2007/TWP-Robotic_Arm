#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <random>

#include "puma/collision/capsule_checker.hpp"
#include "puma/dh.hpp"
#include "puma/planning/rrt_connect.hpp"
#include "puma/types.hpp"

namespace {

puma::JointVector randomConfig(std::mt19937& rng) {
    puma::JointVector q = puma::JointVector::Zero();
    for (int i = 0; i < 6; ++i) {
        std::uniform_real_distribution<double> d(puma::PUMA560_DH[i].qmin,
                                                 puma::PUMA560_DH[i].qmax);
        q(i) = d(rng);
    }
    return q;
}

}  // namespace

int main() {
    using namespace puma;
    const int wanted = 10;
    const double edge_tol = 1e-9;

    std::mt19937 rng(2024);
    std::uniform_real_distribution<double> ux(0.2, 0.6), uy(-0.4, 0.4), uz(0.3, 1.1);

    int valid = 0, solved = 0, bad = 0, attempts = 0;
    while (valid < wanted && attempts < 500) {
        ++attempts;
        const Vec3 center(ux(rng), uy(rng), uz(rng));
        CapsuleChecker chk({Sphere{center, 0.08}});

        // Start and goal must both be free in this scene.
        JointVector qs = JointVector::Zero();
        JointVector qg = JointVector::Zero();
        bool found = false;
        for (int t = 0; t < 200 && !found; ++t) {
            qs = randomConfig(rng);
            qg = randomConfig(rng);
            found = !chk.inCollision(qs) && !chk.inCollision(qg);
        }
        if (!found) continue;
        ++valid;

        PlanOptions o;
        o.seed = static_cast<std::uint32_t>(valid);
        o.max_iterations = 20000;

        const PlanResult r = planRRTConnect(qs, qg, chk, o);
        if (!r.ok) {
            std::printf("scene %2d: no path (%s)\n", valid, r.reason);
            continue;
        }
        ++solved;

        // Verify: endpoints, every sample free, and no step longer than edge_step.
        bool good = (r.path.front() - qs).norm() < 1e-12 &&
                    (r.path.back() - qg).norm() < 1e-12;
        double max_step = 0.0;
        for (std::size_t i = 0; i < r.path.size(); ++i) {
            if (chk.inCollision(r.path[i])) good = false;
            if (i > 0)
                max_step = std::max(max_step,
                                    (r.path[i] - r.path[i - 1]).cwiseAbs().maxCoeff());
        }
        good = good && max_step <= o.edge_step + edge_tol;
        if (!good) ++bad;

        std::printf("scene %2d: %4zu samples, %5zu iterations, max step %.4f rad [%s]\n",
                    valid, r.path.size(), r.iterations, max_step, good ? "ok" : "BAD");
    }

    const bool pass = valid == wanted && solved >= 9 && bad == 0;
    std::printf("\nscenes: %d, solved: %d, bad paths: %d\n", valid, solved, bad);
    std::printf("%s\n", pass ? "ALL PASS" : "FAILURES");
    return pass ? 0 : 1;
}

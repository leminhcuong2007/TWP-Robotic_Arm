#include <algorithm>
#include <cstdio>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/measured_parts.hpp"
#include "puma/types.hpp"

int main() {
    using namespace puma;
    JointVector q;
    for (int i = 0; i < 6; ++i) q(i) = kCheckQ[i];

    const std::vector<Vec3> c = measuredPieceCentroids(q);
    double worst = 0.0;
    for (std::size_t p = 0; p < kPartPieces.size(); ++p) {
        const Vec3 want(kCheckCentroids[3 * p], kCheckCentroids[3 * p + 1], kCheckCentroids[3 * p + 2]);
        const double err = (c[p] - want).norm();
        worst = std::max(worst, err);
        std::printf("piece %2zu link %d frame %d  err %.6f m\n",
                    p, kPartPieces[p].link, kPartPieces[p].dh_frame, err);
    }
    std::printf("worst %.6f m\n", worst);
    return worst < 1e-6 ? 0 : 1;
}
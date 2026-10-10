#include "puma/planning/retime.hpp"

#include "puma/trajectory.hpp"

namespace puma {

RetimeResult retimeWaypoints(const std::vector<JointVector>& waypoints,
                             std::size_t steps_per_segment,
                             const CollisionChecker& checker) {
    RetimeResult r;
    if (waypoints.size() < 2) {
        r.reason = "need at least 2 waypoints";
        return r;
    }
    if (steps_per_segment < 2) {
        r.reason = "need at least 2 steps per segment";
        return r;
    }

    for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
        const TrajectoryResult seg =
            quinticJointPath(waypoints[i], waypoints[i + 1], steps_per_segment, checker);
        if (!seg.ok) {
            r.q.clear();
            r.reason = seg.reason;
            return r;
        }
        // Each segment starts on the previous segment's last sample, so skip that duplicate.
        for (std::size_t k = (i == 0 ? 0 : 1); k < seg.q.size(); ++k) {
            r.q.push_back(seg.q[k]);
        }
    }

    r.ok = true;
    return r;
}

}  // namespace puma

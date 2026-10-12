#include "puma/collision/compound_obstacle.hpp"

#include <limits>
#include <utility>

namespace puma {

CompoundObstacle makeCompound(std::string name, std::vector<ConvexShape> pieces) {
    CompoundObstacle ob;
    ob.name = std::move(name);
    ob.hull = ConvexShape::makeUnion(pieces);  // copy: the hull holds its own references
    ob.pieces = std::move(pieces);
    return ob;
}

bool compoundIntersect(const ConvexShape& shape, const CompoundObstacle& ob) {
    // The hull contains every piece, so a miss against the hull is a miss against all pieces.
    if (!convexIntersect(shape, ob.hull)) return false;
    for (const ConvexShape& piece : ob.pieces) {
        if (convexIntersect(shape, piece)) return true;
    }
    return false;
}

double compoundDistance(const ConvexShape& shape, const CompoundObstacle& ob) {
    double best = std::numeric_limits<double>::infinity();
    for (const ConvexShape& piece : ob.pieces) {
        const double d = convexDistance(shape, piece);
        if (d < best) best = d;
    }
    return best;
}

bool sceneIntersect(const ConvexShape& shape, const std::vector<CompoundObstacle>& scene) {
    for (const CompoundObstacle& ob : scene) {
        if (compoundIntersect(shape, ob)) return true;
    }
    return false;
}

}  // namespace puma

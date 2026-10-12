#pragma once

#include <string>
#include <vector>

#include "puma/collision/convex_shape.hpp"

namespace puma {

// An obstacle built from several convex pieces, for example a table: one top and four legs.
// It collides with a shape if any piece does. The hull is never the collision shape. It only
// lets the exact test skip obstacles that are clearly far away.
struct CompoundObstacle {
    std::string name;
    std::vector<ConvexShape> pieces;
    ConvexShape hull;  // convex hull of all pieces; contains the gaps between them
};

CompoundObstacle makeCompound(std::string name, std::vector<ConvexShape> pieces);

// Exact test: hull first as a quick reject, then every piece.
bool compoundIntersect(const ConvexShape& shape, const CompoundObstacle& ob);

// Smallest separation from the shape to any piece (m). Zero if touching.
// +infinity for an obstacle with no pieces.
double compoundDistance(const ConvexShape& shape, const CompoundObstacle& ob);

// True if the shape touches any obstacle in the scene.
bool sceneIntersect(const ConvexShape& shape, const std::vector<CompoundObstacle>& scene);

}  // namespace puma

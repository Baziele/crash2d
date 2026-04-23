#include "../../include/solver/projection.h"
#include <algorithm>

Projection::Projection() : min(0), max(0) {}
Projection::Projection(float min, float max) : min(min), max(max) {}

bool Projection::overlaps(const Projection &other) const
{
    // Edge-touching intervals count as contact so resting collisions are
    // not silently dropped by the SAT early-out.
    return std::max(min, other.min) <= std::min(max, other.max);
}

float Projection::getOverlap(const Projection &other) const
{
    return std::max(0.0f, std::min(max, other.max) - std::max(min, other.min));
}

#include "../../include/solver/projection.h"
#include <algorithm>

Projection::Projection(float min, float max) : min(min), max(max) {};
Projection::Projection() : min(0), max(0) {};
bool Projection::overlaps(const Projection &other) const
{
    // !(max < other.min || min > other.max);
    return std::max(min, other.min) <= std::min(max, other.max);
}

float Projection::getOverlap(const Projection &other) const
{
    return std::max(0.0f, std::min(max, other.max) - std::max(min, other.min));
}
#pragma once

struct Projection
{
    float min;
    float max;
    Projection();
    Projection(float min, float max);
    bool overlaps(const Projection &other) const;
    float getOverlap(const Projection &other) const;
};
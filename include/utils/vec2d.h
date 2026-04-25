#pragma once

class Vec2d
{
public:
    float x, y;

    Vec2d();
    Vec2d(float x, float y);

    Vec2d operator+(const Vec2d &other) const;
    Vec2d operator-(const Vec2d &other) const;
    Vec2d operator*(float scalar) const;

    // Dot product. operator*(Vec2d) is kept as a thin alias for legacy call
    // sites, but prefer dot() for clarity (operator* would otherwise also
    // mean scalar multiplication).
    float dot(const Vec2d &other) const;
    float operator*(const Vec2d &other) const;

    // 2D scalar cross product: x1*y2 - y1*x2. Sign encodes winding.
    float cross(const Vec2d &other) const;
    Vec2d cross(float scalar) const;
    float length() const;
    float distance(const Vec2d &other) const;
    float angle() const;
    
    Vec2d normalize() const;
    Vec2d perpendicular() const;
    Vec2d inversePerpendicular() const;
};

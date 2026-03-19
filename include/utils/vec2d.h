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

    float operator*(const Vec2d &other) const;

    float length() const;

    float distance(const Vec2d &other) const;

    float angle() const;
    Vec2d normalize() const;
    Vec2d perpendicular() const;
};
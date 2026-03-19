#include <cmath>
#include "../../include/utils/vec2d.h"

Vec2d::Vec2d() : x(0), y(0) {}
Vec2d::Vec2d(float x, float y) : x(x), y(y) {}

Vec2d Vec2d::operator+(const Vec2d &other) const
{
    return Vec2d(x + other.x, y + other.y);
}

Vec2d Vec2d::operator-(const Vec2d &other) const
{
    return Vec2d(x - other.x, y - other.y);
}

Vec2d Vec2d::operator*(float scalar) const
{
    return Vec2d(x * scalar, y * scalar);
}

float Vec2d::operator*(const Vec2d &other) const
{
    return (x * other.x) + (y * other.y);
}

float Vec2d::length() const
{
    return sqrt(x * x + y * y);
}

float Vec2d::distance(const Vec2d &other) const
{
    return (*this - other).length();
}

float Vec2d::angle() const
{
    return atan2(y, x);
}

Vec2d Vec2d::normalize() const
{
    float len = length();
    if (len == 0)
        return Vec2d(0, 0);
    return Vec2d(x / len, y / len);
}
Vec2d Vec2d::perpendicular() const
{
    return Vec2d(-y, x);
}
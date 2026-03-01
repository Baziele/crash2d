#include <cmath>
#include "../../include/utils/vec2d.h"
class Vec2d {
    public:
    float x, y;
    
    Vec2d():x(0), y(0) {}
    Vec2d(float x, float y): x(x), y(y) {}

    Vec2d operator+(const Vec2d& other) const {
        return Vec2d(x + other.x, y + other.y);
    }

    Vec2d operator-(const Vec2d& other) const {
        return Vec2d(x - other.x, y - other.y);
    }
    
    Vec2d operator*(float scalar) const {
        return Vec2d(x * scalar, y * scalar);
    }

    float length() const {
        return sqrt(x*x + y*y);
    }

    float distance(const Vec2d& other) const {
        return (*this - other).length();
    }

    float angle() const {
        return atan2(y, x);
    }

}
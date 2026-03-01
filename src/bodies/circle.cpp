#include "../../include/utils/vec2d.h"


class Circle {
    public: 
    Vec2d center;
    float radius;

    Circle() : center(0, 0), radius(1) {}
    Circle(Vec2d center, float radius) : center(center), radius(radius) {}
}
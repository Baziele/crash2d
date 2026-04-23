#pragma once

#include "../../include/utils/vec2d.h"
#include "body.h"

class Circle : public Body
{
public:
    float radius;
    BodyType TYPE = BodyType::CIRCLE;

    Circle();
    Circle(Vec2d center, float radius, const Properties &bodyProperties);
};

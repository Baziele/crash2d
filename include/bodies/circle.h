#pragma once

#include "../../include/utils/vec2d.h"
#include "body.h"

class Circle : public Body
{
public:
    // Vec2d center;
    // Vec2d oldCenter;
    float radius;
    BodyType TYPE = BodyType::CIRCLE;
    // float orientation; // Angle in degrees
    // float oldOrientation;

    Circle();
    Circle(Vec2d center, float radius, const Properties &bodyProperties);
    // void update(float deltaTime);
    // void setVelocity(Vec2d velocity);
    // void setAngularVelocity(float angularVelocity);
};
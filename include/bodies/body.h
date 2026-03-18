#pragma once

#include "../../include/utils/vec2d.h"

#include <vector>

class Body
{
public:
    Vec2d center;
    Vec2d oldCenter;
    float orientation; // Angle in degrees
    float oldOrientation;
    float mass;
    enum BodyType
    {
        NONE,
        CIRCLE,
        POLYGON
    };
    bool colliding = false;

    BodyType TYPE = BodyType::NONE;

    Body();
    virtual ~Body() = default;

    void update(float deltaTime);
    void setVelocity(Vec2d velocity);
    void setAngularVelocity(float angularVelocity);
    void applyForce(Vec2d force);
    void applyForce(Vec2d force, Vec2d point);
    void applyTorque(float torque);
    void setMass(float mass);
    void setColliding(bool colliding) { this->colliding = colliding; }
};
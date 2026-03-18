#include "../../include/utils/vec2d.h"
#include "../../include/bodies/circle.h"
#include <stdio.h>

Circle::Circle() : radius(1)
{
    center = Vec2d(0, 0);
    oldCenter = Vec2d(0, 0);
    orientation = 0;
    oldOrientation = 0;
    mass = 1.0f;
}
Circle::Circle(Vec2d center, float radius) : radius(radius)
{
    this->center = center;
    oldCenter = center;
    orientation = 0;
    oldOrientation = 0;
    mass = 1.0f;
}
// void Circle::update(float deltaTime)
// {
//     // Linear Velovity
//     Vec2d velocity = center - oldCenter;
//     oldCenter = center;         // Store the current position as oldCenter for the next update
//     center = center + velocity; // Vec2d(0, 9.81) * deltaTime * deltaTime; // Adding gravity effect
//     printf(" with velocity (%.2f, %.2f)\n", velocity.x, velocity.y);

//     // Angular velocity
//     float angluarAcceleration = orientation - oldOrientation;
//     oldOrientation = orientation;
//     orientation = orientation + angluarAcceleration;
// }

// void Circle::setVelocity(Vec2d velocity)
// {
//     oldCenter = center - velocity;
// }

// void Circle::setAngularVelocity(float angularVelocity)
// {
//     oldOrientation = orientation - angularVelocity;
// }
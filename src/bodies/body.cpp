#include "../../include/utils/vec2d.h"
#include "../../include/bodies/body.h"
#include <stdio.h>
#include <cmath>

Body::Body() : center(0, 0), oldCenter(0, 0), orientation(0), oldOrientation(0), mass(1.0f) {}

void Body::update(float deltaTime)
{
    // Linear Velovity
    deltaTime = deltaTime * 10;
    Vec2d velocity = center - oldCenter;
    oldCenter = center;         // Store the current position as oldCenter for the next update
    center = center + velocity; //+ Vec2d(0, 9.81) * deltaTime * deltaTime; // Adding gravity effect
    // printf(" with velocity (%.2f, %.2f)\n", velocity.x, velocity.y);

    // Angular velocity
    float angluarAcceleration = orientation - oldOrientation;
    oldOrientation = orientation;
    orientation = orientation + angluarAcceleration;
}

void Body::setVelocity(Vec2d velocity)
{
    oldCenter = center - velocity;
}

void Body::setAngularVelocity(float angularVelocity)
{
    oldOrientation = orientation - angularVelocity;
}

void Body::applyForce(Vec2d force)
{
    Vec2d acceleration = force * (1.0f / mass);
    setVelocity((center - oldCenter) + acceleration);
}

void Body::applyForce(Vec2d force, Vec2d point)
{
    applyForce(force);
    Vec2d r = point - center;                     // Lever arm
    float torque = r.x * force.y - r.y * force.x; // 2D cross product
    applyTorque(torque);
}

void Body::applyTorque(float torque)
{
    // For simplicity, we assume a moment of inertia of 1.0f
    float angularAcceleration = torque; // / momentOfInertia;
    setAngularVelocity((orientation - oldOrientation) + angularAcceleration);
}

void Body::setMass(float mass)
{
    this->mass = mass;
}

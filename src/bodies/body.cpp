#include "../../include/utils/vec2d.h"
#include "../../include/bodies/body.h"
#include <stdio.h>
#include <cmath>

Body::Body() : center(0, 0), oldCenter(0, 0), orientation(0), oldOrientation(0) {}

void Body::update(float deltaTime, Vec2d gravity)
{
    if (m_isStatic)
        return;

    // Linear Velovity
    deltaTime = deltaTime;
    Vec2d velocity = center - oldCenter;
    oldCenter = center;                                           // Store the current position as oldCenter for the next update
    center = center + velocity + gravity * deltaTime * deltaTime; // Adding gravity effect
    // printf(" with velocity (%.2f, %.2f)\n", velocity.x, velocity.y);

    // Angular velocity
    float angluarAcceleration = orientation - oldOrientation;
    oldOrientation = orientation;
    orientation = orientation + angluarAcceleration;
}

void Body::setVelocity(Vec2d velocity)
{
    if (m_isStatic)
        return;
    oldCenter = center - velocity;
}

void Body::setAngularVelocity(float angularVelocity)
{
    if (m_isStatic)
        return;
    oldOrientation = orientation - angularVelocity;
}

void Body::applyForce(Vec2d force)
{
    if (m_isStatic)
        return;

    Vec2d acceleration = force * (1.0f / m_mass);
    setVelocity((center - oldCenter) + acceleration);
}

void Body::applyForce(Vec2d force, Vec2d point)
{
    if (m_isStatic)
        return;

    applyForce(force);
    Vec2d r = point - center;                     // Lever arm
    float torque = r.x * force.y - r.y * force.x; // 2D cross product
    applyTorque(torque);
}

void Body::applyTorque(float torque)
{
    if (m_isStatic)
        return;

    // For simplicity, we assume a moment of inertia of 1.0f
    float angularAcceleration = torque / this->getMomentOfInertia();
    setAngularVelocity((orientation - oldOrientation) + angularAcceleration);
}

void Body::setMass(float mass)
{
    this->m_mass = mass;
}

void Body::setProperties(const Properties &properties)
{
    setMass(properties.mass);
    setFriction(properties.friction);
    setRestitution(properties.restitution);
    setDrag(properties.drag);
    setStatic(properties.isStatic);
}

float Body::getAngularVelocity() const
{
    return orientation - oldOrientation; // Only z-axis rotation in 2D
}

Vec2d Body::getVelocity() const
{
    return center - oldCenter;
}

void Body::rotate(float angle)
{
    float angularVelocity = getAngularVelocity();
    setOrientation(orientation + angle);
    setAngularVelocity(angularVelocity); // Preserve angular velocity after rotation
}
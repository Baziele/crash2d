#pragma once

#include "../../include/utils/vec2d.h"

#include <vector>

struct Properties
{
    float mass = 1.0f;
    float friction = 0.5f;
    float restitution = 0.0f; // Bounciness
    float drag = 0.01f;
    bool isStatic = false;
};

class Body
{
public:
    Vec2d center;
    Vec2d oldCenter;
    float orientation; // Angle in degrees
    float oldOrientation;
    enum BodyType
    {
        NONE,
        CIRCLE,
        POLYGON
    };
    bool colliding = false;

    BodyType TYPE = BodyType::NONE;

protected:
    float m_mass;
    float m_friction;
    float m_restitution;
    float m_drag;
    bool m_isStatic;

public:
    Body();
    virtual ~Body() = default;

    void update(float deltaTime, Vec2d gravity);
    Vec2d getVelocity() const;
    float getAngularVelocity() const;
    void setVelocity(Vec2d velocity);
    void setAngularVelocity(float angularVelocity);
    void applyForce(Vec2d force);
    void applyForce(Vec2d force, Vec2d point);
    void applyTorque(float torque);
    void setMass(float mass);
    void setColliding(bool colliding) { this->colliding = colliding; }
    float getMass() const { return m_mass; }
    float getInverseMass() const { return (m_isStatic || m_mass <= 0.0f) ? 0.0f : 1.0f / m_mass; }
    float getFriction() const { return m_friction; }
    float getRestitution() const { return m_restitution; }
    float getDrag() const { return m_drag; }
    bool isStatic() const { return m_isStatic; }
    void setProperties(const Properties &properties);
    void setFriction(float friction) { this->m_friction = friction; }
    void setRestitution(float restitution) { this->m_restitution = restitution; }
    void setDrag(float drag) { this->m_drag = drag; }
    void setStatic(bool isStatic) { m_isStatic = isStatic; }
    // Obeject looses its angular velocity when orientation is set directly, so we also update oldOrientation to prevent sudden jumps in angular velocity.
    void setOrientation(float orientation)
    {
        this->orientation = orientation;
        this->oldOrientation = orientation;
    }
    void rotate(float angle);
    virtual float getMomentOfInertia() const { return 0.0f; };
};
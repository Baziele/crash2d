#include "../../include/utils/vec2d.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/shape.h"
#include <cmath>

namespace
{
constexpr float kDegToRad = static_cast<float>(M_PI) / 180.0f;
constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);
}

Body::Body()
    : center(0, 0), velocity(0, 0), orientationRad(0), angularVelocity(0),
      m_mass(1.0f), m_inertia(0.0f), m_friction(0.5f), m_restitution(0.0f),
      m_drag(0.01f), m_isStatic(false), m_isCollidable(true),
      m_forceAccum(0, 0), m_torqueAccum(0.0f) {}

void Body::integrateForces(float deltaTime, Vec2d gravity)
{
    if (m_isStatic)
    {
        m_forceAccum = Vec2d(0, 0);
        m_torqueAccum = 0.0f;
        return;
    }

    // Per-step semi-implicit Euler: v_{n+1} = v_n + a * dt^2. The dt^2 (not dt)
    // keeps velocity in per-step displacement units, matching the previous
    // Position-Verlet convention so external callers and the mouse joint keep
    // using per-step magnitudes unchanged.
    Vec2d acceleration = gravity;
    if (m_mass > 0.0f)
        acceleration = acceleration + m_forceAccum * (1.0f / m_mass);
    velocity = velocity + acceleration * (deltaTime * deltaTime);

    if (m_inertia > 0.0f)
        angularVelocity += (m_torqueAccum / m_inertia) * (deltaTime * deltaTime);

    m_forceAccum = Vec2d(0, 0);
    m_torqueAccum = 0.0f;
}

void Body::integrateVelocities()
{
    if (m_isStatic)
        return;
    center = center + velocity;
    orientationRad = orientationRad + angularVelocity;
}

void Body::update(float deltaTime, Vec2d gravity)
{
    integrateForces(deltaTime, gravity);
    integrateVelocities();
}

bool Body::containsPoint(const Vec2d &point) const
{
    for (const auto &shape : shapes)
    {
        if (shapeContainsPoint(shape, point, center, orientationRad))
            return true;
    }
    return false;
}

void Body::addShape(Shape shape)
{
    shapes.push_back(std::move(shape));
}

void Body::finalize()
{
    if (shapes.empty())
        return;

    // Compute total area and area-weighted centroid in local space.
    float totalArea = 0.0f;
    Vec2d centroid(0, 0);
    for (const auto &shape : shapes)
    {
        float a = shapeArea(shape);
        Vec2d c = shapeCentroidLocal(shape);
        centroid = centroid + c * a;
        totalArea += a;
    }
    if (totalArea <= 0.0f)
        return;
    centroid = centroid * (1.0f / totalArea);

    // Derive uniform density from the authored total mass.
    float density = m_mass / totalArea;

    // Shift shape local coords so the centre of mass sits at the body
    // origin. This is required for correct Verlet rotation (the integrator
    // spins about body.center, which must be the COM).
    if (centroid.length() > 1e-6f)
    {
        for (auto &shape : shapes)
        {
            if (auto *cs = std::get_if<CircleShape>(&shape))
                cs->offset = cs->offset - centroid;
            else if (auto *ps = std::get_if<PolygonShape>(&shape))
                for (auto &v : ps->vertices)
                    v = v - centroid;
        }
        // Keep world-space appearance: move body.center to the old COM.
        // Velocity (per-step) is unaffected by a one-off position shift.
        center = center + centroid;
    }

    // Inertia about the COM (= body origin after re-centering).
    m_inertia = 0.0f;
    for (const auto &shape : shapes)
        m_inertia += shapeInertiaAboutOrigin(shape, density);
}

Vec2d Body::getVelocity() const
{
    return velocity;
}

void Body::setVelocity(Vec2d velocity)
{
    if (m_isStatic)
        return;
    this->velocity = velocity;
}

float Body::getAngularVelocityRad() const
{
    return angularVelocity;
}

float Body::getAngularVelocityDeg() const
{
    return getAngularVelocityRad() * kRadToDeg;
}

void Body::setAngularVelocityRad(float angularVelocityRad)
{
    if (m_isStatic)
        return;
    angularVelocity = angularVelocityRad;
}

void Body::setAngularVelocityDeg(float angularVelocityDeg)
{
    setAngularVelocityRad(angularVelocityDeg * kDegToRad);
}

float Body::getOrientationDeg() const
{
    return orientationRad * kRadToDeg;
}

void Body::setOrientationRad(float orientationRad)
{
    this->orientationRad = orientationRad;
    this->angularVelocity = 0.0f;
}

void Body::setOrientationDeg(float orientationDeg)
{
    setOrientationRad(orientationDeg * kDegToRad);
}

void Body::applyForce(Vec2d force)
{
    if (m_isStatic || m_mass <= 0.0f)
        return;

    // Accumulate; update() integrates the total once per step.
    m_forceAccum = m_forceAccum + force;
}

void Body::applyForce(Vec2d force, Vec2d point)
{
    if (m_isStatic)
        return;

    applyForce(force);
    Vec2d leverArm = point - center;
    float torque = leverArm.x * force.y - leverArm.y * force.x;
    m_torqueAccum += torque;
}

void Body::applyTorque(float torque)
{
    if (m_isStatic)
        return;

    // Accumulate; update() integrates the total once per step. Torque on a
    // body with (near) infinite inertia has no effect.
    if (m_inertia <= 0.0f)
        return;

    m_torqueAccum += torque;
}

void Body::setMass(float mass)
{
    m_mass = mass;
}

void Body::setProperties(const Properties &properties)
{
    setMass(properties.mass);
    setFriction(properties.friction);
    setRestitution(properties.restitution);
    setDrag(properties.drag);
    setStatic(properties.isStatic);
    setCollidable(properties.isCollidable);
}

void Body::rotateRad(float angleRad)
{
    // Pure rotation: keep current angular velocity, advance orientation. The
    // old Position-Verlet form zeroed and restored angular velocity; with an
    // explicit field we just add and leave velocity untouched.
    orientationRad += angleRad;
}

void Body::rotateDeg(float angleDeg)
{
    rotateRad(angleDeg * kDegToRad);
}

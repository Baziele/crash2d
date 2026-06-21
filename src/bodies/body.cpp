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
    : center(0, 0), oldCenter(0, 0), orientationRad(0), oldOrientationRad(0),
      m_mass(1.0f), m_inertia(0.0f), m_friction(0.5f), m_restitution(0.0f),
      m_drag(0.01f), m_isStatic(false), m_isCollidable(true) {}

void Body::update(float deltaTime, Vec2d gravity)
{
    if (m_isStatic)
        return;

    // Position Verlet: x_{n+1} = x_n + (x_n - x_{n-1}) + a * dt^2.
    Vec2d velocity = center - oldCenter;
    oldCenter = center;
    center = center + velocity + gravity * (deltaTime * deltaTime);

    // Angular Verlet (torque-free integrator; torques are applied as impulses).
    float angularVelocity = orientationRad - oldOrientationRad;
    oldOrientationRad = orientationRad;
    orientationRad = orientationRad + angularVelocity;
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
        center = center + centroid;
        oldCenter = oldCenter + centroid;
    }

    // Inertia about the COM (= body origin after re-centering).
    m_inertia = 0.0f;
    for (const auto &shape : shapes)
        m_inertia += shapeInertiaAboutOrigin(shape, density);
}

Vec2d Body::getVelocity() const
{
    return center - oldCenter;
}

void Body::setVelocity(Vec2d velocity)
{
    if (m_isStatic)
        return;
    oldCenter = center - velocity;
}

float Body::getAngularVelocityRad() const
{
    return orientationRad - oldOrientationRad;
}

float Body::getAngularVelocityDeg() const
{
    return getAngularVelocityRad() * kRadToDeg;
}

void Body::setAngularVelocityRad(float angularVelocityRad)
{
    if (m_isStatic)
        return;
    oldOrientationRad = orientationRad - angularVelocityRad;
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
    this->oldOrientationRad = orientationRad;
}

void Body::setOrientationDeg(float orientationDeg)
{
    setOrientationRad(orientationDeg * kDegToRad);
}

void Body::applyForce(Vec2d force)
{
    if (m_isStatic || m_mass <= 0.0f)
        return;

    Vec2d acceleration = force * (1.0f / m_mass);
    setVelocity(getVelocity() + acceleration);
}

void Body::applyForce(Vec2d force, Vec2d point)
{
    if (m_isStatic)
        return;

    applyForce(force);
    Vec2d leverArm = point - center;
    float torque = leverArm.x * force.y - leverArm.y * force.x;
    applyTorque(torque);
}

void Body::applyTorque(float torque)
{
    if (m_isStatic)
        return;

    float momentOfInertia = getMomentOfInertia();
    if (momentOfInertia <= 0.0f)
        return;

    float angularAcceleration = torque / momentOfInertia;
    setAngularVelocityRad(getAngularVelocityRad() + angularAcceleration);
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
    float angularVelocity = getAngularVelocityRad();
    setOrientationRad(orientationRad + angleRad);
    setAngularVelocityRad(angularVelocity);
}

void Body::rotateDeg(float angleDeg)
{
    rotateRad(angleDeg * kDegToRad);
}

#include "../../include/utils/vec2d.h"
#include "../../include/bodies/circle.h"

Circle::Circle() : radius(1)
{
    center = Vec2d(0, 0);
    oldCenter = Vec2d(0, 0);
    orientationRad = 0;
    oldOrientationRad = 0;
    Properties defaultProperties;
    m_mass = defaultProperties.mass;
    m_friction = defaultProperties.friction;
    m_restitution = defaultProperties.restitution;
    m_drag = defaultProperties.drag;
    m_isStatic = defaultProperties.isStatic;
}

Circle::Circle(Vec2d center, float radius, const Properties &bodyProperties = Properties{}) : radius(radius)
{
    this->center = center;
    oldCenter = center;
    orientationRad = 0;
    oldOrientationRad = 0;
    m_mass = bodyProperties.mass;
    m_friction = bodyProperties.friction;
    m_restitution = bodyProperties.restitution;
    m_drag = bodyProperties.drag;
    m_isStatic = bodyProperties.isStatic;
}

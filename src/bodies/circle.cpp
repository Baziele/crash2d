#include "../../include/bodies/circle.h"
#include "../../include/utils/vec2d.h"

Circle::Circle() : radius(1) {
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

Circle::Circle(Vec2d center, float radius,
               const Properties &bodyProperties = Properties{})
    : radius(radius) {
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

Projection Circle::project(const Vec2d &axis) const {
  float min = center.dot(axis) - radius;
  float max = center.dot(axis) + radius;
  return Projection(min, max);
}

float Circle::getMomentOfInertia() const {
  return m_mass * radius * radius / 2.0f;
}

float Circle::getInverseMomentOfInertia() const {
  if (m_isStatic)
    return 0.0f;
  float inertia = getMomentOfInertia();
  return (inertia > 0.0f) ? (1.0f / inertia) : 0.0f;
}
#include "../../include/bodies/circle.h"
#include "../../include/utils/vec2d.h"

Circle::Circle() : Circle(Vec2d(0, 0), 1, Properties{}) {}

Circle::Circle(Vec2d center, float radius, const Properties &bodyProperties)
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
  m_isCollidable = bodyProperties.isCollidable;
}

Projection Circle::project(const Vec2d &axis) const {
  float min = center.dot(axis) - radius;
  float max = center.dot(axis) + radius;
  return Projection(min, max);
}

bool Circle::containsPoint(const Vec2d &point) const {
  Vec2d delta = point - center;
  return delta.dot(delta) <= radius * radius;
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
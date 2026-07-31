#include "../../include/bodies/circle.h"
#include "../../include/utils/vec2d.h"

Circle::Circle() : Circle(Vec2d(0, 0), 1, Properties{}) {}

Circle::Circle(Vec2d center, float radius, const Properties &bodyProperties)
    : radius(radius) {
  this->center = center;
  velocity = Vec2d(0, 0);
  orientationRad = 0;
  angularVelocity = 0;
  m_mass = bodyProperties.mass;
  m_friction = bodyProperties.friction;
  m_restitution = bodyProperties.restitution;
  m_drag = bodyProperties.drag;
  m_isStatic = bodyProperties.isStatic;
  m_isCollidable = bodyProperties.isCollidable;

  addShape(CircleShape{radius, Vec2d(0, 0)});
  finalize();
}

Projection Circle::project(const Vec2d &axis) const {
  float c = center.dot(axis);
  return Projection(c - radius, c + radius);
}

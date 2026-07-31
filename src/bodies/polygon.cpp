#include "../../include/bodies/polygon.h"
#include "../../include/bodies/shape.h"
#include "../../include/solver/projection.h"
#include "../../include/utils/vec2d.h"
#include <cmath>

Polygon::Polygon() {
  center = Vec2d(0, 0);
  velocity = Vec2d(0, 0);
  orientationRad = 0;
  angularVelocity = 0;
  Properties defaultProperties;
  m_mass = defaultProperties.mass;
  m_friction = defaultProperties.friction;
  m_restitution = defaultProperties.restitution;
  m_drag = defaultProperties.drag;
  m_isStatic = defaultProperties.isStatic;
  m_isCollidable = defaultProperties.isCollidable;
}

Polygon::Polygon(Vec2d center, int numVertices, float radius,
                 const Properties &bodyProperties) {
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

  vertices.resize(numVertices);
  for (int i = 0; i < numVertices; ++i) {
    float angle = (2 * static_cast<float>(M_PI) * i) / numVertices;
    vertices[i] = Vec2d(radius * std::cos(angle), radius * std::sin(angle));
  }

  addShape(PolygonShape{vertices});
  finalize();
}

Polygon::Polygon(Vec2d center, std::vector<Vec2d> vertices,
                 const Properties &bodyProperties)
    : vertices(vertices) {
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

  addShape(PolygonShape{this->vertices});
  finalize();
}

std::vector<Vec2d> Polygon::getWorldVertices() const {
  std::vector<Vec2d> worldVertices(vertices.size());
  float cosA = std::cos(orientationRad);
  float sinA = std::sin(orientationRad);
  for (size_t i = 0; i < vertices.size(); ++i) {
    Vec2d rotated(vertices[i].x * cosA - vertices[i].y * sinA,
                  vertices[i].x * sinA + vertices[i].y * cosA);
    worldVertices[i] = rotated + center;
  }
  return worldVertices;
}

void Polygon::setVertices(std::vector<Vec2d> vertices) {
  this->vertices = std::move(vertices);
  if (shapes.empty())
    return;
  auto *ps = std::get_if<PolygonShape>(&shapes[0]);
  if (!ps)
    return;
  ps->vertices = this->vertices;
}

std::vector<Vec2d> Polygon::getEdgeNormals() const {
  if (shapes.empty())
    return {};
  const auto *ps = std::get_if<PolygonShape>(&shapes[0]);
  if (!ps)
    return {};
  return polygonEdgeNormals(*ps, center, orientationRad);
}

Vec2d Polygon::getClosestVertexTo(const Vec2d &point) const {
  if (shapes.empty())
    return Vec2d(0, 0);
  const auto *ps = std::get_if<PolygonShape>(&shapes[0]);
  if (!ps)
    return Vec2d(0, 0);
  return polygonClosestVertexTo(*ps, point, center, orientationRad);
}

Projection Polygon::project(const Vec2d &axis) const {
  if (shapes.empty())
    return Projection(0.0f, 0.0f);
  return shapeProject(shapes[0], axis, center, orientationRad);
}

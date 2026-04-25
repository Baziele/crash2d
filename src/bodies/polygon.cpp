#include "../../include/bodies/polygon.h"
#include "../../include/solver/projection.h"
#include "../../include/utils/vec2d.h"
#include <cmath>

Polygon::Polygon() {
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
  m_isCollidable = defaultProperties.isCollidable;
}

Polygon::Polygon(Vec2d center, int numVertices, float radius,
                 const Properties &bodyProperties) {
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

  vertices.resize(numVertices);
  for (int i = 0; i < numVertices; ++i) {
    float angle = (2 * static_cast<float>(M_PI) * i) / numVertices;
    vertices[i] = Vec2d(radius * std::cos(angle), radius * std::sin(angle));
  }
}

Polygon::Polygon(Vec2d center, std::vector<Vec2d> vertices,
                 const Properties &bodyProperties)
    : vertices(std::move(vertices)) {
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
}

std::vector<Vec2d> Polygon::getEdgeNormals() const {
  std::vector<Vec2d> worldVertices = getWorldVertices();
  std::vector<Vec2d> normals(worldVertices.size());
  for (size_t i = 0; i < worldVertices.size(); ++i) {
    Vec2d edge =
        worldVertices[(i + 1) % worldVertices.size()] - worldVertices[i];
    normals[i] = edge.perpendicular().normalize();
  }
  return normals;
}

Projection Polygon::project(const Vec2d &axis) const {
  std::vector<Vec2d> worldVertices = getWorldVertices();
  float min = axis.x * worldVertices[0].x + axis.y * worldVertices[0].y;
  float max = min;
  for (size_t i = 1; i < worldVertices.size(); ++i) {
    float projection =
        axis.x * worldVertices[i].x + axis.y * worldVertices[i].y;
    if (projection < min)
      min = projection;
    else if (projection > max)
      max = projection;
  }
  return Projection(min, max);
}

bool Polygon::containsPoint(const Vec2d &point) const {
  std::vector<Vec2d> worldVertices = getWorldVertices();
  if (worldVertices.size() < 3)
    return false;

  bool inside = false;
  constexpr float kEdgeEpsilon = 1e-5f;
  for (size_t i = 0, j = worldVertices.size() - 1; i < worldVertices.size();
       j = i++) {
    const Vec2d &a = worldVertices[j];
    const Vec2d &b = worldVertices[i];
    Vec2d edge = b - a;
    Vec2d toPoint = point - a;

    float cross = edge.cross(toPoint);
    float dot = toPoint.dot(edge);
    float edgeLenSq = edge.dot(edge);
    if (std::abs(cross) <= kEdgeEpsilon && dot >= 0.0f &&
        dot <= edgeLenSq)
      return true;

    bool crossesRay = (a.y > point.y) != (b.y > point.y);
    if (crossesRay) {
      float intersectionX =
          (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x;
      if (point.x < intersectionX)
        inside = !inside;
    }
  }
  return inside;
}

float Polygon::getMomentOfInertia() const {
  // Polygon moment of inertia about its centroid:
  //   I = (m / 6) * sum(|p_i x p_{i+1}| * (p_i.p_i + p_i.p_{i+1} +
  //   p_{i+1}.p_{i+1}))
  //                / sum(|p_i x p_{i+1}|)
  // See "Moments of Inertia of Common Geometric Shapes" (closed-form for
  // a uniformly-dense polygon in local space).
  if (vertices.size() < 3)
    return 0.0f;

  float numerator = 0.0f;
  float denominator = 0.0f;

  for (size_t i = 0; i < vertices.size(); ++i) {
    const Vec2d &p1 = vertices[i];
    const Vec2d &p2 = vertices[(i + 1) % vertices.size()];

    float cross = std::abs(p1.x * p2.y - p2.x * p1.y);
    float geometry = (p1.x * p1.x + p1.x * p2.x + p2.x * p2.x + p1.y * p1.y +
                      p1.y * p2.y + p2.y * p2.y);

    numerator += cross * geometry;
    denominator += cross;
  }

  if (denominator <= 0.0f)
    return 0.0f;

  float momentOfInertia = (m_mass / 6.0f) * (numerator / denominator);
  return (momentOfInertia > 0.0f) ? momentOfInertia : 0.0f;
}

float Polygon::getInverseMomentOfInertia() const {
  if (m_isStatic)
    return 0.0f;
  float inertia = getMomentOfInertia();
  return (inertia > 0.0f) ? (1.0f / inertia) : 0.0f;
}

Vec2d Polygon::getClosestVertexTo(const Vec2d &point) const {
  std::vector<Vec2d> worldVertices = getWorldVertices();
  if (worldVertices.empty()) {
    return Vec2d(0, 0); // or handle error appropriately
  }
  Vec2d closestVertex = worldVertices[0];
  float closestDistance = (worldVertices[0] - point).length();
  for (size_t i = 1; i < worldVertices.size(); ++i) {
    float distance = (worldVertices[i] - point).length();
    if (distance < closestDistance) {
      closestDistance = distance;
      closestVertex = worldVertices[i];
    }
  }
  return closestVertex;
}

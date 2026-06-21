#include "../../include/bodies/shape.h"
#include "../../include/utils/vec2d.h"

#include <cmath>

namespace {
Vec2d rotateLocalToWorld(const Vec2d &local, float orientationRad) {
  float cosA = std::cos(orientationRad);
  float sinA = std::sin(orientationRad);
  return Vec2d(local.x * cosA - local.y * sinA,
               local.x * sinA + local.y * cosA);
}

constexpr float kPi = static_cast<float>(M_PI);
} // namespace

Vec2d shapeWorldCenter(const Shape &shape, const Vec2d &bodyCenter,
                       float bodyOrientationRad) {
  return std::visit(
      [&](const auto &s) -> Vec2d {
        using T = std::decay_t<decltype(s)>;
        if constexpr (std::is_same_v<T, CircleShape>)
          return bodyCenter + rotateLocalToWorld(s.offset, bodyOrientationRad);
        else
          return bodyCenter;
      },
      shape);
}

Projection shapeProject(const Shape &shape, const Vec2d &axis,
                        const Vec2d &bodyCenter, float bodyOrientationRad) {
  return std::visit(
      [&](const auto &s) -> Projection {
        using T = std::decay_t<decltype(s)>;
        if constexpr (std::is_same_v<T, CircleShape>) {
          Vec2d wc = bodyCenter + rotateLocalToWorld(s.offset, bodyOrientationRad);
          float c = wc.dot(axis);
          return Projection(c - s.radius, c + s.radius);
        } else {
          std::vector<Vec2d> wv =
              polygonWorldVertices(s, bodyCenter, bodyOrientationRad);
          if (wv.empty())
            return Projection(0.0f, 0.0f);
          float min = wv[0].dot(axis);
          float max = min;
          for (size_t i = 1; i < wv.size(); ++i) {
            float p = wv[i].dot(axis);
            if (p < min)
              min = p;
            else if (p > max)
              max = p;
          }
          return Projection(min, max);
        }
      },
      shape);
}

bool shapeContainsPoint(const Shape &shape, const Vec2d &worldPoint,
                        const Vec2d &bodyCenter, float bodyOrientationRad) {
  return std::visit(
      [&](const auto &s) -> bool {
        using T = std::decay_t<decltype(s)>;
        if constexpr (std::is_same_v<T, CircleShape>) {
          Vec2d wc = bodyCenter + rotateLocalToWorld(s.offset, bodyOrientationRad);
          Vec2d delta = worldPoint - wc;
          return delta.dot(delta) <= s.radius * s.radius;
        } else {
          std::vector<Vec2d> wv =
              polygonWorldVertices(s, bodyCenter, bodyOrientationRad);
          if (wv.size() < 3)
            return false;

          bool inside = false;
          constexpr float kEdgeEpsilon = 1e-5f;
          for (size_t i = 0, j = wv.size() - 1; i < wv.size(); j = i++) {
            const Vec2d &a = wv[j];
            const Vec2d &b = wv[i];
            Vec2d edge = b - a;
            Vec2d toPoint = worldPoint - a;
            float cross = edge.cross(toPoint);
            float dot = toPoint.dot(edge);
            float edgeLenSq = edge.dot(edge);
            if (std::abs(cross) <= kEdgeEpsilon && dot >= 0.0f &&
                dot <= edgeLenSq)
              return true;

            bool crossesRay = (a.y > worldPoint.y) != (b.y > worldPoint.y);
            if (crossesRay) {
              float intersectionX =
                  (b.x - a.x) * (worldPoint.y - a.y) / (b.y - a.y) + a.x;
              if (worldPoint.x < intersectionX)
                inside = !inside;
            }
          }
          return inside;
        }
      },
      shape);
}

std::vector<Vec2d> polygonWorldVertices(const PolygonShape &poly,
                                        const Vec2d &bodyCenter,
                                        float bodyOrientationRad) {
  std::vector<Vec2d> world(poly.vertices.size());
  for (size_t i = 0; i < poly.vertices.size(); ++i)
    world[i] = bodyCenter + rotateLocalToWorld(poly.vertices[i], bodyOrientationRad);
  return world;
}

std::vector<Vec2d> polygonEdgeNormals(const PolygonShape &poly,
                                      const Vec2d &bodyCenter,
                                      float bodyOrientationRad) {
  std::vector<Vec2d> wv = polygonWorldVertices(poly, bodyCenter, bodyOrientationRad);
  std::vector<Vec2d> normals(wv.size());
  for (size_t i = 0; i < wv.size(); ++i) {
    Vec2d edge = wv[(i + 1) % wv.size()] - wv[i];
    normals[i] = edge.perpendicular().normalize();
  }
  return normals;
}

Vec2d polygonClosestVertexTo(const PolygonShape &poly, const Vec2d &worldPoint,
                             const Vec2d &bodyCenter,
                             float bodyOrientationRad) {
  std::vector<Vec2d> wv = polygonWorldVertices(poly, bodyCenter, bodyOrientationRad);
  if (wv.empty())
    return Vec2d(0, 0);
  Vec2d closest = wv[0];
  float bestDist = (wv[0] - worldPoint).length();
  for (size_t i = 1; i < wv.size(); ++i) {
    float d = (wv[i] - worldPoint).length();
    if (d < bestDist) {
      bestDist = d;
      closest = wv[i];
    }
  }
  return closest;
}

float shapeArea(const Shape &shape) {
  return std::visit(
      [&](const auto &s) -> float {
        using T = std::decay_t<decltype(s)>;
        if constexpr (std::is_same_v<T, CircleShape>) {
          return kPi * s.radius * s.radius;
        } else {
          if (s.vertices.size() < 3)
            return 0.0f;
          float sum = 0.0f;
          for (size_t i = 0; i < s.vertices.size(); ++i) {
            const Vec2d &p1 = s.vertices[i];
            const Vec2d &p2 = s.vertices[(i + 1) % s.vertices.size()];
            sum += p1.x * p2.y - p2.x * p1.y;
          }
          return 0.5f * std::abs(sum);
        }
      },
      shape);
}

Vec2d shapeCentroidLocal(const Shape &shape) {
  return std::visit(
      [&](const auto &s) -> Vec2d {
        using T = std::decay_t<decltype(s)>;
        if constexpr (std::is_same_v<T, CircleShape>) {
          return s.offset;
        } else {
          if (s.vertices.size() < 3)
            return Vec2d(0, 0);
          float sum = 0.0f;
          float cx = 0.0f, cy = 0.0f;
          for (size_t i = 0; i < s.vertices.size(); ++i) {
            const Vec2d &p1 = s.vertices[i];
            const Vec2d &p2 = s.vertices[(i + 1) % s.vertices.size()];
            float cross = p1.x * p2.y - p2.x * p1.y;
            sum += cross;
            cx += (p1.x + p2.x) * cross;
            cy += (p1.y + p2.y) * cross;
          }
          if (std::abs(sum) < 1e-12f)
            return Vec2d(0, 0);
          float inv6 = 1.0f / (3.0f * sum);
          return Vec2d(cx * inv6, cy * inv6);
        }
      },
      shape);
}

float shapeInertiaAboutOrigin(const Shape &shape, float density) {
  return std::visit(
      [&](const auto &s) -> float {
        using T = std::decay_t<decltype(s)>;
        if constexpr (std::is_same_v<T, CircleShape>) {
          float area = kPi * s.radius * s.radius;
          float mass = density * area;
          // Inertia about the circle's own center plus parallel-axis term
          // to move it to the body origin.
          return mass * (s.radius * s.radius * 0.5f + s.offset.dot(s.offset));
        } else {
          if (s.vertices.size() < 3)
            return 0.0f;
          float area = shapeArea(s);
          float mass = density * area;
          if (mass <= 0.0f)
            return 0.0f;
          // Closed-form polygon inertia about the local origin (0,0).
          // Same formula the old Polygon::getMomentOfInertia used, which is
          // correct because polygon vertices are authored relative to the
          // body origin.
          float numerator = 0.0f;
          float denominator = 0.0f;
          for (size_t i = 0; i < s.vertices.size(); ++i) {
            const Vec2d &p1 = s.vertices[i];
            const Vec2d &p2 = s.vertices[(i + 1) % s.vertices.size()];
            float cross = std::abs(p1.x * p2.y - p2.x * p1.y);
            float geometry = (p1.x * p1.x + p1.x * p2.x + p2.x * p2.x +
                              p1.y * p1.y + p1.y * p2.y + p2.y * p2.y);
            numerator += cross * geometry;
            denominator += cross;
          }
          if (denominator <= 0.0f)
            return 0.0f;
          float I = (mass / 6.0f) * (numerator / denominator);
          return I > 0.0f ? I : 0.0f;
        }
      },
      shape);
}

#include "../../include/solver/collision.h"

#include <cmath>
#include <limits>
#include <vector>

namespace {
std::vector<Vec2d> edgeNormalsFromWorldVerts(const std::vector<Vec2d> &wv) {
  std::vector<Vec2d> normals(wv.size());
  for (size_t i = 0; i < wv.size(); ++i) {
    Vec2d edge = wv[(i + 1) % wv.size()] - wv[i];
    normals[i] = edge.perpendicular().normalize();
  }
  return normals;
}

Projection projectWorldVerts(const std::vector<Vec2d> &wv,
                             const Vec2d &axis) {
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

Vec2d closestWorldVertTo(const std::vector<Vec2d> &wv, const Vec2d &point) {
  if (wv.empty())
    return Vec2d(0, 0);
  Vec2d closest = wv[0];
  float bestDist = (wv[0] - point).length();
  for (size_t i = 1; i < wv.size(); ++i) {
    float d = (wv[i] - point).length();
    if (d < bestDist) {
      bestDist = d;
      closest = wv[i];
    }
  }
  return closest;
}
} // namespace

MTV checkCirclePolygonCollision(Vec2d circleCenter, float circleRadius,
                                const std::vector<Vec2d> &polyWorldVerts,
                                const Vec2d &polyCenter,
                                const Body *circleBody,
                                const Body *polyBody) {
  MTV result(false);
  result.overlap = std::numeric_limits<float>::max();

  std::vector<Vec2d> axes = edgeNormalsFromWorldVerts(polyWorldVerts);
  for (const auto &axis : axes) {
    Projection p1(circleCenter.dot(axis) - circleRadius,
                  circleCenter.dot(axis) + circleRadius);
    Projection p2 = projectWorldVerts(polyWorldVerts, axis);
    if (!p1.overlaps(p2))
      return MTV(false);

    float overlap = p1.getOverlap(p2);
    if (overlap < result.overlap) {
      result.overlap = overlap;
      result.normal = axis;
      result.referenceBody = circleBody;
      result.incidentBody = polyBody;
    }
  }

  Vec2d closestPoint = closestWorldVertTo(polyWorldVerts, circleCenter);
  Vec2d axis = closestPoint - circleCenter;
  if (axis.length() < 1e-6f) {
    axis = polyCenter - circleCenter;
    if (axis.length() < 1e-6f)
      axis = Vec2d(1.0f, 0.0f);
  }
  axis = axis.normalize();

  Projection p1(circleCenter.dot(axis) - circleRadius,
                circleCenter.dot(axis) + circleRadius);
  Projection p2 = projectWorldVerts(polyWorldVerts, axis);
  if (!p1.overlaps(p2))
    return MTV(false);

  float overlap = p1.getOverlap(p2);
  if (overlap < result.overlap) {
    result.overlap = overlap;
    result.normal = axis;
    result.referenceBody = circleBody;
    result.incidentBody = polyBody;
  }

  Vec2d circleToPolygon = polyCenter - circleCenter;
  if (result.normal.dot(circleToPolygon) < 0.0f)
    result.normal = result.normal * -1.0f;

  result.isColliding = true;
  return result;
}

Manifold generateCirclePolygonManifold(const MTV &mtv, Vec2d circleCenter,
                                       float circleRadius) {
  Vec2d contactPoint = circleCenter + mtv.normal * circleRadius;
  std::vector<Vec2d> contactPoints = {contactPoint};
  return Manifold(mtv.normal, contactPoints, mtv.referenceBody,
                  mtv.incidentBody, mtv.overlap);
}

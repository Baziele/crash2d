#include "../../include/solver/collision.h"

#include <algorithm>
#include <cmath>
#include <limits>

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
} // namespace

MTV checkCollision(const std::vector<Vec2d> &worldVertsA,
                   const Vec2d &centerA,
                   const std::vector<Vec2d> &worldVertsB,
                   const Vec2d &centerB, const Body *bodyA,
                   const Body *bodyB) {
  MTV result(false);
  result.overlap = std::numeric_limits<float>::max();

  auto processAxis = [&](const Vec2d &rawAxis, const Body *refBody,
                         const Body *incBody) -> bool {
    if (rawAxis.length() < 1e-6f)
      return true;

    Vec2d axis = rawAxis.normalize();
    Projection p1 = projectWorldVerts(worldVertsA, axis);
    Projection p2 = projectWorldVerts(worldVertsB, axis);

    if (!p1.overlaps(p2))
      return false;

    float overlap = p1.getOverlap(p2);
    if (overlap < result.overlap) {
      result.overlap = overlap;
      result.normal = axis;
      result.referenceBody = refBody;
      result.incidentBody = incBody;
    }
    return true;
  };

  std::vector<Vec2d> axes1 = edgeNormalsFromWorldVerts(worldVertsA);
  for (size_t i = 0; i < axes1.size(); ++i) {
    if (!processAxis(axes1[i], bodyA, bodyB))
      return MTV(false);
  }

  std::vector<Vec2d> axes2 = edgeNormalsFromWorldVerts(worldVertsB);
  for (size_t i = 0; i < axes2.size(); ++i) {
    if (!processAxis(axes2[i], bodyB, bodyA))
      return MTV(false);
  }

  // Flip so the normal points from reference toward incident. We do NOT
  // swap the body pointers; the reference-body face used for clipping must
  // remain the one that produced the minimum-penetration axis.
  if (result.referenceBody && result.incidentBody) {
    Vec2d diff = result.incidentBody->center - result.referenceBody->center;
    if (result.normal.dot(diff) < 0.0f)
      result.normal = result.normal * -1.0f;
  }

result.isColliding = true;
  return result;
}

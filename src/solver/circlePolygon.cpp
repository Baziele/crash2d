#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/solver/collision.h"

#include <limits>
#include <variant>
#include <vector>

MTV checkCirclePolygonCollision(const Circle &circle, const Polygon &polygon) {
  if (!circle.isCollidable() || !polygon.isCollidable())
    return MTV(false);

  MTV result(false);
  result.overlap = std::numeric_limits<float>::max();

  std::vector<Vec2d> axes = polygon.getEdgeNormals();
  for (const auto &axis : axes) {
    Projection p1 = circle.project(axis);
    Projection p2 = polygon.project(axis);
    if (!p1.overlaps(p2))
      return MTV(false);

    float overlap = p1.getOverlap(p2);
    if (overlap < result.overlap) {
      result.overlap = overlap;
      result.normal = axis;
      result.referenceBody = &circle;
      result.incidentBody = &polygon;
    }
  }

  Vec2d closestPoint = polygon.getClosestVertexTo(circle.center);
  Vec2d axis = closestPoint - circle.center;
  if (axis.length() < 1e-6f) {
    axis = polygon.center - circle.center;
    if (axis.length() < 1e-6f)
      axis = Vec2d(1.0f, 0.0f);
  }
  axis = axis.normalize();

  Projection p1 = circle.project(axis);
  Projection p2 = polygon.project(axis);
  if (!p1.overlaps(p2))
    return MTV(false);

  float overlap = p1.getOverlap(p2);
  if (overlap < result.overlap) {
    result.overlap = overlap;
    result.normal = axis;
    result.referenceBody = &circle;
    result.incidentBody = &polygon;
  }

  Vec2d circleToPolygon = polygon.center - circle.center;
  if (result.normal.dot(circleToPolygon) < 0.0f)
    result.normal = result.normal * -1.0f;

  result.isColliding = true;
  return result;
}

Manifold generateCirclePolygonManifold(const MTV &mtv) {
  const Vec2d refNormal = mtv.normal;
  const auto *refBodyPtr = std::get_if<const Circle *>(&mtv.referenceBody);
  const auto *incBodyPtr = std::get_if<const Polygon *>(&mtv.incidentBody);
  if (!refBodyPtr || !incBodyPtr)
    return Manifold(Vec2d(0, 0), {}, std::monostate(), std::monostate());
  const Circle *refBody = *refBodyPtr;
  const Polygon *incBody = *incBodyPtr;
  Vec2d refCenter = refBody->center;
  Vec2d contactPoint = refCenter + refNormal * refBody->radius;
  std::vector<Vec2d> contactPoints = {contactPoint};
  float penetration = mtv.overlap;
  return Manifold(refNormal, contactPoints, refBody, incBody, penetration);
}

void resolveCirclePolygonCollision(Circle &circle, Polygon &polygon,
                                   const Vec2d &contactPoint,
                                   const Vec2d &normal, float restitution,
                                   float friction, float impulseScale) {
  if (!circle.isCollidable() || !polygon.isCollidable())
    return;

  resolveCollision(circle, polygon, contactPoint, normal, restitution, friction,
                   impulseScale);
}

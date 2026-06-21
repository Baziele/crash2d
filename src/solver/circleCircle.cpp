#include "../../include/solver/collision.h"

#include <cmath>

MTV checkCircleCircleCollision(Vec2d centerA, float radiusA, Vec2d centerB,
                               float radiusB, const Body *bodyA,
                               const Body *bodyB) {
  Vec2d axis = centerB - centerA;
  if (axis.length() < 1e-6f)
    axis = Vec2d(1.0f, 0.0f);
  else
    axis = axis.normalize();

  Projection p1(centerA.dot(axis) - radiusA, centerA.dot(axis) + radiusA);
  Projection p2(centerB.dot(axis) - radiusB, centerB.dot(axis) + radiusB);

  if (!p1.overlaps(p2))
    return MTV(false);

  MTV result(axis, p1.getOverlap(p2));
  result.referenceBody = bodyA;
  result.incidentBody = bodyB;
  result.isColliding = true;
  return result;
}

Manifold generateCircleCircleManifold(const MTV &mtv, Vec2d refCenter,
                                      float refRadius) {
  Vec2d contactPoint = refCenter + mtv.normal * refRadius;
  std::vector<Vec2d> contactPoints = {contactPoint};
  return Manifold(mtv.normal, contactPoints, mtv.referenceBody,
                  mtv.incidentBody, mtv.overlap);
}

#include "../../include/bodies/circle.h"
#include "../../include/solver/collision.h"
#include <algorithm>
#include <cmath>

MTV checkCircleCircleCollision(const Circle &body1, const Circle &body2) {
  if (!body1.isCollidable() || !body2.isCollidable())
    return MTV(false);

  Vec2d center1 = body1.center;
  Vec2d center2 = body2.center;

  Vec2d axis = center2 - center1;
  if (axis.length() < 1e-6f)
    axis = Vec2d(1.0f, 0.0f);
  else
    axis = axis.normalize();
  Projection p1 = body1.project(axis);
  Projection p2 = body2.project(axis);

  if (!p1.overlaps(p2)) {
    return MTV(false);
  }

  MTV result(axis, p1.getOverlap(p2));
  result.referenceBody = &body1;
  result.incidentBody = &body2;
  result.isColliding = true;
  return result;
};

Manifold generateCircleCircleManifold(const MTV &mtv) {
  const Vec2d refNormal = mtv.normal;
  const auto *refBodyPtr = std::get_if<const Circle *>(&mtv.referenceBody);
  const auto *incBodyPtr = std::get_if<const Circle *>(&mtv.incidentBody);

  if (!refBodyPtr || !incBodyPtr)
    return Manifold(Vec2d(0, 0), {}, std::monostate(), std::monostate());
  const Circle *refBody = *refBodyPtr;
  const Circle *incBody = *incBodyPtr;
  Vec2d refCenter = refBody->center;

  Vec2d contactPoint = refCenter + refNormal * refBody->radius;
  std::vector<Vec2d> contactPoints = {contactPoint};

  float penetration = mtv.overlap;

  return Manifold(refNormal, contactPoints, refBody, incBody, penetration);
}

void resolveCircleCircleCollision(Circle &circle1, Circle &circle2,
                                  const Vec2d &contactPoint,
                                  const Vec2d &normal, float restitution,
                                  float friction, float impulseScale) {

  if (circle1.isStatic() && circle2.isStatic())
    return;
  if (!circle1.isCollidable() || !circle2.isCollidable())
    return;

  const float invMassA = circle1.getInverseMass();
  const float invMassB = circle2.getInverseMass();
  const float invInertiaA = circle1.getInverseMomentOfInertia();
  const float invInertiaB = circle2.getInverseMomentOfInertia();

  Vec2d rA = contactPoint - circle1.center;
  Vec2d rB = contactPoint - circle2.center;

  Vec2d velA = circle1.getVelocity();
  Vec2d velB = circle2.getVelocity();
  float angA = circle1.getAngularVelocityRad();
  float angB = circle2.getAngularVelocityRad();

  Vec2d velAtA = velA + rA.cross(angA);
  Vec2d velAtB = velB + rB.cross(angB);
  Vec2d relativeVelocity = velAtB - velAtA;
  float velocityAlongNormal = relativeVelocity.dot(normal);
  if (velocityAlongNormal > 0.0f)
    return; // Contacts are separating, no impulse needed.

  float effectiveRestitution = restitution;
  if (std::abs(velocityAlongNormal) < 1.0f)
    effectiveRestitution = 0.0f; // Settle resting contacts.

  const float rACrossN = rA.cross(normal);
  const float rBCrossN = rB.cross(normal);
  const float denominator = invMassA + invMassB +
                            (rACrossN * rACrossN) * invInertiaA +
                            (rBCrossN * rBCrossN) * invInertiaB;
  if (denominator <= 0.0f)
    return;

  float j = -(1.0f + effectiveRestitution) * velocityAlongNormal / denominator;
  j *= impulseScale;
  if (j <= 0.0f)
    return;

  const Vec2d impulse = normal * j;
  if (invMassA > 0.0f) {
    circle1.setVelocity(velA - impulse * invMassA);
    circle1.setAngularVelocityRad(angA - rACrossN * j * invInertiaA);
  }
  if (invMassB > 0.0f) {
    circle2.setVelocity(velB + impulse * invMassB);
    circle2.setAngularVelocityRad(angB + rBCrossN * j * invInertiaB);
  }
  // --- Friction impulse (Coulomb) --------------------------------------
  // Recompute the relative velocity after the normal impulse so the tangent
  // direction reflects what is actually sliding.
  velA = circle1.getVelocity();
  velB = circle2.getVelocity();
  angA = circle1.getAngularVelocityRad();
  angB = circle2.getAngularVelocityRad();
  velAtA = velA + rA.cross(angA);
  velAtB = velB + rB.cross(angB);
  relativeVelocity = velAtB - velAtA;
  Vec2d tangent = relativeVelocity - normal * relativeVelocity.dot(normal);
  float tangentLen = tangent.length();
  if (tangentLen < 1e-6f)
    return;
  tangent = tangent * (1.0f / tangentLen);

  const float rACrossT = rA.cross(tangent);
  const float rBCrossT = rB.cross(tangent);
  const float denomT = invMassA + invMassB +
                       (rACrossT * rACrossT) * invInertiaA +
                       (rBCrossT * rBCrossT) * invInertiaB;
  if (denomT <= 0.0f)
    return;

  float jt = -relativeVelocity.dot(tangent) / denomT;
  jt *= impulseScale;

  // Clamp tangential impulse to the Coulomb friction cone: |jt| <= mu * j.
  const float maxFriction = friction * j;
  jt = std::max(-maxFriction, std::min(jt, maxFriction));

  const Vec2d tangentImpulse = tangent * jt;
  if (invMassA > 0.0f) {

    circle1.setVelocity(velA - tangentImpulse * invMassA);
    circle1.setAngularVelocityRad(angA - rACrossT * jt * invInertiaA);
  }
  if (invMassB > 0.0f) {
    circle2.setVelocity(velB + tangentImpulse * invMassB);
    circle2.setAngularVelocityRad(angB + rBCrossT * jt * invInertiaB);
  }
}
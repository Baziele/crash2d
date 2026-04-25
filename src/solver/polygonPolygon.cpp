#include "../../include/solver/collision.h"
// #include "../../include/solver/polygonPolygon.h"

#include <algorithm>
#include <cmath>

MTV checkCollision(const Polygon &body1, const Polygon &body2) {
  if (!body1.isCollidable() || !body2.isCollidable())
    return MTV(false);

  MTV result(false);
  result.overlap = std::numeric_limits<float>::max();

  auto processAxis = [&](const Vec2d &rawAxis, const Polygon *refBody,
                         const Polygon *incBody) -> bool {
    if (rawAxis.length() < 1e-6f)
      return true;

    Vec2d axis = rawAxis.normalize();
    Projection p1 = body1.project(axis);
    Projection p2 = body2.project(axis);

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

  std::vector<Vec2d> axes1 = body1.getEdgeNormals();
  for (size_t i = 0; i < axes1.size(); ++i) {
    if (!processAxis(axes1[i], &body1, &body2))
      return MTV(false);
  }

  std::vector<Vec2d> axes2 = body2.getEdgeNormals();
  for (size_t i = 0; i < axes2.size(); ++i) {
    if (!processAxis(axes2[i], &body2, &body1))
      return MTV(false);
  }

  // Flip so the normal points from reference toward incident. We do NOT
  // swap the body pointers; the reference-body face used for clipping must
  // remain the one that produced the minimum-penetration axis.
  if (!std::holds_alternative<std::monostate>(result.referenceBody) &&
      !std::holds_alternative<std::monostate>(result.incidentBody)) {
    const auto *refBodyPtr =
        std::get_if<const Polygon *>(&result.referenceBody);
    const auto *incBodyPtr = std::get_if<const Polygon *>(&result.incidentBody);
    if (!refBodyPtr || !incBodyPtr)
      return MTV(false);
    const Polygon *refBody = *refBodyPtr;
    const Polygon *incBody = *incBodyPtr;
    Vec2d diff = incBody->center - refBody->center;
    if (result.normal.dot(diff) < 0.0f)
      result.normal = result.normal * -1.0f;
  }

  result.isColliding = true;
  return result;
}

void resolveCollision(Body &bodyA, Body &bodyB, const Vec2d &contactPoint,
                      const Vec2d &normal, float restitution, float friction,
                      float impulseScale) {
  if (bodyA.isStatic() && bodyB.isStatic())
    return;
  if (!bodyA.isCollidable() || !bodyB.isCollidable())
    return;

  // Radii from each center to the contact point.
  const Vec2d rA = contactPoint - bodyA.center;
  const Vec2d rB = contactPoint - bodyB.center;

  const float invMassA = bodyA.getInverseMass();
  const float invMassB = bodyB.getInverseMass();

  const float invInertiaA = bodyA.getInverseMomentOfInertia();
  const float invInertiaB = bodyB.getInverseMomentOfInertia();

  // --- Normal impulse ---------------------------------------------------
  Vec2d velA = bodyA.getVelocity();
  Vec2d velB = bodyB.getVelocity();
  float angA = bodyA.getAngularVelocityRad();
  float angB = bodyB.getAngularVelocityRad();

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
    bodyA.setVelocity(velA - impulse * invMassA);
    bodyA.setAngularVelocityRad(angA - rACrossN * j * invInertiaA);
  }
  if (invMassB > 0.0f) {
    bodyB.setVelocity(velB + impulse * invMassB);
    bodyB.setAngularVelocityRad(angB + rBCrossN * j * invInertiaB);
  }

  // --- Friction impulse (Coulomb) --------------------------------------
  // Recompute the relative velocity after the normal impulse so the tangent
  // direction reflects what is actually sliding.
  velA = bodyA.getVelocity();
  velB = bodyB.getVelocity();
  angA = bodyA.getAngularVelocityRad();
  angB = bodyB.getAngularVelocityRad();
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
    bodyA.setVelocity(velA - tangentImpulse * invMassA);
    bodyA.setAngularVelocityRad(angA - rACrossT * jt * invInertiaA);
  }
  if (invMassB > 0.0f) {
    bodyB.setVelocity(velB + tangentImpulse * invMassB);
    bodyB.setAngularVelocityRad(angB + rBCrossT * jt * invInertiaB);
  }
}

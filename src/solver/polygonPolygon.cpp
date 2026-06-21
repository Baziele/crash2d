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

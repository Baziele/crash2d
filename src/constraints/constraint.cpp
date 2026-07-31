#include "../../include/constraints/constraint.h"
#include "../../include/solver/collision.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kEpsilon = 1e-6f;
constexpr float kDegToRad = static_cast<float>(M_PI) / 180.0f;

Vec2d rotate(const Vec2d &point, float angleRad) {
  float cosA = std::cos(angleRad);
  float sinA = std::sin(angleRad);
  return Vec2d(point.x * cosA - point.y * sinA,
               point.x * sinA + point.y * cosA);
}

float normalizeAngle(float angleRad) {
  constexpr float kPi = static_cast<float>(M_PI);
  constexpr float kTwoPi = kPi * 2.0f;
  while (angleRad > kPi)
    angleRad -= kTwoPi;
  while (angleRad < -kPi)
    angleRad += kTwoPi;
  return angleRad;
}
} // namespace

Constraint::Constraint(Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
                       const Vec2d &globalAnchorB, bool collideConnected,
                       bool shouldRender)
    : bodyA(bodyA), bodyB(bodyB), collideConnected(collideConnected),
      shouldRender(shouldRender) {
  if (bodyA)
    localAnchorA = worldToLocal(*bodyA, globalAnchorA);
  if (bodyB)
    localAnchorB = worldToLocal(*bodyB, globalAnchorB);
}

void Constraint::preStep(float /*dt*/) {}
void Constraint::applyImpulse() {}

Vec2d Constraint::getAnchorA() const {
  return bodyA ? localToWorld(*bodyA, localAnchorA) : Vec2d(0, 0);
}

Vec2d Constraint::getAnchorB() const {
  return bodyB ? localToWorld(*bodyB, localAnchorB) : Vec2d(0, 0);
}

bool Constraint::connects(const Body *first, const Body *second) const {
  return (bodyA == first && bodyB == second) ||
         (bodyA == second && bodyB == first);
}

Vec2d Constraint::worldToLocal(const Body &body, const Vec2d &worldPoint) {
  return rotate(worldPoint - body.center, -body.orientationRad);
}

Vec2d Constraint::localToWorld(const Body &body, const Vec2d &localPoint) {
  return body.center + rotate(localPoint, body.orientationRad);
}

float Constraint::clampStiffness(float stiffness) {
  return std::max(0.0f, std::min(stiffness, 1.0f));
}

// ---------------------------------------------------------------------------
// DistanceConstraint: 1D velocity constraint along the anchor-axis.
//   C(x) = |anchorB - anchorA| - distance                 (target = distance)
// Bias = -stiffness * C  (per-step), so penetration of the rest length is
// corrected at a fraction of the error per step.
// ---------------------------------------------------------------------------
DistanceConstraint::DistanceConstraint(
    Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
    const Vec2d &globalAnchorB, float distance, float stiffness,
    bool collideConnected, bool shouldRender)
    : Constraint(bodyA, bodyB, globalAnchorA, globalAnchorB, collideConnected,
                 shouldRender),
      distance(distance), stiffness(clampStiffness(stiffness)) {}

void DistanceConstraint::preStep(float /*dt*/) {
  if (!bodyA || !bodyB || (bodyA->isStatic() && bodyB->isStatic()))
    return;

  Vec2d anchorA = getAnchorA();
  Vec2d anchorB = getAnchorB();
  Vec2d delta = anchorB - anchorA;
  float currentDistance = delta.length();
  if (currentDistance < kEpsilon) {
    axis = Vec2d(1.0f, 0.0f);
    effectiveMass = 0.0f;
    bias = 0.0f;
    P = 0.0f;
    return;
  }
  axis = delta * (1.0f / currentDistance);

  float invMassA = bodyA->getInverseMass();
  float invMassB = bodyB->getInverseMass();
  float invInertiaA = bodyA->getInverseMomentOfInertia();
  float invInertiaB = bodyB->getInverseMomentOfInertia();
  Vec2d rA = anchorA - bodyA->center;
  Vec2d rB = anchorB - bodyB->center;
  float rACrossN = rA.cross(axis);
  float rBCrossN = rB.cross(axis);
  float k = invMassA + invMassB +
           rACrossN * rACrossN * invInertiaA +
           rBCrossN * rBCrossN * invInertiaB;
  effectiveMass = k > kEpsilon ? 1.0f / k : 0.0f;

  // Per-step Baumgarte bias. C = currentDistance - distance (positive when
  // stretched). bias = -stiffness * C, so bias < 0 when stretched. The apply
  // convention below uses `A += imp, B -= imp` (positive imp pulls the bodies
  // together), and the matching formula is `dP = m * (dvn - bias)`:
  //   stretched, dvn ~ 0  -> dP = -m*bias > 0  -> attractive. Correct.
  float C = currentDistance - distance;
  bias = -stiffness * C;

  // Warm-start: apply the accumulated impulse from last frame. The
  // accumulator P is positive when the constraint has been pulling the bodies
  // together; the same apply direction as applyImpulse is used here.
  Vec2d Pvec = axis * P;
  bodyA->setVelocity(bodyA->getVelocity() + Pvec * invMassA);
  bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() +
                               rA.cross(Pvec) * invInertiaA);
  bodyB->setVelocity(bodyB->getVelocity() - Pvec * invMassB);
  bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() -
                               rB.cross(Pvec) * invInertiaB);
}

void DistanceConstraint::applyImpulse() {
  if (effectiveMass <= 0.0f)
    return;

  Vec2d anchorA = getAnchorA();
  Vec2d anchorB = getAnchorB();
  Vec2d rA = anchorA - bodyA->center;
  Vec2d rB = anchorB - bodyB->center;

  Vec2d dv = bodyB->getVelocity() + rB.cross(bodyB->getAngularVelocityRad()) -
             bodyA->getVelocity() - rA.cross(bodyA->getAngularVelocityRad());
  float dvn = dv.dot(axis);

  // dP = m * (dvn - bias): see derivation in preStep. Positive dP pulls the
  // bodies together; P accumulates signed (two-sided) so the rest length is
  // held both when stretched and when compressed.
  float dP = effectiveMass * (dvn - bias);
  P += dP;

  Vec2d Pvec = axis * dP;
  bodyA->setVelocity(bodyA->getVelocity() + Pvec * bodyA->getInverseMass());
  bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() +
                               rA.cross(Pvec) * bodyA->getInverseMomentOfInertia());
  bodyB->setVelocity(bodyB->getVelocity() - Pvec * bodyB->getInverseMass());
  bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() -
                               rB.cross(Pvec) * bodyB->getInverseMomentOfInertia());
}

// ---------------------------------------------------------------------------
// RopeConstraint: distance constraint active only when stretched past
// maxDistance. Accumulated impulse is one-sided so the rope pulls but never
// pushes.
// ---------------------------------------------------------------------------
RopeConstraint::RopeConstraint(Body *bodyA, Body *bodyB,
                               const Vec2d &globalAnchorA,
                               const Vec2d &globalAnchorB, float maxDistance,
                               bool collideConnected, bool shouldRender)
    : Constraint(bodyA, bodyB, globalAnchorA, globalAnchorB, collideConnected,
                 shouldRender),
      maxDistance(maxDistance) {}

void RopeConstraint::preStep(float /*dt*/) {
  if (!bodyA || !bodyB || (bodyA->isStatic() && bodyB->isStatic()))
    return;

  Vec2d anchorA = getAnchorA();
  Vec2d anchorB = getAnchorB();
  Vec2d delta = anchorB - anchorA;
  float currentDistance = delta.length();
  if (currentDistance < kEpsilon) {
    active = false;
    P = 0.0f;
    return;
  }
  axis = delta * (1.0f / currentDistance);

  // The rope constraint C >= 0 (slack allowed). Only enforce when stretched.
  // C here = maxDistance - currentDistance (negative when over-stretched).
  float stretch = currentDistance - maxDistance;
  if (stretch <= 0.0f) {
    active = false;
    P = 0.0f;
    return;
  }
  active = true;

  float invMassA = bodyA->getInverseMass();
  float invMassB = bodyB->getInverseMass();
  float invInertiaA = bodyA->getInverseMomentOfInertia();
  float invInertiaB = bodyB->getInverseMomentOfInertia();
  Vec2d rA = anchorA - bodyA->center;
  Vec2d rB = anchorB - bodyB->center;
  float rACrossN = rA.cross(axis);
  float rBCrossN = rB.cross(axis);
  float k = invMassA + invMassB +
           rACrossN * rACrossN * invInertiaA +
           rBCrossN * rBCrossN * invInertiaB;
  effectiveMass = k > kEpsilon ? 1.0f / k : 0.0f;

  // bias drives the over-stretch back to zero. stretch > 0 (over-max), so
// bias < 0; combined with `dP = m * (dvn - bias)` this yields dP > 0 when
// the rope is taut and being pulled further, i.e. an attractive (pulling)
// impulse. The accumulator is clamped to >= 0 so the rope only ever pulls
// and never pushes the bodies apart.
  bias = -kJointBiasFactor * stretch;

  // Warm-start: re-apply the accumulated pulling impulse, same apply
  // direction as applyImpulse below.
  Vec2d Pvec = axis * P;
  bodyA->setVelocity(bodyA->getVelocity() + Pvec * invMassA);
  bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() +
                               rA.cross(Pvec) * invInertiaA);
  bodyB->setVelocity(bodyB->getVelocity() - Pvec * invMassB);
  bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() -
                               rB.cross(Pvec) * invInertiaB);
}

void RopeConstraint::applyImpulse() {
  if (!active || effectiveMass <= 0.0f)
    return;

  Vec2d anchorA = getAnchorA();
  Vec2d anchorB = getAnchorB();
  Vec2d rA = anchorA - bodyA->center;
  Vec2d rB = anchorB - bodyB->center;

  Vec2d dv = bodyB->getVelocity() + rB.cross(bodyB->getAngularVelocityRad()) -
             bodyA->getVelocity() - rA.cross(bodyA->getAngularVelocityRad());
  float dvn = dv.dot(axis);

  float dP = effectiveMass * (dvn - bias);
  // One-sided: only allow impulses that pull B toward A (shorten the rope).
  // With axis from A->B and the apply convention `A += Pvec, B -= Pvec`,
  // positive dP is attractive, so clamp the accumulator to >= 0.
  float P0 = P;
  P = std::max(P0 + dP, 0.0f);
  dP = P - P0;

  Vec2d Pvec = axis * dP;
  bodyA->setVelocity(bodyA->getVelocity() + Pvec * bodyA->getInverseMass());
  bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() +
                               rA.cross(Pvec) * bodyA->getInverseMomentOfInertia());
  bodyB->setVelocity(bodyB->getVelocity() - Pvec * bodyB->getInverseMass());
  bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() -
                               rB.cross(Pvec) * bodyB->getInverseMomentOfInertia());
}

// ---------------------------------------------------------------------------
// RevoluteConstraint: 2D point-to-point (anchors coincide) + optional 1D
// angle limits. Point-to-point uses the standard 2x2 effective-mass solve
// (same matrix as Box2D-Lite'sJoint). Angle limits are one-sided 1D impulses
// with separate accumulators per limit.
// ---------------------------------------------------------------------------
RevoluteConstraint::RevoluteConstraint(Body *bodyA, Body *bodyB,
                                        const Vec2d &globalAnchor,
                                        bool collideConnected,
                                        bool shouldRender)
    : Constraint(bodyA, bodyB, globalAnchor, globalAnchor, collideConnected,
                 shouldRender),
      referenceAngleRad(bodyB && bodyA ? bodyB->orientationRad - bodyA->orientationRad
                                       : 0.0f) {}

void RevoluteConstraint::setAngleLimitsRad(float lowerAngleLimitRad,
                                            float upperAngleLimitRad) {
  hasAngleLimits = true;
  this->lowerAngleLimitRad = std::min(lowerAngleLimitRad, upperAngleLimitRad);
  this->upperAngleLimitRad = std::max(lowerAngleLimitRad, upperAngleLimitRad);
}

void RevoluteConstraint::setAngleLimitsDeg(float lowerAngleLimitDeg,
                                            float upperAngleLimitDeg) {
  setAngleLimitsRad(lowerAngleLimitDeg * kDegToRad,
                    upperAngleLimitDeg * kDegToRad);
}

void RevoluteConstraint::clearAngleLimits() { hasAngleLimits = false; }

void RevoluteConstraint::preStep(float /*dt*/) {
  preStepPointToPoint();
  if (hasAngleLimits)
    preStepAngleLimits();
  else {
    PlimitLower = 0.0f;
    PlimitUpper = 0.0f;
  }
}

void RevoluteConstraint::applyImpulse() {
  applyImpulsePointToPoint();
  if (hasAngleLimits)
    applyImpulseAngleLimits();
}

void RevoluteConstraint::preStepPointToPoint() {
  if (!bodyA || !bodyB || (bodyA->isStatic() && bodyB->isStatic())) {
    invDet = 0.0f;
    return;
  }

  Vec2d anchorA = getAnchorA();
  Vec2d anchorB = getAnchorB();
  rA = anchorA - bodyA->center;
  rB = anchorB - bodyB->center;

  float invMassA = bodyA->getInverseMass();
  float invMassB = bodyB->getInverseMass();
  float invInertiaA = bodyA->getInverseMomentOfInertia();
  float invInertiaB = bodyB->getInverseMomentOfInertia();

  k11 = invMassA + invMassB + rA.y * rA.y * invInertiaA +
        rB.y * rB.y * invInertiaB;
  k12 = -rA.x * rA.y * invInertiaA - rB.x * rB.y * invInertiaB;
  k22 = invMassA + invMassB + rA.x * rA.x * invInertiaA +
        rB.x * rB.x * invInertiaB;
  float det = k11 * k22 - k12 * k12;
  invDet = det > kEpsilon ? 1.0f / det : 0.0f;

// Baumgarte bias: drive (anchorB - anchorA) to zero. Per-step.
  // With apply convention `A += imp, B -= imp` and `imp = M * (dv - bias)`,
  // a positive `error` along an axis produces an attractive impulse pulling
  // the anchors together along that axis.
  Vec2d error = anchorB - anchorA;
  bias = error * -kJointBiasFactor;

  // Warm-start: apply the accumulated 2D impulse, same apply direction.
  Vec2d Pv = P;
  bodyA->setVelocity(bodyA->getVelocity() + Pv * invMassA);
  bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() +
                               rA.cross(Pv) * invInertiaA);
  bodyB->setVelocity(bodyB->getVelocity() - Pv * invMassB);
  bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() -
                               rB.cross(Pv) * invInertiaB);
}

void RevoluteConstraint::applyImpulsePointToPoint() {
  if (invDet <= 0.0f)
    return;

  Vec2d dv = bodyB->getVelocity() + rB.cross(bodyB->getAngularVelocityRad()) -
             bodyA->getVelocity() - rA.cross(bodyA->getAngularVelocityRad());

  // imp = M * (dv - bias), with M = inverse of the K matrix above:
  //   M = (1/det) * [k22  -k12]
  //                 [-k12  k11]
  Vec2d impulse((k22 * (dv.x - bias.x) - k12 * (dv.y - bias.y)) * invDet,
                (-k12 * (dv.x - bias.x) + k11 * (dv.y - bias.y)) * invDet);
  P = P + impulse;

  bodyA->setVelocity(bodyA->getVelocity() + impulse * bodyA->getInverseMass());
  bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() +
                               rA.cross(impulse) *
                                   bodyA->getInverseMomentOfInertia());
  bodyB->setVelocity(bodyB->getVelocity() - impulse * bodyB->getInverseMass());
  bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() -
                               rB.cross(impulse) *
                                   bodyB->getInverseMomentOfInertia());
}

void RevoluteConstraint::preStepAngleLimits() {
  float invInertiaA = bodyA->getInverseMomentOfInertia();
  float invInertiaB = bodyB->getInverseMomentOfInertia();
  float k = invInertiaA + invInertiaB;
  angleEffectiveMass = k > kEpsilon ? 1.0f / k : 0.0f;

  float rel = normalizeAngle((bodyB->orientationRad - bodyA->orientationRad) -
                             referenceAngleRad);
  biasLimitLower = 0.0f;
  biasLimitUpper = 0.0f;
  // Lower limit active when rel < lower. Bias wants to push rel upward.
  if (rel < lowerAngleLimitRad)
    biasLimitLower = -kJointBiasFactor * (rel - lowerAngleLimitRad);
  // Upper limit active when rel > upper. Bias wants to push rel downward.
  if (rel > upperAngleLimitRad)
    biasLimitUpper = -kJointBiasFactor * (rel - upperAngleLimitRad);

  // Reset accumulated impulse when a limit goes inactive so stale impulses
  // from a previously-violated limit don't keep pushing the body away.
  if (biasLimitLower == 0.0f)
    PlimitLower = 0.0f;
  if (biasLimitUpper == 0.0f)
    PlimitUpper = 0.0f;

  // Warm-start angle-limit impulses.
  float dLower = PlimitLower;
  float dUpper = PlimitUpper;
  bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() -
                                (dLower + dUpper) * invInertiaA);
  bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() +
                                (dLower + dUpper) * invInertiaB);
}

void RevoluteConstraint::applyImpulseAngleLimits() {
  if (angleEffectiveMass <= 0.0f)
    return;

  float invInertiaA = bodyA->getInverseMomentOfInertia();
  float invInertiaB = bodyB->getInverseMomentOfInertia();
  float relVel = bodyB->getAngularVelocityRad() - bodyA->getAngularVelocityRad();

  // Lower limit: only ever pushes rel angle upward (positive impulse on B,
  // negative on A). Accumulator clamped to >= 0.
  if (biasLimitLower != 0.0f) {
    float dP = angleEffectiveMass * (-relVel + biasLimitLower);
    float P0 = PlimitLower;
    PlimitLower = std::max(P0 + dP, 0.0f);
    dP = PlimitLower - P0;
    bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() - dP * invInertiaA);
    bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() + dP * invInertiaB);
  }

  // Upper limit: only ever pushes rel angle downward. Accumulator clamped to <= 0.
  if (biasLimitUpper != 0.0f) {
    float dP = angleEffectiveMass * (-relVel + biasLimitUpper);
    float P0 = PlimitUpper;
    PlimitUpper = std::min(P0 + dP, 0.0f);
    dP = PlimitUpper - P0;
    bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() - dP * invInertiaA);
    bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() + dP * invInertiaB);
  }
}
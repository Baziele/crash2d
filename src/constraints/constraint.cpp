#include "../../include/constraints/constraint.h"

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

void translateBody(Body &body, const Vec2d &delta) {
  if (body.getInverseMass() <= 0.0f)
    return;
  body.center = body.center + delta;
  body.oldCenter = body.oldCenter + delta;
}

void rotateBody(Body &body, float deltaAngleRad) {
  if (body.getInverseMomentOfInertia() <= 0.0f)
    return;
  body.orientationRad += deltaAngleRad;
  body.oldOrientationRad += deltaAngleRad;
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

void Constraint::solveVelocity(float timeStep) { (void)timeStep; }

Vec2d Constraint::getAnchorA() const {
  return bodyA ? localToWorld(*bodyA, localAnchorA) : Vec2d(0, 0);
}

Vec2d Constraint::getAnchorB() const {
  return bodyB ? localToWorld(*bodyB, localAnchorB) : Vec2d(0, 0);
}

bool Constraint::connects(const Body *first, const Body *second) const {
  return (bodyA == first && bodyB == second) || (bodyA == second && bodyB == first);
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

void Constraint::solveDistance(float targetDistance, float stiffness,
                               bool enforceOnlyMaxDistance) {
  if (!bodyA || !bodyB || (bodyA->isStatic() && bodyB->isStatic()))
    return;

  Vec2d anchorA = getAnchorA();
  Vec2d anchorB = getAnchorB();
  Vec2d delta = anchorB - anchorA;
  float currentDistance = delta.length();
  if (currentDistance < kEpsilon)
    return;
  if (enforceOnlyMaxDistance && currentDistance <= targetDistance)
    return;

  float correctionError = currentDistance - targetDistance;
  Vec2d normal = delta * (1.0f / currentDistance);
  Vec2d rA = anchorA - bodyA->center;
  Vec2d rB = anchorB - bodyB->center;

  float invMassA = bodyA->getInverseMass();
  float invMassB = bodyB->getInverseMass();
  float invInertiaA = bodyA->getInverseMomentOfInertia();
  float invInertiaB = bodyB->getInverseMomentOfInertia();
  float rACrossN = rA.cross(normal);
  float rBCrossN = rB.cross(normal);
  float denominator = invMassA + invMassB + rACrossN * rACrossN * invInertiaA +
                      rBCrossN * rBCrossN * invInertiaB;
  if (denominator <= 0.0f)
    return;

  Vec2d correction = normal * (correctionError * clampStiffness(stiffness) /
                               denominator);

  if (invMassA > 0.0f)
    translateBody(*bodyA, correction * invMassA);
  if (invInertiaA > 0.0f)
    rotateBody(*bodyA, rACrossN * correctionError * clampStiffness(stiffness) *
                           invInertiaA / denominator);

  if (invMassB > 0.0f)
    translateBody(*bodyB, correction * -invMassB);
  if (invInertiaB > 0.0f)
    rotateBody(*bodyB, -rBCrossN * correctionError * clampStiffness(stiffness) *
                           invInertiaB / denominator);
}

void Constraint::dampVelocityAlong(const Vec2d &axis, float strength) {
  if (!bodyA || !bodyB)
    return;

  float axisLength = axis.length();
  if (axisLength < kEpsilon)
    return;
  Vec2d normal = axis * (1.0f / axisLength);

  Vec2d anchorA = getAnchorA();
  Vec2d anchorB = getAnchorB();
  Vec2d rA = anchorA - bodyA->center;
  Vec2d rB = anchorB - bodyB->center;

  float invMassA = bodyA->getInverseMass();
  float invMassB = bodyB->getInverseMass();
  float invInertiaA = bodyA->getInverseMomentOfInertia();
  float invInertiaB = bodyB->getInverseMomentOfInertia();
  float rACrossN = rA.cross(normal);
  float rBCrossN = rB.cross(normal);
  float denominator = invMassA + invMassB + rACrossN * rACrossN * invInertiaA +
                      rBCrossN * rBCrossN * invInertiaB;
  if (denominator <= 0.0f)
    return;

  Vec2d velocityA = bodyA->getVelocity();
  Vec2d velocityB = bodyB->getVelocity();
  float angularVelocityA = bodyA->getAngularVelocityRad();
  float angularVelocityB = bodyB->getAngularVelocityRad();
  Vec2d anchorVelocityA = velocityA + rA.cross(angularVelocityA);
  Vec2d anchorVelocityB = velocityB + rB.cross(angularVelocityB);
  float relativeVelocity = (anchorVelocityB - anchorVelocityA).dot(normal);
  float impulseMagnitude =
      relativeVelocity * clampStiffness(strength) / denominator;
  Vec2d impulse = normal * impulseMagnitude;

  if (invMassA > 0.0f)
    bodyA->setVelocity(velocityA + impulse * invMassA);
  if (invInertiaA > 0.0f)
    bodyA->setAngularVelocityRad(angularVelocityA +
                                 rACrossN * impulseMagnitude * invInertiaA);

  if (invMassB > 0.0f)
    bodyB->setVelocity(velocityB - impulse * invMassB);
  if (invInertiaB > 0.0f)
    bodyB->setAngularVelocityRad(angularVelocityB -
                                 rBCrossN * impulseMagnitude * invInertiaB);
}

void Constraint::applyAngularCorrection(float correction, float inverseWeightA,
                                        float inverseWeightB) {
  if (!bodyA || !bodyB)
    return;

  float totalWeight = inverseWeightA + inverseWeightB;
  if (totalWeight <= 0.0f)
    return;

  if (inverseWeightA > 0.0f)
    rotateBody(*bodyA, correction * inverseWeightA / totalWeight);
  if (inverseWeightB > 0.0f)
    rotateBody(*bodyB, -correction * inverseWeightB / totalWeight);
}

DistanceConstraint::DistanceConstraint(
    Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
    const Vec2d &globalAnchorB, float distance, float stiffness,
    bool collideConnected, bool shouldRender)
    : Constraint(bodyA, bodyB, globalAnchorA, globalAnchorB, collideConnected,
                 shouldRender),
      distance(distance), stiffness(clampStiffness(stiffness)) {}

void DistanceConstraint::solvePosition(float timeStep) {
  (void)timeStep;
  solveDistance(distance, stiffness, false);
}

void DistanceConstraint::solveVelocity(float timeStep) {
  (void)timeStep;
  dampVelocityAlong(getAnchorB() - getAnchorA(), stiffness);
}

RopeConstraint::RopeConstraint(Body *bodyA, Body *bodyB,
                               const Vec2d &globalAnchorA,
                               const Vec2d &globalAnchorB, float maxDistance,
                               bool collideConnected, bool shouldRender)
    : Constraint(bodyA, bodyB, globalAnchorA, globalAnchorB, collideConnected,
                 shouldRender),
      maxDistance(maxDistance) {}

void RopeConstraint::solvePosition(float timeStep) {
  (void)timeStep;
  solveDistance(maxDistance, 1.0f, true);
}

void RopeConstraint::solveVelocity(float timeStep) {
  (void)timeStep;
  Vec2d axis = getAnchorB() - getAnchorA();
  if (axis.length() > maxDistance)
    dampVelocityAlong(axis, 1.0f);
}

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

void RevoluteConstraint::solvePosition(float timeStep) {
  (void)timeStep;
  solveDistance(0.0f, 1.0f, false);
  solveAngleLimits();
}

void RevoluteConstraint::solveVelocity(float timeStep) {
  (void)timeStep;
  dampVelocityAlong(getAnchorB() - getAnchorA(), 1.0f);
}

void RevoluteConstraint::solveAngleLimits() {
  if (!hasAngleLimits || !bodyA || !bodyB)
    return;

  float relativeAngle =
      normalizeAngle((bodyB->orientationRad - bodyA->orientationRad) -
                     referenceAngleRad);
  float correction = 0.0f;
  if (relativeAngle < lowerAngleLimitRad)
    correction = relativeAngle - lowerAngleLimitRad;
  else if (relativeAngle > upperAngleLimitRad)
    correction = relativeAngle - upperAngleLimitRad;
  else
    return;

  applyAngularCorrection(correction, bodyA->getInverseMomentOfInertia(),
                         bodyB->getInverseMomentOfInertia());
}

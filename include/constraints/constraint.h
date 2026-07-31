#pragma once

#include "../../include/bodies/body.h"
#include "../../include/utils/vec2d.h"

// Per-step Baumgarte bias factor for joints. Same damping philosophy as
// kArbiterBiasFactor for contacts: a small factor (0.2) lets position drift
// bleed off gradually across iterations instead of snapping and overshooting.
inline constexpr float kJointBiasFactor = 0.2f;

class Constraint {
public:
  Body *bodyA;
  Body *bodyB;
  bool collideConnected = true;
  bool shouldRender = false;

  Constraint(Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
             const Vec2d &globalAnchorB, bool collideConnected = true,
             bool shouldRender = false);
  virtual ~Constraint() = default;

  // One-time per-step setup: compute effective mass, Baumgarte bias, and
  // apply the warm-start (accumulated impulse from the previous step).
  virtual void preStep(float dt);
  // One Gauss-Seidel iteration of the velocity constraint. Called the same
  // number of times as the contact solver, in the same loop, so joints and
  // contacts equilibrate together instead of in competing phases.
  virtual void applyImpulse();

  Vec2d getAnchorA() const;
  Vec2d getAnchorB() const;
  bool connects(const Body *first, const Body *second) const;

protected:
  Vec2d localAnchorA;
  Vec2d localAnchorB;

  static Vec2d worldToLocal(const Body &body, const Vec2d &worldPoint);
  static Vec2d localToWorld(const Body &body, const Vec2d &localPoint);
  static float clampStiffness(float stiffness);
};

// |C| = |anchorB - anchorA| = distance, two-sided. Stiffness in [0,1] maps to
// the Baumgarte bias factor: 1.0 = rigid-ish, <1 = soft.
class DistanceConstraint : public Constraint {
public:
  float distance;
  float stiffness;

  DistanceConstraint(Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
                     const Vec2d &globalAnchorB, float distance,
                     float stiffness = 1.0f, bool collideConnected = true,
                     bool shouldRender = false);

  void preStep(float dt) override;
  void applyImpulse() override;

private:
  // Warm-started accumulated 1D impulse along the axis.
  float P = 0.0f;
  Vec2d axis;        // unit, from A to B
  float effectiveMass = 0.0f;
  float bias = 0.0f;  // Baumgarte position-error bias (per-step units)
};

// One-sided distance: only acts when |anchorB - anchorA| > maxDistance.
// Accumulated impulse is clamped to one sign so the rope only ever pulls.
class RopeConstraint : public Constraint {
public:
  float maxDistance;

  RopeConstraint(Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
                 const Vec2d &globalAnchorB, float maxDistance,
                 bool collideConnected = true, bool shouldRender = false);

  void preStep(float dt) override;
  void applyImpulse() override;

private:
  float P = 0.0f;
  Vec2d axis;
  float effectiveMass = 0.0f;
  float bias = 0.0f;
  bool active = false;
};

class RevoluteConstraint : public Constraint {
public:
  bool hasAngleLimits = false;
  float lowerAngleLimitRad = 0.0f;
  float upperAngleLimitRad = 0.0f;

  // Connected bodies default to NOT colliding because a revolute joint forces
  // the two anchors to coincide, which the contact solver would otherwise
  // continually try to push apart, producing visible jitter in chains.
  RevoluteConstraint(Body *bodyA, Body *bodyB, const Vec2d &globalAnchor,
                     bool collideConnected = false, bool shouldRender = false);

  void setAngleLimitsRad(float lowerAngleLimitRad, float upperAngleLimitRad);
  void setAngleLimitsDeg(float lowerAngleLimitDeg, float upperAngleLimitDeg);
  void clearAngleLimits();

  void preStep(float dt) override;
  void applyImpulse() override;

private:
  float referenceAngleRad;

  // Point-to-point (2D) state.
  Vec2d P{0, 0};
  Vec2d rA, rB;
  float k11 = 0, k12 = 0, k22 = 0, invDet = 0;
  Vec2d bias{0, 0};

  // Angle-limit (1D) state, two separate accumulators so each limit can
  // accumulate only its allowed-sign impulses independently.
  float angleEffectiveMass = 0;
  float PlimitLower = 0;
  float PlimitUpper = 0;
  float biasLimitLower = 0;
  float biasLimitUpper = 0;

  void preStepPointToPoint();
  void applyImpulsePointToPoint();
  void preStepAngleLimits();
  void applyImpulseAngleLimits();
};
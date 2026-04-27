#pragma once

#include "../../include/bodies/body.h"
#include "../../include/utils/vec2d.h"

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

  virtual void solvePosition(float timeStep) = 0;
  virtual void solveVelocity(float timeStep);

  Vec2d getAnchorA() const;
  Vec2d getAnchorB() const;
  bool connects(const Body *first, const Body *second) const;

protected:
  Vec2d localAnchorA;
  Vec2d localAnchorB;

  static Vec2d worldToLocal(const Body &body, const Vec2d &worldPoint);
  static Vec2d localToWorld(const Body &body, const Vec2d &localPoint);
  static float clampStiffness(float stiffness);

  void solveDistance(float targetDistance, float stiffness,
                     bool enforceOnlyMaxDistance);
  void dampVelocityAlong(const Vec2d &axis, float strength);
  void applyAngularCorrection(float correction, float inverseWeightA,
                              float inverseWeightB);
};

class DistanceConstraint : public Constraint {
public:
  float distance;
  float stiffness;

  DistanceConstraint(Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
                     const Vec2d &globalAnchorB, float distance,
                     float stiffness = 1.0f, bool collideConnected = true,
                     bool shouldRender = false);

  void solvePosition(float timeStep) override;
  void solveVelocity(float timeStep) override;
};

class RopeConstraint : public Constraint {
public:
  float maxDistance;

  RopeConstraint(Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
                 const Vec2d &globalAnchorB, float maxDistance,
                 bool collideConnected = true, bool shouldRender = false);

  void solvePosition(float timeStep) override;
  void solveVelocity(float timeStep) override;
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

  void solvePosition(float timeStep) override;
  void solveVelocity(float timeStep) override;

private:
  float referenceAngleRad;
  void solvePointToPointPosition();
  void solvePointToPointVelocity();
  void solveAngleLimits();
};

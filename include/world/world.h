#pragma once

#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/constraints/constraint.h"
#include "../../include/solver/collision.h"
#include "../../include/utils/vec2d.h"

#include <memory>
#include <vector>

class World {
public:
  Vec2d gravity;
  std::vector<Manifold> manifolds;
  std::vector<Manifold> circleCircleManifolds;
  std::vector<Manifold> circlePolygonManifolds;
  std::vector<std::unique_ptr<Body>> bodies;
  std::vector<std::unique_ptr<Constraint>> constraints;

  World(Vec2d gravity);

  Body *addBody(Circle &circle);
  Body *addBody(Polygon &polygon);

  DistanceConstraint *addDistanceConstraint(
      Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
      const Vec2d &globalAnchorB, float distance, float stiffness = 1.0f,
      bool collideConnected = true, bool shouldRender = false);
  RopeConstraint *addRopeConstraint(Body *bodyA, Body *bodyB,
                                    const Vec2d &globalAnchorA,
                                    const Vec2d &globalAnchorB,
                                    float maxDistance,
                                    bool collideConnected = true,
                                    bool shouldRender = false);
  RevoluteConstraint *addRevoluteConstraint(
      Body *bodyA, Body *bodyB, const Vec2d &globalAnchor,
      bool collideConnected = false, bool shouldRender = false);

  // Advance the simulation by one fixed time step. Integrates all bodies
  // then runs the collision solver.
  void update(float timeStep);

  void solveCollisions();

private:
  // Nonlinear Gauss-Seidel position solver: repeatedly re-runs SAT against
  // the current positions and pushes overlapping bodies apart. Needed to
  // keep resting stacks from sinking into each other under gravity.
  void resolvePenetrations();

  // Builds the per-pair contact manifolds used by the velocity solver and
  // the renderer's debug draw.
  void buildContactManifolds();

  // Sequential-impulse velocity solver: applies normal + Coulomb-friction
  // impulses at every contact, iterating to convergence.
  void applyContactImpulses();
  void solveConstraints(float timeStep);
  void solveConstraintVelocities(float timeStep);
  bool shouldBodiesCollide(const Body *bodyA, const Body *bodyB) const;

  void buildPolygonPolygonManifold(Polygon *polygon1, Polygon *polygon2);
  bool resolvePolygonPolygonPenetration(Polygon &polygon1, Polygon &polygon2);
  bool resolveCircleCirclePenetration(Circle &circle1, Circle &circle2);
  bool resolveCirclePolygonPenetration(Circle &circle, Polygon &polygon);
};

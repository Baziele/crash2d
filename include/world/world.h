#pragma once

#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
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

  World(Vec2d gravity);

  void addBody(Circle &circle);
  void addBody(Polygon &polygon);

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

  void buildPolygonPolygonManifold(Polygon *polygon1, Polygon *polygon2);
  bool resolvePolygonPolygonPenetration(Polygon &polygon1, Polygon &polygon2);
  bool resolveCircleCirclePenetration(Circle &circle1, Circle &circle2);
  bool resolveCirclePolygonPenetration(Circle &circle, Polygon &polygon);
};

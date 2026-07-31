#pragma once

#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/constraints/constraint.h"
#include "../../include/solver/arbiter.h"
#include "../../include/solver/collision.h"
#include "../../include/utils/vec2d.h"

#include <map>
#include <memory>
#include <vector>

class World {
public:
  Vec2d gravity;
  std::vector<std::unique_ptr<Body>> bodies;
  std::vector<std::unique_ptr<Constraint>> constraints;

  // Persistent shape-pair arbiters. Survive across steps so accumulated
  // normal/friction impulses can be warm-started; the per-step Manifold
  // vector that lived here before was the #1 source of resting jitter.
  std::map<ArbiterKey, Arbiter> arbiters;

  World(Vec2d gravity);

  Body *addBody(Body &body);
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

  // Advance the simulation by one fixed time step. The pipeline mirrors
  // Box2D-Lite's World::Step:
  //   1. integrate forces -> velocity
  //   2. broad-phase: detect collisions, update persistent arbiters
  //   3. PreStep arbiters + joints (masses, Baumgarte bias, warm-start)
  //   4. sequential impulses: contacts + joints interleaved, one loop
  //   5. integrate velocities -> positions
  // No separate position-projection pass: penetration is corrected via the
  // Baumgarte bias term living in the velocity solver, which is gentler
  // and naturally couples to rotation via the contact's effective mass.
  void update(float timeStep);

private:
  // Detect every colliding shape-pair, populate fresh contact data and
  // update the persistent arbiter map (inserting new arbiters, updating
  // existing ones with warm-start carry-over, erasing dead ones).
  void broadPhase();

  // Build a fresh contact list for one (bodyA, shapeA, bodyB, shapeB) pair
  // with the contact normal oriented from key-a toward key-b. Returns an
  // empty vector when the shapes do not overlap.
  std::vector<Contact> buildContacts(Body *bodyA, std::size_t shapeA,
                                     Body *bodyB, std::size_t shapeB);

  // Skip a body-pair if a joint that disables collision connects them.
  bool shouldBodiesCollide(const Body *bodyA, const Body *bodyB) const;
};
#include "../../include/world/world.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/bodies/shape.h"
#include "../../include/constraints/constraint.h"
#include "../../include/solver/collision.h"
#include "../../include/utils/vec2d.h"

#include <algorithm>
#include <cmath>
#include <memory>

namespace {
// Position-solver tuning. The per-iteration correction factor is deliberately
// high so a stack of bodies fully separates within one frame.
constexpr int kPositionIterations = 8;
constexpr float kPositionPercent = 0.8f;
constexpr float kPositionSlop = 0.01f;

// Velocity-solver iteration count (sequential impulses).
constexpr int kVelocityIterations = 8;

// Joint chains need more iterations than contacts because positional error has
// to propagate across every connected link one constraint at a time.
constexpr int kConstraintPositionIterations = 32;
constexpr int kConstraintVelocityIterations = 16;

// --- Shape-pair collision dispatch ------------------------------------------
// Given two bodies and a shape index on each, run the appropriate SAT check
// (circle-circle, circle-polygon, polygon-polygon) and return an MTV tagged
// with the owning body pointers. The circle is always the reference body in
// circle-polygon checks, matching what checkCirclePolygonCollision expects.

MTV checkShapePair(Body *bodyA, size_t shapeIndexA, Body *bodyB,
                   size_t shapeIndexB) {
  const Shape &sa = bodyA->shapes[shapeIndexA];
  const Shape &sb = bodyB->shapes[shapeIndexB];

  if (auto *ca = std::get_if<CircleShape>(&sa)) {
    if (auto *cb = std::get_if<CircleShape>(&sb)) {
      Vec2d cA = shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      Vec2d cB = shapeWorldCenter(sb, bodyB->center, bodyB->orientationRad);
      return checkCircleCircleCollision(cA, ca->radius, cB, cb->radius, bodyA,
                                        bodyB);
    }
    if (auto *pb = std::get_if<PolygonShape>(&sb)) {
      Vec2d cA = shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      std::vector<Vec2d> wvB = polygonWorldVertices(*pb, bodyB->center,
                                                     bodyB->orientationRad);
      return checkCirclePolygonCollision(cA, ca->radius, wvB, bodyB->center,
                                         bodyA, bodyB);
    }
  }
  if (auto *pa = std::get_if<PolygonShape>(&sa)) {
    if (auto *cb = std::get_if<CircleShape>(&sb)) {
      Vec2d cB = shapeWorldCenter(sb, bodyB->center, bodyB->orientationRad);
      std::vector<Vec2d> wvA = polygonWorldVertices(*pa, bodyA->center,
                                                     bodyA->orientationRad);
      return checkCirclePolygonCollision(cB, cb->radius, wvA, bodyA->center,
                                         bodyB, bodyA);
    }
    if (auto *pb = std::get_if<PolygonShape>(&sb)) {
      std::vector<Vec2d> wvA = polygonWorldVertices(*pa, bodyA->center,
                                                      bodyA->orientationRad);
      std::vector<Vec2d> wvB = polygonWorldVertices(*pb, bodyB->center,
                                                      bodyB->orientationRad);
      return checkCollision(wvA, bodyA->center, wvB, bodyB->center, bodyA,
                            bodyB);
    }
  }
  return MTV(false);
}

// Generate a contact manifold from an MTV produced by checkShapePair.
// The geometry needed by the manifold generator (world vertices for polygons,
// world center + radius for circles) is re-derived from the shapes here.

Manifold generateShapePairManifold(const MTV &mtv, Body *bodyA,
                                   size_t shapeIndexA, Body *bodyB,
                                   size_t shapeIndexB) {
  const Shape &sa = bodyA->shapes[shapeIndexA];
  const Shape &sb = bodyB->shapes[shapeIndexB];

  if (auto *ca = std::get_if<CircleShape>(&sa)) {
    if (std::holds_alternative<CircleShape>(sb)) {
      Vec2d refCenter =
          shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      return generateCircleCircleManifold(mtv, refCenter, ca->radius);
    }
    if (std::holds_alternative<PolygonShape>(sb)) {
      Vec2d circleCenter =
          shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      return generateCirclePolygonManifold(mtv, circleCenter, ca->radius);
    }
  }
  if (auto *pa = std::get_if<PolygonShape>(&sa)) {
    if (auto *cb = std::get_if<CircleShape>(&sb)) {
      // Circle is the reference (bodyB); polygon is the incident (bodyA).
      Vec2d circleCenter =
          shapeWorldCenter(sb, bodyB->center, bodyB->orientationRad);
      return generateCirclePolygonManifold(mtv, circleCenter, cb->radius);
    }
    if (auto *pb = std::get_if<PolygonShape>(&sb)) {
      std::vector<Vec2d> wvA = polygonWorldVertices(*pa, bodyA->center,
                                                     bodyA->orientationRad);
      std::vector<Vec2d> wvB = polygonWorldVertices(*pb, bodyB->center,
                                                     bodyB->orientationRad);
      if (mtv.referenceBody == bodyA)
        return generateManifold(mtv, wvA, wvB);
      else
        return generateManifold(mtv, wvB, wvA);
    }
  }
  return Manifold(Vec2d(0, 0), {}, nullptr, nullptr);
}

// Apply position correction (Baumgarte-style) from an MTV. Shifts both
// bodies' center AND oldCenter so Verlet linear velocity is preserved.
bool applyPositionCorrection(const MTV &mtv) {
  if (!mtv.isColliding || !mtv.referenceBody || !mtv.incidentBody)
    return false;

  Body *refBody = const_cast<Body *>(mtv.referenceBody);
  Body *incBody = const_cast<Body *>(mtv.incidentBody);
  if (refBody->isStatic() && incBody->isStatic())
    return false;

  float penetration = mtv.overlap - kPositionSlop;
  if (penetration <= 0.0f)
    return false;

  float invMassA = refBody->getInverseMass();
  float invMassB = incBody->getInverseMass();
  float totalInvMass = invMassA + invMassB;
  if (totalInvMass <= 0.0f)
    return false;

  Vec2d correction =
      mtv.normal * (penetration * kPositionPercent / totalInvMass);

  if (invMassA > 0.0f) {
    refBody->center = refBody->center - correction * invMassA;
    refBody->oldCenter = refBody->oldCenter - correction * invMassA;
  }
  if (invMassB > 0.0f) {
    incBody->center = incBody->center + correction * invMassB;
    incBody->oldCenter = incBody->oldCenter + correction * invMassB;
  }
  return true;
}
} // namespace

World::World(Vec2d gravity) : gravity(gravity) {}

Body *World::addBody(Body &body) {
  bodies.push_back(std::make_unique<Body>(body));
  return bodies.back().get();
}

Body *World::addBody(Circle &circle) {
  bodies.push_back(std::make_unique<Circle>(circle));
  return bodies.back().get();
}

Body *World::addBody(Polygon &polygon) {
  bodies.push_back(std::make_unique<Polygon>(polygon));
  return bodies.back().get();
}

DistanceConstraint *World::addDistanceConstraint(
    Body *bodyA, Body *bodyB, const Vec2d &globalAnchorA,
    const Vec2d &globalAnchorB, float distance, float stiffness,
    bool collideConnected, bool shouldRender) {
  auto constraint = std::make_unique<DistanceConstraint>(
      bodyA, bodyB, globalAnchorA, globalAnchorB, distance, stiffness,
      collideConnected, shouldRender);
  DistanceConstraint *result = constraint.get();
  constraints.push_back(std::move(constraint));
  return result;
}

RopeConstraint *World::addRopeConstraint(Body *bodyA, Body *bodyB,
                                         const Vec2d &globalAnchorA,
                                         const Vec2d &globalAnchorB,
                                         float maxDistance,
                                         bool collideConnected,
                                         bool shouldRender) {
  auto constraint = std::make_unique<RopeConstraint>(
      bodyA, bodyB, globalAnchorA, globalAnchorB, maxDistance, collideConnected,
      shouldRender);
  RopeConstraint *result = constraint.get();
  constraints.push_back(std::move(constraint));
  return result;
}

RevoluteConstraint *World::addRevoluteConstraint(Body *bodyA, Body *bodyB,
                                                 const Vec2d &globalAnchor,
                                                 bool collideConnected,
                                                 bool shouldRender) {
  auto constraint = std::make_unique<RevoluteConstraint>(
      bodyA, bodyB, globalAnchor, collideConnected, shouldRender);
  RevoluteConstraint *result = constraint.get();
  constraints.push_back(std::move(constraint));
  return result;
}

void World::update(float timeStep) {
  for (auto &body : bodies)
    body->update(timeStep, gravity);

  solveCollisions();
}

void World::solveCollisions() {
  for (auto &body : bodies)
    body->setColliding(false);
  manifolds.clear();

  resolvePenetrations();
  solveConstraints(0.0f);
  buildContactManifolds();
  applyContactImpulses();
  solveConstraintVelocities(0.0f);
}

void World::resolvePenetrations() {
  for (int iter = 0; iter < kPositionIterations; ++iter) {
    bool anyPenetration = false;

    for (size_t i = 0; i < bodies.size(); ++i) {
      for (size_t j = i + 1; j < bodies.size(); ++j) {
        if (!bodies[i]->isCollidable() || !bodies[j]->isCollidable())
          continue;
        if (!shouldBodiesCollide(bodies[i].get(), bodies[j].get()))
          continue;

        // Nested shape-pair loop: test every shape on body i against every
        // shape on body j. Same-body shape pairs are never tested (the i<j
        // body loop skips them), so a composite's overlapping components
        // (e.g. a capsule's circle end caps touching the rect) don't
        // self-collide.
        for (size_t si = 0; si < bodies[i]->shapes.size(); ++si) {
          for (size_t sj = 0; sj < bodies[j]->shapes.size(); ++sj) {
            MTV mtv = checkShapePair(bodies[i].get(), si, bodies[j].get(), sj);
            if (applyPositionCorrection(mtv))
              anyPenetration = true;
          }
        }
      }
    }
    if (!anyPenetration)
      break;
  }
}

void World::buildContactManifolds() {
  for (size_t i = 0; i < bodies.size(); ++i) {
    for (size_t j = i + 1; j < bodies.size(); ++j) {
      if (!bodies[i]->isCollidable() || !bodies[j]->isCollidable())
        continue;
      if (!shouldBodiesCollide(bodies[i].get(), bodies[j].get()))
        continue;

      for (size_t si = 0; si < bodies[i]->shapes.size(); ++si) {
        for (size_t sj = 0; sj < bodies[j]->shapes.size(); ++sj) {
          MTV mtv = checkShapePair(bodies[i].get(), si, bodies[j].get(), sj);
          if (mtv.isColliding) {
            bodies[i]->setColliding(true);
            bodies[j]->setColliding(true);
            manifolds.push_back(generateShapePairManifold(
                mtv, bodies[i].get(), si, bodies[j].get(), sj));
          }
        }
      }
    }
  }
}

void World::solveConstraints(float timeStep) {
  for (int iteration = 0; iteration < kConstraintPositionIterations;
       ++iteration) {
    for (auto &constraint : constraints)
      constraint->solvePosition(timeStep);
  }
}

void World::solveConstraintVelocities(float timeStep) {
  for (int iteration = 0; iteration < kConstraintVelocityIterations;
       ++iteration) {
    for (auto &constraint : constraints)
      constraint->solveVelocity(timeStep);
  }
}

bool World::shouldBodiesCollide(const Body *bodyA, const Body *bodyB) const {
  for (const auto &constraint : constraints) {
    if (!constraint->collideConnected && constraint->connects(bodyA, bodyB))
      return false;
  }
  return true;
}

void World::applyContactImpulses() {
  for (int iteration = 0; iteration < kVelocityIterations; ++iteration) {
    for (auto &manifold : manifolds) {
      if (manifold.contactPoints.empty())
        continue;
      if (!manifold.referenceBody || !manifold.incidentBody)
        continue;

      Body *refBody = const_cast<Body *>(manifold.referenceBody);
      Body *incBody = const_cast<Body *>(manifold.incidentBody);

      float restitution =
          std::max(refBody->getRestitution(), incBody->getRestitution());

      // Pair friction: geometric mean. A frictionless body (mu = 0)
      // produces a frictionless pair.
      float frictionProduct =
          std::max(0.0f, refBody->getFriction() * incBody->getFriction());
      float friction = std::sqrt(frictionProduct);

      // Split impulse evenly across contacts; the iteration loop lets
      // the total impulse converge to the correct value via Gauss-Seidel.
      float invContacts =
          1.0f / std::max<size_t>(1u, manifold.contactPoints.size());
      for (auto &contact : manifold.contactPoints) {
        resolveCollision(*refBody, *incBody, contact, manifold.normal,
                         restitution, friction, invContacts);
      }
    }
  }
}

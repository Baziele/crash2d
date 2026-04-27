#include "../../include/world/world.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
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
} // namespace

World::World(Vec2d gravity) : gravity(gravity) {}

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
  circleCircleManifolds.clear();
  circlePolygonManifolds.clear();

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

        Polygon *polygon1 = dynamic_cast<Polygon *>(bodies[i].get());
        Polygon *polygon2 = dynamic_cast<Polygon *>(bodies[j].get());
        Circle *circle1 = dynamic_cast<Circle *>(bodies[i].get());
        Circle *circle2 = dynamic_cast<Circle *>(bodies[j].get());
        if (polygon1 && polygon2) {

          anyPenetration =
              resolvePolygonPolygonPenetration(*polygon1, *polygon2) ||
              anyPenetration;
        }

        if (circle1 && circle2) {

          anyPenetration =
              resolveCircleCirclePenetration(*circle1, *circle2) ||
              anyPenetration;
        }

        if (polygon1 && circle2) {
          anyPenetration =
              resolveCirclePolygonPenetration(*circle2, *polygon1) ||
              anyPenetration;
        }

        if (circle1 && polygon2) {
          anyPenetration =
              resolveCirclePolygonPenetration(*circle1, *polygon2) ||
              anyPenetration;
        }
      }
    }
    if (!anyPenetration)
      break;
  }
}

bool World::resolvePolygonPolygonPenetration(Polygon &polygon1,
                                             Polygon &polygon2) {
  bool anyPenetration = false;
  if (!polygon1.isCollidable() || !polygon2.isCollidable())
    return false;
  if (polygon1.isStatic() && polygon2.isStatic())
    return false;

  MTV mtv = checkCollision(polygon1, polygon2);
  if (!mtv.isColliding)
    return false;

  // checkCollision() guarantees mtv.normal points from the
  // reference body to the incident body, and that those
  // pointers reference polygon1 / polygon2.
  const auto *refBodyPtr = std::get_if<const Polygon *>(&mtv.referenceBody);
  const auto *incBodyPtr = std::get_if<const Polygon *>(&mtv.incidentBody);
  if (!refBodyPtr || !incBodyPtr)
    return false;
  auto *refBody = const_cast<Polygon *>(*refBodyPtr);
  auto *incBody = const_cast<Polygon *>(*incBodyPtr);

  float penetration = mtv.overlap - kPositionSlop;
  if (penetration <= 0.0f)
    return false;

  float invMassA = refBody->getInverseMass();
  float invMassB = incBody->getInverseMass();
  float totalInvMass = invMassA + invMassB;
  if (totalInvMass <= 0.0f)
    return false;

  anyPenetration = true;

  Vec2d correction =
      mtv.normal * (penetration * kPositionPercent / totalInvMass);

  // Shift center AND oldCenter by the same amount so the
  // Verlet linear velocity is preserved across the correction.
  if (invMassA > 0.0f) {
    refBody->center = refBody->center - correction * invMassA;
    refBody->oldCenter = refBody->oldCenter - correction * invMassA;
  }
  if (invMassB > 0.0f) {
    incBody->center = incBody->center + correction * invMassB;
    incBody->oldCenter = incBody->oldCenter + correction * invMassB;
  }
  return anyPenetration;
}

bool World::resolveCircleCirclePenetration(Circle &circle1, Circle &circle2) {
  bool anyPenetration = false;
  if (!circle1.isCollidable() || !circle2.isCollidable())
    return false;
  if (circle1.isStatic() && circle2.isStatic())
    return false;

  MTV mtv = checkCircleCircleCollision(circle1, circle2);
  if (!mtv.isColliding)
    return false;

  float penetration = mtv.overlap - kPositionSlop;
  if (penetration <= 0.0f)
    return false;

  float invMassA = circle1.getInverseMass();
  float invMassB = circle2.getInverseMass();
  float totalInvMass = invMassA + invMassB;
  if (totalInvMass <= 0.0f)
    return false;

  anyPenetration = true;

  Vec2d correction =
      mtv.normal * (penetration * kPositionPercent / totalInvMass);

  if (invMassA > 0.0f) {
    circle1.center = circle1.center - correction * invMassA;
    circle1.oldCenter = circle1.oldCenter - correction * invMassA;
  }
  if (invMassB > 0.0f) {
    circle2.center = circle2.center + correction * invMassB;
    circle2.oldCenter = circle2.oldCenter + correction * invMassB;
  }
  return anyPenetration;
}

bool World::resolveCirclePolygonPenetration(Circle &circle, Polygon &polygon) {
  bool anyPenetration = false;
  if (!circle.isCollidable() || !polygon.isCollidable())
    return false;
  if (circle.isStatic() && polygon.isStatic())
    return false;

  MTV mtv = checkCirclePolygonCollision(circle, polygon);
  if (!mtv.isColliding)
    return false;

  float penetration = mtv.overlap - kPositionSlop;
  if (penetration <= 0.0f)
    return false;

  float invMassA = circle.getInverseMass();
  float invMassB = polygon.getInverseMass();
  float totalInvMass = invMassA + invMassB;
  if (totalInvMass <= 0.0f)
    return false;

  anyPenetration = true;

  Vec2d correction =
      mtv.normal * (penetration * kPositionPercent / totalInvMass);

  if (invMassA > 0.0f) {
    circle.center = circle.center - correction * invMassA;
    circle.oldCenter = circle.oldCenter - correction * invMassA;
  }
  if (invMassB > 0.0f) {
    polygon.center = polygon.center + correction * invMassB;
    polygon.oldCenter = polygon.oldCenter + correction * invMassB;
  }
  return anyPenetration;
}

void World::buildContactManifolds() {
  for (size_t i = 0; i < bodies.size(); ++i) {

    for (size_t j = i + 1; j < bodies.size(); ++j) {
      if (!bodies[i]->isCollidable() || !bodies[j]->isCollidable())
        continue;
      if (!shouldBodiesCollide(bodies[i].get(), bodies[j].get()))
        continue;

      Polygon *polygon1 = dynamic_cast<Polygon *>(bodies[i].get());
      Polygon *polygon2 = dynamic_cast<Polygon *>(bodies[j].get());
      Circle *circle1 = dynamic_cast<Circle *>(bodies[i].get());
      Circle *circle2 = dynamic_cast<Circle *>(bodies[j].get());
      if (polygon1 && polygon2) {
        MTV mtv = checkCollision(*polygon1, *polygon2);
        if (mtv.isColliding) {
          polygon1->setColliding(true);
          polygon2->setColliding(true);
          manifolds.push_back(generateManifold(mtv));
        }
      }

      if (circle1 && circle2) {
        MTV mtv = checkCircleCircleCollision(*circle1, *circle2);
        if (mtv.isColliding) {
          circle1->setColliding(true);
          circle2->setColliding(true);
          circleCircleManifolds.push_back(generateCircleCircleManifold(mtv));
        }
      }

      if (polygon1 && circle2) {
        MTV mtv = checkCirclePolygonCollision(*circle2, *polygon1);
        if (mtv.isColliding) {
          circle2->setColliding(true);
          polygon1->setColliding(true);
          circlePolygonManifolds.push_back(generateCirclePolygonManifold(mtv));
        }
      }

      if (circle1 && polygon2) {
        MTV mtv = checkCirclePolygonCollision(*circle1, *polygon2);
        if (mtv.isColliding) {
          circle1->setColliding(true);
          polygon2->setColliding(true);
          circlePolygonManifolds.push_back(generateCirclePolygonManifold(mtv));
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
      if (!manifold.contactPoints.empty()) {

        const auto *refBodyPtr =
            std::get_if<const Polygon *>(&manifold.referenceBody);
        const auto *incBodyPtr =
            std::get_if<const Polygon *>(&manifold.incidentBody);
        if (refBodyPtr && incBodyPtr) {
          auto *refBody = const_cast<Polygon *>(*refBodyPtr);
          auto *incBody = const_cast<Polygon *>(*incBodyPtr);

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

    for (auto &manifold : circleCircleManifolds) {
      if (!manifold.contactPoints.empty()) {

        const auto *refBodyPtr =
            std::get_if<const Circle *>(&manifold.referenceBody);
        const auto *incBodyPtr =
            std::get_if<const Circle *>(&manifold.incidentBody);
        if (refBodyPtr && incBodyPtr) {
          auto *refBody = const_cast<Circle *>(*refBodyPtr);
          auto *incBody = const_cast<Circle *>(*incBodyPtr);

          float restitution =
              std::max(refBody->getRestitution(), incBody->getRestitution());

          // Pair friction: geometric mean. A frictionless body (mu = 0)
          // produces a frictionless pair.
          float frictionProduct =
              std::max(0.0f, refBody->getFriction() * incBody->getFriction());
          float friction = std::sqrt(frictionProduct);

          float invContacts =
              1.0f / std::max<size_t>(1u, manifold.contactPoints.size());
          for (auto &contact : manifold.contactPoints) {
            resolveCircleCircleCollision(*refBody, *incBody, contact,
                                         manifold.normal, restitution, friction,
                                         invContacts);
          }
        }
      }
    }

    for (auto &manifold : circlePolygonManifolds) {
      if (!manifold.contactPoints.empty()) {

        const auto *refBodyPtr =
            std::get_if<const Circle *>(&manifold.referenceBody);
        const auto *incBodyPtr =
            std::get_if<const Polygon *>(&manifold.incidentBody);
        if (refBodyPtr && incBodyPtr) {
          auto *refBody = const_cast<Circle *>(*refBodyPtr);
          auto *incBody = const_cast<Polygon *>(*incBodyPtr);

          float restitution =
              std::max(refBody->getRestitution(), incBody->getRestitution());

          float frictionProduct =
              std::max(0.0f, refBody->getFriction() * incBody->getFriction());
          float friction = std::sqrt(frictionProduct);

          float invContacts =
              1.0f / std::max<size_t>(1u, manifold.contactPoints.size());
          for (auto &contact : manifold.contactPoints) {
            resolveCirclePolygonCollision(*refBody, *incBody, contact,
                                          manifold.normal, restitution,
                                          friction, invContacts);
          }
        }
      }
    }
  }
}
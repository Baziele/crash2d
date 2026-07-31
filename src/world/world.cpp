#include "../../include/world/world.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/bodies/shape.h"
#include "../../include/constraints/constraint.h"
#include "../../include/solver/arbiter.h"
#include "../../include/solver/collision.h"
#include "../../include/utils/vec2d.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

namespace {
// Sequential-impulse iterations. Contacts and joints share this budget and
// iterate together; 10 is the Box2D-Lite default and works for bridges /
// stacks of moderate size. Bump if very long chains jitter.
constexpr int kIterations = 10;

// Packed feature ID for single-contact manifolds (circle-circle,
// circle-polygon): no face bookkeeping to match, so a sentinel that always
// matches itself is sufficient.
constexpr uint32_t kSingleContactFeature = 0xFFFFFFFFu;

// Generate a fresh Contact list for one shape-pair, re-using the existing
// SAT + manifold-clipping pipeline. The contact normal is re-oriented (if
// needed) so it points from `keyBodyA` toward `keyBodyB`, where keyBodyA
// is the canonical (lower-pointer) body. The feature ID encodes the
// reference/incident face indices remapped into key-order so it stays
// stable across frames even if the SAT reference role swaps.
std::vector<Contact> buildContactsForKey(Body *bodyA, std::size_t shapeA,
                                          Body *bodyB, std::size_t shapeB,
                                          Body *keyBodyA) {
  const Shape &sa = bodyA->shapes[shapeA];
  const Shape &sb = bodyB->shapes[shapeB];

  MTV mtv(false);
  if (auto *ca = std::get_if<CircleShape>(&sa)) {
    if (auto *cb = std::get_if<CircleShape>(&sb)) {
      Vec2d cA = shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      Vec2d cB = shapeWorldCenter(sb, bodyB->center, bodyB->orientationRad);
      mtv = checkCircleCircleCollision(cA, ca->radius, cB, cb->radius, bodyA,
                                        bodyB);
    } else if (auto *pb = std::get_if<PolygonShape>(&sb)) {
      Vec2d cA = shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      std::vector<Vec2d> wvB = polygonWorldVertices(*pb, bodyB->center,
                                                     bodyB->orientationRad);
      mtv = checkCirclePolygonCollision(cA, ca->radius, wvB, bodyB->center,
                                         bodyA, bodyB);
    }
  } else if (auto *pa = std::get_if<PolygonShape>(&sa)) {
    if (auto *cb = std::get_if<CircleShape>(&sb)) {
      Vec2d cB = shapeWorldCenter(sb, bodyB->center, bodyB->orientationRad);
      std::vector<Vec2d> wvA = polygonWorldVertices(*pa, bodyA->center,
                                                     bodyA->orientationRad);
      mtv = checkCirclePolygonCollision(cB, cb->radius, wvA, bodyA->center,
                                         bodyB, bodyA);
    } else if (auto *pb = std::get_if<PolygonShape>(&sb)) {
      std::vector<Vec2d> wvA = polygonWorldVertices(*pa, bodyA->center,
                                                     bodyA->orientationRad);
      std::vector<Vec2d> wvB = polygonWorldVertices(*pb, bodyB->center,
                                                     bodyB->orientationRad);
      mtv = checkCollision(wvA, bodyA->center, wvB, bodyB->center, bodyA,
                           bodyB);
    }
  }

  if (!mtv.isColliding || !mtv.referenceBody || !mtv.incidentBody)
    return {};

  // Build the manifold (with reference-face indices) from the MTV.
  Manifold m(Vec2d(0, 0), {}, nullptr, nullptr);
  if (auto *ca = std::get_if<CircleShape>(&sa)) {
    if (std::holds_alternative<CircleShape>(sb)) {
      Vec2d refCenter = shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      m = generateCircleCircleManifold(mtv, refCenter, ca->radius);
    } else if (std::holds_alternative<PolygonShape>(sb)) {
      Vec2d circleCenter = shapeWorldCenter(sa, bodyA->center, bodyA->orientationRad);
      m = generateCirclePolygonManifold(mtv, circleCenter, ca->radius);
    }
  } else if (auto *pa = std::get_if<PolygonShape>(&sa)) {
    if (auto *cb = std::get_if<CircleShape>(&sb)) {
      Vec2d circleCenter = shapeWorldCenter(sb, bodyB->center, bodyB->orientationRad);
      m = generateCirclePolygonManifold(mtv, circleCenter, cb->radius);
    } else if (auto *pb = std::get_if<PolygonShape>(&sb)) {
      std::vector<Vec2d> wvA = polygonWorldVertices(*pa, bodyA->center,
                                                     bodyA->orientationRad);
      std::vector<Vec2d> wvB = polygonWorldVertices(*pb, bodyB->center,
                                                     bodyB->orientationRad);
      if (mtv.referenceBody == bodyA)
        m = generateManifold(mtv, wvA, wvB);
      else
        m = generateManifold(mtv, wvB, wvA);
    }
  }

  if (m.contactPoints.empty())
    return {};

  // Orient the normal from keyBodyA toward keyBodyB. The MTV/manifold normal
  // currently points from `referenceBody` to `incidentBody`; if the
  // reference body isn't the key-a, flip the normal and swap the feature's
  // face indices into key-order.
  bool needFlip = (mtv.referenceBody != keyBodyA);
  Vec2d normal = needFlip ? m.normal * -1.0f : m.normal;

  std::size_t faceOnKeyA = static_cast<std::size_t>(-1);
  std::size_t faceOnKeyB = static_cast<std::size_t>(-1);
  if (mtv.referenceBody == keyBodyA) {
    faceOnKeyA = m.refFaceIndex;
    faceOnKeyB = m.incFaceIndex;
  } else {
    faceOnKeyA = m.incFaceIndex;
    faceOnKeyB = m.refFaceIndex;
  }
  uint32_t feature = (faceOnKeyA == static_cast<std::size_t>(-1))
                         ? kSingleContactFeature
                         : (static_cast<uint32_t>(faceOnKeyA & 0xFFFFu) << 16) |
                               static_cast<uint32_t>(faceOnKeyB & 0xFFFFu);

  // Separation: negative when penetrating. The MTV overlap is the penetration
  // depth, so separation = -overlap.
  float separation = -mtv.overlap;

  std::vector<Contact> contacts;
  contacts.reserve(m.contactPoints.size());
  for (const Vec2d &pt : m.contactPoints) {
    Contact c;
    c.position = pt;
    c.normal = normal;
    c.separation = separation;
    c.feature = feature;
    contacts.push_back(c);
  }
  return contacts;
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

RevoluteConstraint *World::addRevoluteConstraint(
    Body *bodyA, Body *bodyB, const Vec2d &globalAnchor,
    bool collideConnected, bool shouldRender) {
  auto constraint = std::make_unique<RevoluteConstraint>(
      bodyA, bodyB, globalAnchor, collideConnected, shouldRender);
  RevoluteConstraint *result = constraint.get();
  constraints.push_back(std::move(constraint));
  return result;
}

bool World::shouldBodiesCollide(const Body *bodyA, const Body *bodyB) const {
  for (const auto &constraint : constraints) {
    if (!constraint->collideConnected && constraint->connects(bodyA, bodyB))
      return false;
  }
  return true;
}

void World::broadPhase() {
  // Build a fresh contact list for every overlapping shape-pair, then
  // reconcile with the persistent arbiter map. Persisted arbiters inherit
  // accumulated impulses via Arbiter::Update.
  std::map<ArbiterKey, std::vector<Contact>> fresh;

  for (std::size_t i = 0; i < bodies.size(); ++i) {
    Body *bi = bodies[i].get();
    if (!bi->isCollidable())
      continue;
    for (std::size_t j = i + 1; j < bodies.size(); ++j) {
      Body *bj = bodies[j].get();
      if (!bj->isCollidable())
        continue;
      if (bi->isStatic() && bj->isStatic())
        continue;
      if (!shouldBodiesCollide(bi, bj))
        continue;

      for (std::size_t si = 0; si < bi->shapes.size(); ++si) {
        for (std::size_t sj = 0; sj < bj->shapes.size(); ++sj) {
          ArbiterKey key(bi, si, bj, sj);
          // buildContactsForKey orients the contact normal toward key.a,
          // the canonical lower-pointer body, so the persistent arbiter's
          // normal direction stays frame-invariant.
          std::vector<Contact> cs =
              buildContactsForKey(bi, si, bj, sj, key.a);
          if (cs.empty())
            continue;
          fresh.emplace(key, std::move(cs));
        }
      }
    }
  }

  // Update existing arbiters and insert new ones.
  for (auto &kv : fresh) {
    auto it = arbiters.find(kv.first);
    if (it == arbiters.end()) {
      Arbiter arb(kv.first.a, kv.first.shapeA, kv.first.b, kv.first.shapeB);
      arb.Update(kv.second);
      arbiters.emplace(kv.first, std::move(arb));
    } else {
      it->second.Update(kv.second);
    }
  }
  // Erase arbiters whose shape-pair no longer collides this step.
  for (auto it = arbiters.begin(); it != arbiters.end();) {
    if (fresh.find(it->first) == fresh.end())
      it = arbiters.erase(it);
    else
      ++it;
  }

  // Refresh the per-body `colliding` flag, used by the renderer.
  for (auto &b : bodies)
    b->setColliding(false);
  for (auto &kv : arbiters) {
    if (!kv.second.contacts.empty()) {
      kv.first.a->setColliding(true);
      kv.first.b->setColliding(true);
    }
  }
}

void World::update(float timeStep) {
  // 1. Integrate forces (gravity + accumulated applyForce/applyTorque) into
  //    per-step velocity. Positions are not touched yet so the constraint
  //    solver can modify velocity before it gets baked into position.
  for (auto &body : bodies)
    body->integrateForces(timeStep, gravity);

  // 2. Broad-phase collision detection; persist arbiters / warm-start.
  broadPhase();

  // 3. PreStep: compute effective masses, Baumgarte bias, restitution bias;
  //    apply the warm-start impulse accumulated from previous frames.
  for (auto &kv : arbiters)
    kv.second.PreStep();
  for (auto &constraint : constraints)
    constraint->preStep(timeStep);

  // 4. Sequential impulses: contacts and joints iterate together so they
  //    equilibrate instead of fighting in separate phases (the prior design
  //    ran joint position correction and contact impulses in independent
  //    loops, which was the second-biggest source of stack/chain jitter).
  for (int iter = 0; iter < kIterations; ++iter) {
    for (auto &kv : arbiters)
      kv.second.ApplyImpulse();
    for (auto &constraint : constraints)
      constraint->applyImpulse();
  }

  // 5. Integrate velocities into positions. Constraint impulses are now
  //    baked into the body's position update for this step.
  for (auto &body : bodies)
    body->integrateVelocities();
}
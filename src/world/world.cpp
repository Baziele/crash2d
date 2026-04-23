#include "../../include/world/world.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/solver/collision.h"
#include "../../include/utils/vec2d.h"

#include <algorithm>
#include <cmath>
#include <memory>

namespace
{
// Position-solver tuning. The per-iteration correction factor is deliberately
// high so a stack of bodies fully separates within one frame.
constexpr int   kPositionIterations = 8;
constexpr float kPositionPercent    = 0.8f;
constexpr float kPositionSlop       = 0.01f;

// Velocity-solver iteration count (sequential impulses).
constexpr int kVelocityIterations = 8;
} // namespace

World::World(Vec2d gravity) : gravity(gravity) {}

void World::addBody(Circle &circle)
{
    bodies.push_back(std::make_unique<Circle>(circle));
}

void World::addBody(Polygon &polygon)
{
    bodies.push_back(std::make_unique<Polygon>(polygon));
}

void World::update(float timeStep)
{
    for (auto &body : bodies)
        body->update(timeStep, gravity);

    solveCollisions();
}

void World::solveCollisions()
{
    for (auto &body : bodies)
        body->setColliding(false);
    manifolds.clear();

    resolvePenetrations();
    buildContactManifolds();
    applyContactImpulses();
}

void World::resolvePenetrations()
{
    for (int iter = 0; iter < kPositionIterations; ++iter)
    {
        bool anyPenetration = false;

        for (size_t i = 0; i < bodies.size(); ++i)
        {
            Polygon *polygon1 = dynamic_cast<Polygon *>(bodies[i].get());
            if (!polygon1) continue;

            for (size_t j = i + 1; j < bodies.size(); ++j)
            {
                Polygon *polygon2 = dynamic_cast<Polygon *>(bodies[j].get());
                if (!polygon2) continue;
                if (polygon1->isStatic() && polygon2->isStatic())
                    continue;

                MTV mtv = checkCollision(*polygon1, *polygon2);
                if (!mtv.isColliding)
                    continue;

                // checkCollision() guarantees mtv.normal points from the
                // reference body to the incident body, and that those
                // pointers reference polygon1 / polygon2.
                Body *refBody = const_cast<Polygon *>(mtv.referenceBody);
                Body *incBody = const_cast<Polygon *>(mtv.incidentBody);
                if (!refBody || !incBody)
                    continue;

                float penetration = mtv.overlap - kPositionSlop;
                if (penetration <= 0.0f)
                    continue;

                float invMassA = refBody->getInverseMass();
                float invMassB = incBody->getInverseMass();
                float totalInvMass = invMassA + invMassB;
                if (totalInvMass <= 0.0f)
                    continue;

                anyPenetration = true;

                Vec2d correction = mtv.normal * (penetration * kPositionPercent / totalInvMass);

                // Shift center AND oldCenter by the same amount so the
                // Verlet linear velocity is preserved across the correction.
                if (invMassA > 0.0f)
                {
                    refBody->center    = refBody->center    - correction * invMassA;
                    refBody->oldCenter = refBody->oldCenter - correction * invMassA;
                }
                if (invMassB > 0.0f)
                {
                    incBody->center    = incBody->center    + correction * invMassB;
                    incBody->oldCenter = incBody->oldCenter + correction * invMassB;
                }
            }
        }

        if (!anyPenetration)
            break;
    }
}

void World::buildContactManifolds()
{
    for (size_t i = 0; i < bodies.size(); ++i)
    {
        Polygon *polygon1 = dynamic_cast<Polygon *>(bodies[i].get());
        if (!polygon1) continue;

        for (size_t j = i + 1; j < bodies.size(); ++j)
        {
            Polygon *polygon2 = dynamic_cast<Polygon *>(bodies[j].get());
            if (!polygon2) continue;

            MTV mtv = checkCollision(*polygon1, *polygon2);
            if (!mtv.isColliding)
                continue;

            polygon1->setColliding(true);
            polygon2->setColliding(true);
            manifolds.push_back(generateManifold(mtv));
        }
    }
}

void World::applyContactImpulses()
{
    for (int iteration = 0; iteration < kVelocityIterations; ++iteration)
    {
        for (auto &manifold : manifolds)
        {
            if (manifold.contactPoints.empty())
                continue;

            Body *refBody = const_cast<Body *>(manifold.referenceBody);
            Body *incBody = const_cast<Body *>(manifold.incidentBody);
            if (!refBody || !incBody)
                continue;

            float restitution = std::max(refBody->getRestitution(), incBody->getRestitution());

            // Pair friction: geometric mean. A frictionless body (mu = 0)
            // produces a frictionless pair.
            float frictionProduct = std::max(0.0f, refBody->getFriction() * incBody->getFriction());
            float friction = std::sqrt(frictionProduct);

            // Split impulse evenly across contacts; the iteration loop lets
            // the total impulse converge to the correct value via Gauss-Seidel.
            float invContacts = 1.0f / std::max<size_t>(1u, manifold.contactPoints.size());
            for (auto &contact : manifold.contactPoints)
            {
                resolveCollision(*refBody, *incBody, contact, manifold.normal,
                                 restitution, friction, invContacts);
            }
        }
    }
}

#include "../../include/utils/vec2d.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/world/world.h"
#include "../../include/solver/collisionDetection.h"
#include <stdio.h>
#include <memory>
#include <algorithm>

World::World(Vec2d gravity)
{
    this->gravity = gravity;
}

void World::addBody(Circle &circle)
{
    Bodies.push_back(std::make_unique<Circle>(circle));
};

void World::addBody(Polygon &polygon)
{
    Bodies.push_back(std::make_unique<Polygon>(polygon));
};

void World::update(float timeStep)
{
    for (size_t i = 0; i < Bodies.size(); ++i)
    {
        Bodies[i]->update(timeStep, gravity);
    }
    solveCollisions();
    // solveCollisions();
}

// Collision resolution is now handled in solveCollisions, which is called after all bodies have been updated for the current time step. This ensures that collision detection and resolution are performed based on the latest positions of all bodies, allowing for more accurate and responsive interactions in the simulation.
void World::solveCollisions()
{
    // First, reset all collision states
    for (auto const &body : Bodies)
    {
        if (auto polygon = dynamic_cast<Polygon *>(body.get()))
        {
            polygon->setColliding(false);
        }
    }

    // clear previous manifolds
    manifolds = {};

    // Check for collisions and set colliding state
    for (size_t i = 0; i < Bodies.size(); ++i)
    {
        if (auto polygon1 = dynamic_cast<Polygon *>(Bodies[i].get()))
        {
            for (size_t j = i + 1; j < Bodies.size(); ++j)
            {
                if (auto polygon2 = dynamic_cast<Polygon *>(Bodies[j].get()))
                {
                    MTV mtv = checkCollision(*polygon1, *polygon2);
                    if (mtv.isColliding)
                    {
                        polygon1->setColliding(true);
                        polygon2->setColliding(true);
                        manifolds.push_back(generateManifold(mtv));
                    }
                }
            }
        }
    }

    // Resolve collisions after all detection.
    const float restitution = 0.05f;
    const float percent = 0.8f; // Penetration correction percentage
    const float slop = 0.03f;   // Penetration allowance

    for (auto &manifold : manifolds)
    {
        if (manifold.contactPoints.empty())
            continue;

        Body *refBody = const_cast<Body *>(manifold.referenceBody);
        Body *incBody = const_cast<Body *>(manifold.incidentBody);
        if (refBody == nullptr || incBody == nullptr)
            continue;

        // Position correction (prevent sinking)
        if (refBody->isStatic() && incBody->isStatic())
            continue;

        float invMassA = refBody->getInverseMass();
        float invMassB = incBody->getInverseMass();

        float totalInvMass = invMassA + invMassB;
        if (totalInvMass <= 0.0f)
            continue;

        float correctionMag = std::max(manifold.penetration - slop, 0.0f) / totalInvMass;
        Vec2d correction = manifold.normal * (correctionMag * percent);

        if (invMassA > 0.0f)
            refBody->center = refBody->center - correction * invMassA;
        if (invMassB > 0.0f)
            incBody->center = incBody->center + correction * invMassB;

        float invContacts = 1.0f / std::max((size_t)1u, manifold.contactPoints.size());
        for (auto &contact : manifold.contactPoints)
        {
            // Split impulse for multiple contacts to avoid extra force.
            resolveCollision(*refBody, *incBody, contact, manifold.normal, restitution);
        }
    }
}
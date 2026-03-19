#include "../../include/utils/vec2d.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/world/world.h"
#include "../../include/solver/collisionDetection.h"
#include <stdio.h>
#include <memory>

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
        Bodies[i]->update(timeStep);
    }
}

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
    for (auto const &body : Bodies)
    {
        if (auto polygon1 = dynamic_cast<Polygon *>(body.get()))
        {
            for (auto const &otherBody : Bodies)
            {
                if (body.get() == otherBody.get())
                    continue; // Skip self-collision

                if (auto polygon2 = dynamic_cast<Polygon *>(otherBody.get()))
                {
                    MTV mtv = checkCollision(*polygon1, *polygon2);
                    if (mtv.isColliding)
                    {
                        polygon1->setColliding(true);
                        polygon2->setColliding(true);
                        manifolds.push_back(generateManifold(mtv));

                        printf("%ld \n", manifolds.size());
                    }
                }
            }
        }
    }
}
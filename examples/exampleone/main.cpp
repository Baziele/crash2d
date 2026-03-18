#include "../../include/world/world.h"
#include "../../include/bodies/circle.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/bodies/polygon.h"

int main()
{
    // Create a world with gravity
    World world(Vec2d(0, 9.81));

    // Create a circle body and add it to the world
    Circle circle(Vec2d(100, 100), 20);
    circle.setVelocity(Vec2d(3, 1)); // Set initial velocity
    circle.setAngularVelocity(5);    // Set initial angular velocity
    world.addBody(circle);

    Polygon pentagon(Vec2d(300, 100), 3, 100);
    pentagon.setMass(50.0f);
    pentagon.setVelocity(Vec2d(1, 3)); // Set initial velocity
    pentagon.setAngularVelocity(2);    // Set initial angular velocity
    pentagon.applyForce(Vec2d(5, -3)); // Apply a force to the pentagon
    world.addBody(pentagon);

    Polygon polygon1(Vec2d(500, 100), 4, 50);
    polygon1.setMass(50.0f);
    polygon1.setVelocity(Vec2d(-2, 4)); // Set initial velocity
    polygon1.setAngularVelocity(3);     // Set initial angular velocity
    world.addBody(polygon1);

    // Create a render window
    Render render(1000, 1000);

    // Run the simulation
    Runner(world, render);

    return 0;
}

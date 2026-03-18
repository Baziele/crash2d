#include "../../include/world/world.h"
#include "../../include/world/render.h"
#include <stdio.h>
#include <chrono>
#include <thread>

void Runner(World &world, Render &render)
{
    const float targetFPS = 60.0;
    const float timeStep = 1.0 / targetFPS;
    auto clock = std::chrono::high_resolution_clock::now();
    float accumulator = 0.0;

    while (render.isWindowOpen())
    {
        auto newTime = std::chrono::high_resolution_clock::now();
        // Calculate how long the previous frame actually took (Delta Time)
        std::chrono::duration<float> frameTime = newTime - clock;
        clock = newTime;

        accumulator += frameTime.count();
        while (accumulator >= timeStep)
        {
            world.update(timeStep); // Move physics forward by exactly 1/60th
            accumulator -= timeStep;
        }
        world.solveCollisions(); // Check for and resolve collisions
        render.renderWorld(world);
    }
}

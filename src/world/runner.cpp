#include "../../include/world/world.h"
#include "../../include/world/render.h"

#include <chrono>

void Runner(World &world, Render &render)
{
    constexpr float targetFPS = 60.0f;
    constexpr float timeStep = 1.0f / targetFPS;

    auto previousTime = std::chrono::high_resolution_clock::now();
    float accumulator = 0.0f;

    while (render.isWindowOpen())
    {
        auto now = std::chrono::high_resolution_clock::now();
        std::chrono::duration<float> frameTime = now - previousTime;
        previousTime = now;

        // Fixed-timestep integration: consume real elapsed time in
        // whole-step chunks so physics stays deterministic.
        accumulator += frameTime.count();
        while (accumulator >= timeStep)
        {
            world.update(timeStep);
            accumulator -= timeStep;
        }

        render.renderWorld(world);
    }
}

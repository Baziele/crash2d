#pragma once

#include "../../include/world/world.h"
#include "../../include/world/render.h"

// Drives the fixed-timestep simulation loop for a world + render pair.
// Blocks until the render window is closed.
void Runner(World &world, Render &render);

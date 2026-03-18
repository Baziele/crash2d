#pragma once
#include "../../include/world/world.h"
#include <memory>

class Render
{
private:
    struct RenderWindow;

    std::unique_ptr<RenderWindow> window;

public:
    Render(int width, int height);
    ~Render();

    void renderWorld(const World &world) const;

    bool isWindowOpen() const;
};
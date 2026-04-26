#pragma once
#include "../../include/world/world.h"
#include <memory>

class Render
{
private:
    struct RenderWindow;

    std::unique_ptr<RenderWindow> window;
    mutable int draggedBodyIndex = -1;
    mutable Vec2d dragLocalAnchor;
    mutable Vec2d dragTarget;

public:
    Render(int width, int height);
    ~Render();

    void renderWorld(const World &world) const;

    bool isWindowOpen() const;
};
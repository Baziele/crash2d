#pragma once
#include "../../include/utils/vec2d.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/solver/collisionDetection.h"
#include <vector>
#include <memory>

class World
{
public:
    Vec2d gravity;
    std::vector<Manifold> manifolds; // Store the manifolds for collision resolution
    // private:
    std::vector<std::unique_ptr<Body>> Bodies; // Using a vector to store circles
public:
    World(Vec2d gravity);
    void addBody(Circle &circle);
    void addBody(Polygon &polygon);
    void update(float timeStep);
    void solveCollisions();
};

// #include <SFML/Graphics.hpp>

// class Render
// {
// private:
//     sf::RenderWindow window;

// public:
//     Render(int width, int height);

//     void renderWorld(const World &world);
//     bool isWindowOpen() const;
// };

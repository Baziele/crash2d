#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"
#include <ctime>
#include <random>

const int WINDOW_WIDTH = 1000;
const int WINDOW_HEIGHT = 1000;

int main() {
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_int_distribution<> distrib(1, 100);
  // Create a world with gravity
  World world(Vec2d(0, 980));

  // Create rectangular walls around the window edges
  // Bottom wall
  // Polygon bottomWall(Vec2d(500, 1010),
  //                    std::vector<Vec2d>{Vec2d(-500, -10), Vec2d(500, -10),
  //                                       Vec2d(500, 10), Vec2d(-500, 10)},
  //                    {.isStatic = true});
  // bottomWall.setMass(1000000.0f); // Very high mass to make it static
  // world.addBody(bottomWall);

  // // Top wall
  // Polygon topWall(Vec2d(500, -10),
  //                 std::vector<Vec2d>{Vec2d(-500, -10), Vec2d(500, -10),
  //                                    Vec2d(500, 10), Vec2d(-500, 10)},
  //                 {.isStatic = true});
  // topWall.setMass(100000000.0f);
  // world.addBody(topWall);

  // // Left wall
  // Polygon leftWall(Vec2d(-10, 500),
  //                  std::vector<Vec2d>{Vec2d(-10, -500), Vec2d(10, -500),
  //                                     Vec2d(10, 500), Vec2d(-10, 500)},
  //                  {.isStatic = true});
  // leftWall.setMass(1000000.0f);
  // world.addBody(leftWall);

  // // Right wall
  // Polygon rightWall(Vec2d(1010, 500),
  //                   std::vector<Vec2d>{Vec2d(-10, -500), Vec2d(10, -500),
  //                                      Vec2d(10, 500), Vec2d(-10, 500)},
  //                   {.isStatic = true});
  // rightWall.setMass(1000000.0f);
  // world.addBody(rightWall);

  Polygon pentagon(Vec2d(300, 100), 5, 100, {.mass = 1.0f});
  pentagon.setMass(50.0f);
  pentagon.setVelocity(Vec2d(0.0, 0.0)); // Set initial velocity
  pentagon.setAngularVelocity(0.05);     // Set initial angular velocity
  // pentagon.applyForce(Vec2d(5, -3));     // Apply a force to the pentagon
  world.addBody(pentagon);

  Polygon polygon1(Vec2d(500, 100), 15, 150, {.mass = 1.0f});
  polygon1.setMass(50.0f);
  polygon1.setVelocity(Vec2d(0, 0)); // Set initial velocity
  polygon1.setAngularVelocity(0.05); // Set initial angular velocity
  world.addBody(polygon1);

  // Polygon square1(Vec2d(500, 1000 - 200), 4, 100, {.mass = 1.0f});
  // square1.rotate(45);
  // Polygon square2(Vec2d(500, 1000 - 400), 4, 80, {.mass = 1.0f});
  // square2.rotate(45);
  // Polygon square3(Vec2d(500, 1000 - 600), 4, 60, {.mass = 1.0f});
  // square3.rotate(45);

  // world.addBody(square1);
  // world.addBody(square2);
  // world.addBody(square3);

  //    Create 100 mini cubes with random velocities
  // for (int i = 0; i < 10; ++i)
  // {
  //     float randomX = distrib(gen);         // Random X between 50 and
  //     1050 float randomY = distrib(gen);         // Random Y between 50
  //     and 1050 float randomVelX = distrib(gen) / 10; // Random velocity X
  //     beween 1 and 1 float randomVelY = distrib(gen) / 10; // Random
  //     velocity Y beween 1 and 1

  //     Polygon cube(Vec2d(randomX, randomY), 4, 20, {.mass = 1.0f});
  //     cube.setVelocity(Vec2d(randomVelX, randomVelY));
  //     cube.rotate(45);
  //     world.addBody(cube);
  // }

  // Create a border of static circles to keep dynamic circles in-bounds.
  const float borderRadius = 12.0f;
  const float borderSpacing = borderRadius * 2.0f;

  for (float x = borderRadius; x <= WINDOW_WIDTH - borderRadius;
       x += borderSpacing) {
    Circle topBorderCircle(Vec2d(x, borderRadius), borderRadius,
                           {.isStatic = true});
    Circle bottomBorderCircle(Vec2d(x, WINDOW_HEIGHT - borderRadius),
                              borderRadius, {.isStatic = true});
    world.addBody(topBorderCircle);
    world.addBody(bottomBorderCircle);
  }

  for (float y = borderRadius + borderSpacing;
       y <= WINDOW_HEIGHT - borderRadius - borderSpacing; y += borderSpacing) {
    Circle leftBorderCircle(Vec2d(borderRadius, y), borderRadius,
                            {.isStatic = true});
    Circle rightBorderCircle(Vec2d(WINDOW_WIDTH - borderRadius, y),
                             borderRadius, {.isStatic = true});
    world.addBody(leftBorderCircle);
    world.addBody(rightBorderCircle);
  }

  // Create a circle body and add it to the world
  Circle circle(Vec2d(500, 500), 50, {.mass = 1.0f, .friction = 0.9});
  circle.setVelocity(Vec2d(0, 0));
  circle.setAngularVelocity(1);
  world.addBody(circle);

  Circle circle2(Vec2d(600, 500), 50,
                 {.mass = 1.0f, .friction = 0.9, .restitution = .5});
  circle2.setVelocity(Vec2d(0, 0));
  circle2.setAngularVelocity(1);
  world.addBody(circle2);

  // Create a render window
  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);

  // Run the simulation
  Runner(world, render);

  return 0;
}

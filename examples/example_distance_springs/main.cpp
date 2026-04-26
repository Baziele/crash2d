#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

namespace {
constexpr int kWindowWidth = 1000;
constexpr int kWindowHeight = 800;

void addWallBox(World &world) {
  Polygon floor(Vec2d(500, 810),
                {Vec2d(-500, -10), Vec2d(500, -10), Vec2d(500, 10),
                 Vec2d(-500, 10)},
                {.isStatic = true});
  world.addBody(floor);

  Polygon leftWall(Vec2d(-10, 400),
                   {Vec2d(-10, -400), Vec2d(10, -400), Vec2d(10, 400),
                    Vec2d(-10, 400)},
                   {.isStatic = true});
  world.addBody(leftWall);

  Polygon rightWall(Vec2d(1010, 400),
                    {Vec2d(-10, -400), Vec2d(10, -400), Vec2d(10, 400),
                     Vec2d(-10, 400)},
                    {.isStatic = true});
  world.addBody(rightWall);
}

Body *addPin(World &world, const Vec2d &position) {
  Circle pin(position, 7, {.isStatic = true, .isCollidable = false});
  return world.addBody(pin);
}
} // namespace

int main() {
  World world(Vec2d(0, 980));
  addWallBox(world);

  Body *leftPin = addPin(world, Vec2d(260, 110));
  Body *middlePin = addPin(world, Vec2d(500, 80));
  Body *rightPin = addPin(world, Vec2d(740, 110));

  Circle leftBob(Vec2d(260, 310), 34, {.mass = 3.0f, .friction = 0.7f});
  leftBob.setVelocity(Vec2d(2.5f, 0.0f));
  Body *leftBody = world.addBody(leftBob);

  Circle middleBob(Vec2d(500, 330), 42, {.mass = 5.0f, .friction = 0.7f});
  middleBob.setVelocity(Vec2d(-3.0f, 0.0f));
  Body *middleBody = world.addBody(middleBob);

  Polygon rightBob(Vec2d(740, 320), 5, 46, {.mass = 4.0f, .friction = 0.6f});
  rightBob.setAngularVelocityDeg(1.5f);
  Body *rightBody = world.addBody(rightBob);

  world.addDistanceConstraint(leftPin, leftBody, Vec2d(260, 110),
                              Vec2d(260, 310), 200.0f, 0.25f, false, true);
  world.addDistanceConstraint(middlePin, middleBody, Vec2d(500, 80),
                              Vec2d(500, 330), 250.0f, 0.6f, false, true);
  world.addDistanceConstraint(rightPin, rightBody, Vec2d(740, 110),
                              Vec2d(740, 320), 210.0f, 1.0f, false, true);

  world.addDistanceConstraint(leftBody, middleBody, Vec2d(294, 310),
                              Vec2d(458, 330), 165.0f, 0.35f, true, true);
  world.addDistanceConstraint(middleBody, rightBody, Vec2d(542, 330),
                              Vec2d(694, 320), 155.0f, 0.8f, true, true);

  Render render(kWindowWidth, kWindowHeight);
  Runner(world, render);
  return 0;
}

#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1000;
const int WINDOW_HEIGHT = 900;

Polygon makeBox(Vec2d center, float halfWidth, float halfHeight,
                const Properties &properties) {
  return Polygon(center,
                 std::vector<Vec2d>{Vec2d(-halfWidth, -halfHeight),
                                    Vec2d(halfWidth, -halfHeight),
                                    Vec2d(halfWidth, halfHeight),
                                    Vec2d(-halfWidth, halfHeight)},
                 properties);
}

int main() {
  World world(Vec2d(0, 980));

  Properties wallProps;
  wallProps.isStatic = true;
  wallProps.friction = 0.25f;
  wallProps.restitution = 0.7f;

  Polygon floor = makeBox(Vec2d(500, 890), 500, 12, wallProps);
  Polygon leftWall = makeBox(Vec2d(-10, 450), 12, 450, wallProps);
  Polygon rightWall = makeBox(Vec2d(1010, 450), 12, 450, wallProps);
  world.addBody(floor);
  world.addBody(leftWall);
  world.addBody(rightWall);

  Properties pegProps;
  pegProps.isStatic = true;
  pegProps.friction = 0.05f;
  pegProps.restitution = 0.95f;

  for (int row = 0; row < 9; ++row) {
    int count = (row % 2 == 0) ? 8 : 7;
    float startX = (row % 2 == 0) ? 185.0f : 235.0f;
    float y = 180.0f + row * 65.0f;
    for (int col = 0; col < count; ++col) {
      Circle peg(Vec2d(startX + col * 90.0f, y), 13.0f, pegProps);
      world.addBody(peg);
    }
  }

  Properties ballProps;
  ballProps.mass = 1.0f;
  ballProps.friction = 0.02f;
  ballProps.restitution = 0.85f;

  for (int i = 0; i < 16; ++i) {
    int stackRow = i / 4;
    float stackOffset = static_cast<float>(stackRow) * 38.0f;
    Circle ball(Vec2d(380.0f + (i % 4) * 50.0f, 40.0f - stackOffset), 16.0f,
                ballProps);
    ball.setVelocity(Vec2d((i % 2 == 0) ? 1.5f : -1.5f, 0.0f));
    world.addBody(ball);
  }

  for (int i = 0; i < 7; ++i) {
    Polygon divider = makeBox(Vec2d(230.0f + i * 90.0f, 820.0f), 5, 70,
                              wallProps);
    world.addBody(divider);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

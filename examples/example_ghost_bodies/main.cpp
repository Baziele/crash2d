#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1000;
const int WINDOW_HEIGHT = 800;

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
  World world(Vec2d(0, 700));

  Properties wallProps;
  wallProps.isStatic = true;
  wallProps.friction = 0.35f;
  wallProps.restitution = 0.6f;

  Polygon floor = makeBox(Vec2d(500, 790), 500, 10, wallProps);
  Polygon leftWall = makeBox(Vec2d(10, 400), 10, 400, wallProps);
  Polygon rightWall = makeBox(Vec2d(990, 400), 10, 400, wallProps);
  world.addBody(floor);
  world.addBody(leftWall);
  world.addBody(rightWall);

  Properties ghostProps;
  ghostProps.isStatic = true;
  ghostProps.isCollidable = false;

  for (int i = 0; i < 7; ++i) {
    Polygon ghostBar = makeBox(Vec2d(210.0f + i * 95.0f, 230.0f), 45, 8,
                               ghostProps);
    ghostBar.setOrientationDeg((i % 2 == 0) ? 35.0f : -35.0f);
    world.addBody(ghostBar);
  }

  for (int i = 0; i < 10; ++i) {
    Circle ghostBubble(Vec2d(120.0f + i * 85.0f, 470.0f), 26.0f, ghostProps);
    world.addBody(ghostBubble);
  }

  Properties solidProps;
  solidProps.mass = 1.0f;
  solidProps.friction = 0.2f;
  solidProps.restitution = 0.55f;

  for (int i = 0; i < 14; ++i) {
    int stackRow = i / 7;
    float stackOffset = static_cast<float>(stackRow) * 45.0f;
    Circle ball(Vec2d(230.0f + (i % 7) * 80.0f, 30.0f - stackOffset), 18.0f,
                solidProps);
    ball.setVelocity(Vec2d((i % 2 == 0) ? 2.0f : -2.0f, 0.0f));
    world.addBody(ball);
  }

  std::vector<Vec2d> diamondVerts = {Vec2d(0, -26), Vec2d(26, 0),
                                     Vec2d(0, 26), Vec2d(-26, 0)};
  for (int i = 0; i < 5; ++i) {
    Polygon diamond(Vec2d(340.0f + i * 80.0f, 130.0f), diamondVerts,
                    solidProps);
    diamond.setAngularVelocityDeg((i % 2 == 0) ? 1.5f : -1.5f);
    world.addBody(diamond);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

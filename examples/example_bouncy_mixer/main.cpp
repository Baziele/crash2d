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
  World world(Vec2d(0, 0));

  Properties wallProps;
  wallProps.isStatic = true;
  wallProps.friction = 0.05f;
  wallProps.restitution = 1.0f;

  Polygon topWall = makeBox(Vec2d(500, 10), 500, 10, wallProps);
  Polygon bottomWall = makeBox(Vec2d(500, 790), 500, 10, wallProps);
  Polygon leftWall = makeBox(Vec2d(10, 400), 10, 400, wallProps);
  Polygon rightWall = makeBox(Vec2d(990, 400), 10, 400, wallProps);
  world.addBody(topWall);
  world.addBody(bottomWall);
  world.addBody(leftWall);
  world.addBody(rightWall);

  Polygon rampA = makeBox(Vec2d(330, 390), 170, 12, wallProps);
  rampA.setOrientationDeg(25.0f);
  Polygon rampB = makeBox(Vec2d(670, 390), 170, 12, wallProps);
  rampB.setOrientationDeg(-25.0f);
  world.addBody(rampA);
  world.addBody(rampB);

  Properties fastProps;
  fastProps.mass = 1.0f;
  fastProps.friction = 0.0f;
  fastProps.restitution = 0.98f;
  for (int i = 0; i < 12; ++i) {
    Circle ball(Vec2d(160.0f + i * 65.0f, 160.0f + (i % 3) * 65.0f),
                20.0f, fastProps);
    ball.setVelocity(Vec2d((i % 2 == 0) ? 7.0f : -6.0f,
                           (i % 3 == 0) ? 4.0f : -5.0f));
    world.addBody(ball);
  }

  std::vector<Vec2d> triangleVerts = {Vec2d(0, -35), Vec2d(35, 30),
                                      Vec2d(-35, 30)};
  for (int i = 0; i < 6; ++i) {
    Polygon triangle(Vec2d(250.0f + i * 95.0f, 610.0f), triangleVerts,
                     fastProps);
    triangle.setVelocity(Vec2d((i % 2 == 0) ? -4.0f : 5.0f,
                               (i % 2 == 0) ? -3.0f : 2.5f));
    triangle.setAngularVelocityDeg((i % 2 == 0) ? 2.5f : -2.0f);
    world.addBody(triangle);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

const int WINDOW_WIDTH = 1000;
const int WINDOW_HEIGHT = 800;

int main() {
  // Create a world with downward gravity
  World world(Vec2d(0, 980));

  // Static ground
  Polygon ground(Vec2d(500, 790),
                 std::vector<Vec2d>{Vec2d(-500, -10), Vec2d(500, -10),
                                    Vec2d(500, 10), Vec2d(-500, 10)},
                 {.isStatic = true});
  world.addBody(ground);

  // Side walls
  Polygon leftWall(Vec2d(-10, 400),
                   std::vector<Vec2d>{Vec2d(-10, -400), Vec2d(10, -400),
                                      Vec2d(10, 400), Vec2d(-10, 400)},
                   {.isStatic = true});
  world.addBody(leftWall);

  Polygon rightWall(Vec2d(1010, 400),
                    std::vector<Vec2d>{Vec2d(-10, -400), Vec2d(10, -400),
                                       Vec2d(10, 400), Vec2d(-10, 400)},
                    {.isStatic = true});
  world.addBody(rightWall);

  // --- Pyramid stack -----------------------------------------------------

  std::vector<Vec2d> boxVerts = {Vec2d(-22, -22), Vec2d(22, -22), Vec2d(22, 22),
                                 Vec2d(-22, 22)};
  int rows = 6;
  float startX = 500;
  float startY =
      768; // sits flush on ground (ground top is 780, box half-height 22)
  float spacing = 44;

  for (int r = 0; r < rows; ++r) {
    int count = rows - r;
    float rowY = startY - r * spacing;
    float rowWidth = (count - 1) * spacing;
    for (int c = 0; c < count; ++c) {
      float x = startX - rowWidth / 2 + c * spacing;
      Polygon box(Vec2d(x, rowY), boxVerts, {.mass = 1.0f, .friction = 0.5f});
      world.addBody(box);
    }
  }

  // Heavy block dropped from above to stress the stack
  std::vector<Vec2d> heavyVerts = {Vec2d(-30, -30), Vec2d(30, -30),
                                   Vec2d(30, 30), Vec2d(-30, 30)};
  Polygon heavyBlock(Vec2d(500, 200), heavyVerts, {.mass = 10.0f});
  world.addBody(heavyBlock);

  // Launch the simulation
  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);

  return 0;
}

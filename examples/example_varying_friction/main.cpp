#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 800;

const float SCALE = 20.0f;
const float CX = 600.0f;
const float GROUND_TOP = 750.0f;

inline float px(float m) { return m * SCALE; }
inline float toX(float xp) { return CX + px(xp); }
inline float toY(float yp) { return GROUND_TOP - px(yp); }
inline float bodyY(float yp, float minLocalY) {
  return GROUND_TOP - px(yp) + 2.0f * px(minLocalY);
}

int main() {
  World world(Vec2d(0, 980));

  // Ground
  Polygon groundPoly(Vec2d(CX, GROUND_TOP + px(0.5f)),
                     std::vector<Vec2d>{Vec2d(px(-30.0f), px(-0.5f)),
                                        Vec2d(px(30.0f), px(-0.5f)),
                                        Vec2d(px(30.0f), px(0.5f)),
                                        Vec2d(px(-30.0f), px(0.5f))},
                     {.isStatic = true});
  world.addBody(groundPoly);

  // Ramp 1: (-4, 22), angle -0.25, Box(13, 0.25)
  {
    Polygon ramp(Vec2d(toX(-4.0f), bodyY(22.0f, -0.25f)),
                 std::vector<Vec2d>{Vec2d(px(-13.0f), px(-0.25f)),
                                    Vec2d(px(13.0f), px(-0.25f)),
                                    Vec2d(px(13.0f), px(0.25f)),
                                    Vec2d(px(-13.0f), px(0.25f))},
                 {.isStatic = true});
    ramp.setOrientationRad(0.25f);
    world.addBody(ramp);
  }

  // Barrier 1: (10.5, 19), Box(0.25, 1)
  {
    Polygon b(Vec2d(toX(10.5f), bodyY(19.0f, -1.0f)),
              std::vector<Vec2d>{
                  Vec2d(px(-0.25f), px(-1.0f)), Vec2d(px(0.25f), px(-1.0f)),
                  Vec2d(px(0.25f), px(1.0f)), Vec2d(px(-0.25f), px(1.0f))},
              {.isStatic = true});
    world.addBody(b);
  }

  // Ramp 2: (4, 14), angle 0.25, Box(13, 0.25)
  {
    Polygon ramp(Vec2d(toX(4.0f), bodyY(14.0f, -0.25f)),
                 std::vector<Vec2d>{Vec2d(px(-13.0f), px(-0.25f)),
                                    Vec2d(px(13.0f), px(-0.25f)),
                                    Vec2d(px(13.0f), px(0.25f)),
                                    Vec2d(px(-13.0f), px(0.25f))},
                 {.isStatic = true});
    ramp.setOrientationRad(-0.25f);
    world.addBody(ramp);
  }

  // Barrier 2: (-10.5, 11), Box(0.25, 1)
  {
    Polygon b(Vec2d(toX(-10.5f), bodyY(11.0f, -1.0f)),
              std::vector<Vec2d>{
                  Vec2d(px(-0.25f), px(-1.0f)), Vec2d(px(0.25f), px(-1.0f)),
                  Vec2d(px(0.25f), px(1.0f)), Vec2d(px(-0.25f), px(1.0f))},
              {.isStatic = true});
    world.addBody(b);
  }

  // Ramp 3: (-4, 6), angle -0.25, Box(13, 0.25)
  {
    Polygon ramp(Vec2d(toX(-4.0f), bodyY(6.0f, -0.25f)),
                 std::vector<Vec2d>{Vec2d(px(-13.0f), px(-0.25f)),
                                    Vec2d(px(13.0f), px(-0.25f)),
                                    Vec2d(px(13.0f), px(0.25f)),
                                    Vec2d(px(-13.0f), px(0.25f))},
                 {.isStatic = true});
    ramp.setOrientationRad(0.25f);
    world.addBody(ramp);
  }

  // 5 boxes at (-15 + 4i, 28), Box(0.5, 0.5), density 25
  float friction[] = {0.75f, 0.5f, 0.35f, 0.1f, 0.0f};
  for (int i = 0; i < 5; ++i) {
    Polygon box(Vec2d(toX(-15.0f + 4.0f * i), bodyY(28.0f, -0.5f)),
                std::vector<Vec2d>{
                    Vec2d(px(-0.5f), px(-0.5f)), Vec2d(px(0.5f), px(-0.5f)),
                    Vec2d(px(0.5f), px(0.5f)), Vec2d(px(-0.5f), px(0.5f))},
                {.mass = 25.0f, .friction = friction[i], .restitution = 0.1f});
    world.addBody(box);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

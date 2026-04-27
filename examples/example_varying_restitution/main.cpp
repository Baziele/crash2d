#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1000;
const int WINDOW_HEIGHT = 800;

const float SCALE = 20.0f;
const float CX = 500.0f;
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
  Polygon groundPoly(
      Vec2d(CX, GROUND_TOP + px(0.5f)),
      std::vector<Vec2d>{Vec2d(px(-25.0f), px(-0.5f)), Vec2d(px(25.0f), px(-0.5f)),
                         Vec2d(px(25.0f), px(0.5f)), Vec2d(px(-25.0f), px(0.5f))},
      {.isStatic = true});
  world.addBody(groundPoly);

  // 7 circles with varying restitution
  float restitution[] = {0.0f, 0.1f, 0.3f, 0.5f, 0.75f, 0.9f, 1.0f};
  for (int i = 0; i < 7; ++i) {
    float x = toX(-10.0f + 3.0f * i);
    float y = bodyY(20.0f, -1.0f);
    Circle ball(Vec2d(x, y), px(1.0f),
                {.mass = 1.0f, .restitution = restitution[i]});
    world.addBody(ball);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

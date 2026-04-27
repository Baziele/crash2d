#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <cmath>
#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 800;

// Scale: 1 Planck meter = 30 pixels. Keeping all authored coordinates in the
// same units preserves the arrangement while making the mechanism large enough
// for the solver to handle robustly.
const float SCALE = 30.0f;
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

  // --- Ground (thin static box) ----------------------------------------
  Polygon groundPoly(Vec2d(CX, GROUND_TOP + px(0.5f)),
                     std::vector<Vec2d>{Vec2d(px(-30.0f), px(-0.5f)),
                                        Vec2d(px(30.0f), px(-0.5f)),
                                        Vec2d(px(30.0f), px(0.5f)),
                                        Vec2d(px(-30.0f), px(0.5f))},
                     {.isStatic = true});
  Body *ground = world.addBody(groundPoly);

  // --- Static platform at (-1.5, 10), Box(6, 0.4) ----------------------
  {
    Polygon plat(Vec2d(toX(-1.5f), bodyY(10.0f, -0.4f)),
                 std::vector<Vec2d>{
                     Vec2d(px(-6.0f), px(-0.4f)), Vec2d(px(6.0f), px(-0.4f)),
                     Vec2d(px(6.0f), px(0.4f)), Vec2d(px(-6.0f), px(0.4f))},
                 {.isStatic = true});
    world.addBody(plat);
  }

  // --- 10 columns at (-6+i, 11.25), Box(0.25, 1) -----------------------
  for (int i = 0; i < 10; ++i) {
    Polygon col(Vec2d(toX(-6.0f + i), bodyY(11.25f, -1.0f)),
                std::vector<Vec2d>{
                    Vec2d(px(-0.25f), px(-1.0f)),
                    Vec2d(px(0.25f), px(-1.0f)),
                    Vec2d(px(0.25f), px(1.0f)),
                    Vec2d(px(-0.25f), px(1.0f))},
                {.mass = 20.0f, .friction = 0.1f});
    world.addBody(col);
  }

  // --- Angled ramp at (1, 6), Box(7, 0.4), angle 0.3 rad ---------------
  {
    Polygon ramp(Vec2d(toX(1.0f), bodyY(6.0f, -0.4f)),
                 std::vector<Vec2d>{
                     Vec2d(px(-7.0f), px(-0.4f)), Vec2d(px(7.0f), px(-0.4f)),
                     Vec2d(px(7.0f), px(0.4f)), Vec2d(px(-7.0f), px(0.4f))},
                 {.isStatic = true});
    ramp.setOrientationRad(-0.3f);
    world.addBody(ramp);
  }

  // --- Static wall at (-7, 4), Box(0.4, 1.5) ---------------------------
  Polygon b2Poly(Vec2d(toX(-7.0f), bodyY(4.0f, -1.5f)),
                 std::vector<Vec2d>{
                     Vec2d(px(-0.4f), px(-1.5f)), Vec2d(px(0.4f), px(-1.5f)),
                     Vec2d(px(0.4f), px(1.5f)), Vec2d(px(-0.4f), px(1.5f))},
                 {.isStatic = true});
  Body *b2 = world.addBody(b2Poly);

  // --- Seesaw b3 at (-0.9, 1), Box(6, 0.3), angle -0.15 -----------------
  Polygon b3Poly(Vec2d(toX(-0.9f), bodyY(1.0f, -0.3f)),
                 std::vector<Vec2d>{Vec2d(px(-6.0f), px(-0.3f)),
                                    Vec2d(px(6.0f), px(-0.3f)),
                                    Vec2d(px(6.0f), px(0.3f)),
                                    Vec2d(px(-6.0f), px(0.3f))},
                 {.mass = 10.0f});
  Body *b3 = world.addBody(b3Poly);
  b3->setOrientationRad(0.15f);

  // Revolute joint ground-b3 at (-2, 1)
  world.addRevoluteConstraint(ground, b3, Vec2d(toX(-2.0f), toY(1.0f)), true,
                              true);

  // --- Small box b4 at (-10, 15), Box(0.45, 0.45), density 10 -----------
  Polygon b4Poly(Vec2d(toX(-10.0f), bodyY(15.0f, -0.45f)),
                 std::vector<Vec2d>{Vec2d(px(-0.45f), px(-0.45f)),
                                    Vec2d(px(0.45f), px(-0.45f)),
                                    Vec2d(px(0.45f), px(0.45f)),
                                    Vec2d(px(-0.45f), px(0.45f))},
                 {.mass = 10.0f});
  Body *b4 = world.addBody(b4Poly);

  // Revolute b2-b4 at (-7, 15)
  world.addRevoluteConstraint(b2, b4, Vec2d(toX(-7.0f), toY(15.0f)), true,
                              true);

  // --- b5 compound approximated as single box (1, 1), density 10 --------
  Polygon b5Poly(Vec2d(toX(6.5f), bodyY(3.0f, -1.0f)),
                 std::vector<Vec2d>{
                     Vec2d(px(-1.0f), px(-1.0f)), Vec2d(px(1.0f), px(-1.0f)),
                     Vec2d(px(1.0f), px(1.0f)), Vec2d(px(-1.0f), px(1.0f))},
                 {.mass = 10.0f, .friction = 0.1f});
  Body *b5 = world.addBody(b5Poly);

  // Revolute ground-b5 at (6, 2)
  world.addRevoluteConstraint(ground, b5, Vec2d(toX(6.0f), toY(2.0f)), true,
                              true);

  // --- Box b6 at (6.5, 4.1), Box(1, 0.3), density 30 --------------------
  Polygon b6Poly(Vec2d(toX(6.5f), bodyY(4.1f, -0.3f)),
                 std::vector<Vec2d>{
                     Vec2d(px(-1.0f), px(-0.3f)), Vec2d(px(1.0f), px(-0.3f)),
                     Vec2d(px(1.0f), px(0.3f)), Vec2d(px(-1.0f), px(0.3f))},
                 {.mass = 30.0f});
  Body *b6 = world.addBody(b6Poly);

  // Revolute b5-b6 at (7.5, 4)
  world.addRevoluteConstraint(b5, b6, Vec2d(toX(7.5f), toY(4.0f)), true, true);

  // --- Vertical box b7 at (7.4, 1), Box(0.3, 1), density 10 -------------
  Polygon b7Poly(Vec2d(toX(7.4f), bodyY(1.0f, -1.0f)),
                 std::vector<Vec2d>{
                     Vec2d(px(-0.3f), px(-1.0f)), Vec2d(px(0.3f), px(-1.0f)),
                     Vec2d(px(0.3f), px(1.0f)), Vec2d(px(-0.3f), px(1.0f))},
                 {.mass = 10.0f});
  Body *b7 = world.addBody(b7Poly);

  // Distance joint b3-b7
  world.addDistanceConstraint(b3, b7, Vec2d(toX(5.033f), toY(0.104f)),
                              Vec2d(toX(7.4f), toY(0.0f)), px(2.37f), 1.0f,
                              true, true);

  // --- 4 small circles at (5.9+0.4i, 2.4), radius 0.35 ------------------
  for (int i = 0; i < 4; ++i) {
    Circle ball(Vec2d(toX(5.9f + 0.4f * i), bodyY(2.4f, -0.35f)), px(0.35f),
                {.mass = 10.0f, .friction = 0.3f, .restitution = 0.4f});
    world.addBody(ball);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

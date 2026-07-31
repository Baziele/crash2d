#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/bodies/shape.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <cmath>
#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 800;

// 1 Planck meter = 30 pixels. Planck's y axis points up and angles are
// counter-clockwise; crash2d's y axis points down, so planck coordinates are
// flipped on y and planck angles are negated when applied here.
const float SCALE = 30.0f;
const float CX = 600.0f;
const float GROUND_TOP = 750.0f;

inline float px(float m) { return m * SCALE; }
inline float toX(float xp) { return CX + px(xp); }
inline float toY(float yp) { return GROUND_TOP - px(yp); }

// Box centred at the body origin, half-extents in px.
PolygonShape makeBoxShape(float halfW, float halfH) {
  return PolygonShape{std::vector<Vec2d>{Vec2d(-halfW, -halfH),
                                         Vec2d(halfW, -halfH),
                                         Vec2d(halfW, halfH),
                                         Vec2d(-halfW, halfH)}};
}

// Box centred at a body-local offset (crash2d frame), half-extents in px.
PolygonShape makeBoxShapeAt(float halfW, float halfH, Vec2d localCenter) {
  return PolygonShape{std::vector<Vec2d>{
      localCenter + Vec2d(-halfW, -halfH), localCenter + Vec2d(halfW, -halfH),
      localCenter + Vec2d(halfW, halfH), localCenter + Vec2d(-halfW, halfH)}};
}

Polygon makeBox(Vec2d center, float halfW, float halfH,
                const Properties &props) {
  return Polygon(center, makeBoxShape(halfW, halfH).vertices, props);
}

int main() {
  // Planck gravity (0, -10) m/s^2 -> crash2d (0, +980) px/s^2.
  World world(Vec2d(0, 980));

  Properties staticProps;
  staticProps.isStatic = true;

  // --- b1: ground edge from (-40, 0) to (40, 0) -----------------------
  // Crash2d has no edge shape, so use a thin static box whose top sits at y=0.
  Polygon b1Poly = makeBox(Vec2d(toX(0.0f), toY(-0.25f)), px(40.0f),
                           px(0.25f), staticProps);
  Body *b1 = world.addBody(b1Poly);

  // --- platform at (-1.5, 10), Box(6, 0.25) ---------------------------
  Polygon platform = makeBox(Vec2d(toX(-1.5f), toY(10.0f)), px(6.0f),
                             px(0.25f), staticProps);
  world.addBody(platform);

  // --- 10 domino columns at (-6 + i, 11.25), Box(0.1, 1) --------------
  // density 20, friction 0.1.
  for (int i = 0; i < 10; ++i) {
    Polygon col = makeBox(Vec2d(toX(-6.0f + i), toY(11.25f)), px(0.1f),
                          px(1.0f), {.mass = 20.0f, .friction = 0.1f});
    world.addBody(col);
  }

  // --- ramp at (1, 6), Box(7, 0.25) tilted +0.3 rad (planck CCW) ------
  Polygon ramp = makeBox(Vec2d(toX(1.0f), toY(6.0f)), px(7.0f), px(0.25f),
                         staticProps);
  ramp.setOrientationRad(-0.3f);
  world.addBody(ramp);

  // --- b2: static wall at (-7, 4), Box(0.25, 1.5) ---------------------
  Polygon b2Poly = makeBox(Vec2d(toX(-7.0f), toY(4.0f)), px(0.25f), px(1.5f),
                           staticProps);
  Body *b2 = world.addBody(b2Poly);

  // --- b3: seesaw plank at (-0.9, 1), Box(6, 0.125), angle -0.15 -------
  Polygon b3Poly = makeBox(Vec2d(toX(-0.9f), toY(1.0f)), px(6.0f), px(0.125f),
                           {.mass = 10.0f});
  Body *b3 = world.addBody(b3Poly);
  b3->setOrientationRad(0.15f);

  // Revolute joint b1-b3 at (-2, 1); collideConnected = true.
  world.addRevoluteConstraint(b1, b3, Vec2d(toX(-2.0f), toY(1.0f)), true, true);

  // --- b4: small box at (-10, 15), Box(0.25, 0.25), density 10 --------
  Polygon b4Poly = makeBox(Vec2d(toX(-10.0f), toY(15.0f)), px(0.25f),
                           px(0.25f), {.mass = 10.0f});
  Body *b4 = world.addBody(b4Poly);

  // Revolute joint b2-b4 at (-7, 15) -- pendulum hanging from b2.
  world.addRevoluteConstraint(b2, b4, Vec2d(toX(-7.0f), toY(15.0f)), true, true);

  // --- b5: compound "cup" at (6.5, 3) ---------------------------------
  // planck local centers (y-up): (0, -0.9), (-0.9, 0), (0.9, 0).
  // crash2d local centers flip y: (0, +0.9), (-0.9, 0), (0.9, 0) [in px].
  // density 10, friction 0.1.
  Body b5;
  b5.addShape(makeBoxShapeAt(px(1.0f), px(0.1f), Vec2d(0.0f, px(0.9f))));
  b5.addShape(makeBoxShapeAt(px(0.1f), px(1.0f), Vec2d(px(-0.9f), 0.0f)));
  b5.addShape(makeBoxShapeAt(px(0.1f), px(1.0f), Vec2d(px(0.9f), 0.0f)));
  b5.center = Vec2d(toX(6.5f), toY(3.0f));
  b5.setProperties({.mass = 10.0f, .friction = 0.1f});
  b5.finalize();
  Body *b5Body = world.addBody(b5);

  // Revolute joint b1-b5 at (6, 2).
  world.addRevoluteConstraint(b1, b5Body, Vec2d(toX(6.0f), toY(2.0f)), true,
                              true);

  // --- b6: heavy lid at (6.5, 4.1), Box(1, 0.1), density 30 -----------
  Polygon b6Poly = makeBox(Vec2d(toX(6.5f), toY(4.1f)), px(1.0f), px(0.1f),
                           {.mass = 30.0f});
  Body *b6 = world.addBody(b6Poly);

  // Revolute joint b5-b6 at (7.5, 4).
  world.addRevoluteConstraint(b5Body, b6, Vec2d(toX(7.5f), toY(4.0f)), true,
                              true);

  // Distance joint b3-b5 (seesaw to bucket).
  // Planck: localAnchorA on b3 = (6, 0) — right tip of the seesaw.
  // The rope attaches to the bottom of the bucket's right wall at
  // world (7.4, 2), holding the inverted-pendulum bucket upright until
  // the seesaw tips and pulls it.
  {
    const float a3 = -0.15f;
    const float ax = -0.9f + 6.0f * std::cos(a3);
    const float ay = 1.0f + 6.0f * std::sin(a3);
    const float bx = 7.4f;
    const float by = 2.0f;
    const float dist =
        std::sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay));
    world.addDistanceConstraint(b3, b5Body, Vec2d(toX(ax), toY(ay)),
                                Vec2d(toX(bx), toY(by)), px(dist), 1.0f, false,
                                true);
  }

  // --- 4 small circles at (5.9 + 0.4*i, 2.4), radius 0.2, density 10 --
  for (int i = 0; i < 4; ++i) {
    Circle ball(Vec2d(toX(5.9f + 0.4f * i), toY(2.4f)), px(0.2f),
                {.mass = 10.0f});
    world.addBody(ball);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

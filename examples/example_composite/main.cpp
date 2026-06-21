#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/bodies/shape.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 800;

// Scale: 1 meter = 30 pixels (same convention as example_dominos).
const float SCALE = 30.0f;
const float CX = 600.0f;
const float GROUND_TOP = 750.0f;

inline float px(float m) { return m * SCALE; }
inline float toX(float xp) { return CX + px(xp); }
inline float toY(float yp) { return GROUND_TOP - px(yp); }

PolygonShape makeBoxShape(float halfW, float halfH) {
  return PolygonShape{std::vector<Vec2d>{Vec2d(-halfW, -halfH),
                                          Vec2d(halfW, -halfH),
                                          Vec2d(halfW, halfH),
                                          Vec2d(-halfW, halfH)}};
}

Polygon makeBox(Vec2d center, float halfW, float halfH,
                const Properties &props) {
  return Polygon(center, makeBoxShape(halfW, halfH).vertices, props);
}

int main() {
  World world(Vec2d(0, 980));

  // --- Ground -----------------------------------------------------------
  Polygon ground = makeBox(Vec2d(CX, GROUND_TOP + px(0.5f)), px(30.0f),
                           px(0.5f), {.isStatic = true});
  Body *groundBody = world.addBody(ground);

  // --- Static ramp (angled polygon) -------------------------------------
  Polygon ramp = makeBox(Vec2d(toX(-8.0f), toY(4.0f)), px(6.0f), px(0.3f),
                         {.isStatic = true});
  ramp.setOrientationRad(-0.35f);
  world.addBody(ramp);

  // --- L-shaped composite (hinged to ground) ----------------------------
  //  Vertical bar: 0.3m x 3.0m, centered at the origin.
  //  Horizontal bar: 1.5m x 0.3m, welded to the top of the vertical.
  //  finalize() will re-centre the shapes so the body origin is the COM;
  //  body.center is adjusted to keep the visual position unchanged.
  Body lShape;
  lShape.addShape(makeBoxShape(px(0.15f), px(1.5f)));
  lShape.addShape(PolygonShape{std::vector<Vec2d>{
      Vec2d(px(0.15f), px(1.35f)), Vec2d(px(1.65f), px(1.35f)),
      Vec2d(px(1.65f), px(1.65f)), Vec2d(px(0.15f), px(1.65f))}});
  lShape.center = Vec2d(toX(-12.0f), toY(1.5f));
  lShape.oldCenter = lShape.center;
  lShape.setProperties({.mass = 15.0f, .friction = 0.4f});
  lShape.finalize();
  Body *lBody = world.addBody(lShape);

  // Hinge the L-shape to the ground at its visual base.
  world.addRevoluteConstraint(groundBody, lBody, Vec2d(toX(-12.0f), toY(0.0f)),
                              true, true);

  // --- Capsule (rect + two circle end caps) -----------------------------
  //  A true capsule shape: the two circles smoothly cap the rectangle.
  //  No self-collision between the three shapes (same body, i<j body loop
  //  skips same-body pairs).
  Body capsule;
  capsule.addShape(makeBoxShape(px(1.0f), px(0.3f)));
  capsule.addShape(CircleShape{px(0.3f), Vec2d(-px(1.0f), 0.0f)});
  capsule.addShape(CircleShape{px(0.3f), Vec2d(px(1.0f), 0.0f)});
  capsule.center = Vec2d(toX(-6.0f), toY(10.0f));
  capsule.oldCenter = capsule.center;
  capsule.setProperties({.mass = 12.0f, .friction = 0.3f,
                         .restitution = 0.2f});
  capsule.finalize();
  world.addBody(capsule);

  // --- Second capsule, dropped from higher up, slightly rotated ----------
  Body capsule2;
  capsule2.addShape(makeBoxShape(px(0.8f), px(0.25f)));
  capsule2.addShape(CircleShape{px(0.25f), Vec2d(-px(0.8f), 0.0f)});
  capsule2.addShape(CircleShape{px(0.25f), Vec2d(px(0.8f), 0.0f)});
  capsule2.center = Vec2d(toX(3.0f), toY(14.0f));
  capsule2.oldCenter = capsule2.center;
  capsule2.setProperties({.mass = 8.0f, .friction = 0.2f,
                          .restitution = 0.4f});
  capsule2.finalize();
  Body *capsule2Body = world.addBody(capsule2);
  capsule2Body->setOrientationRad(0.6f);

  // --- Some regular single-shape bodies for interaction ------------------
  for (int i = 0; i < 5; ++i) {
    Circle ball(Vec2d(toX(-2.0f + 2.0f * i), toY(18.0f)), px(0.4f),
                {.mass = 5.0f, .friction = 0.3f, .restitution = 0.5f});
    world.addBody(ball);
  }

  // A couple of regular boxes
  for (int i = 0; i < 3; ++i) {
    Polygon box = makeBox(Vec2d(toX(6.0f + 2.0f * i), toY(12.0f)),
                          px(0.5f), px(0.5f),
                          {.mass = 4.0f, .friction = 0.4f});
    world.addBody(box);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

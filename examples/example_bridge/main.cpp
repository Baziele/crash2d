#include "../../include/bodies/circle.h"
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

Polygon makeBox(Vec2d center, float halfWidth, float halfHeight,
                const Properties &props) {
  return Polygon(center,
                 std::vector<Vec2d>{Vec2d(-halfWidth, -halfHeight),
                                    Vec2d(halfWidth, -halfHeight),
                                    Vec2d(halfWidth, halfHeight),
                                    Vec2d(-halfWidth, halfHeight)},
                 props);
}

int main() {
  // Planck gravity -4 -> crash2d ~392
  World world(Vec2d(0, 392));

  // Ground
  Polygon ground = makeBox(Vec2d(CX, GROUND_TOP + px(0.5f)), px(30.0f),
                           px(0.5f), {.isStatic = true});
  world.addBody(ground);

  const int COUNT = 30;
  const float bridgeY = 12.0f;
  const float bridgeStartX = -15.0f;
  const float segmentLength = 1.0f;
  const float segmentHalfWidth = px(segmentLength * 0.5f);
  const float segmentHalfHeight = px(0.125f);
  const float anchorY = toY(bridgeY);
  const float postHeight = 14.5f;

  // Static end posts. They extend above the hinge line so the bridge is held by
  // tall bars instead of tiny tabs.
  Polygon startPost =
      makeBox(Vec2d(toX(bridgeStartX), toY(postHeight * 0.5f)), px(0.5f),
              px(postHeight * 0.5f), {.isStatic = true});
  Body *prev = world.addBody(startPost);

  Polygon endPost = makeBox(
      Vec2d(toX(bridgeStartX + COUNT * segmentLength), toY(postHeight * 0.5f)),
      px(0.5f), px(postHeight * 0.5f), {.isStatic = true});
  Body *endPostBody = world.addBody(endPost);

  // Bridge segments. Each revolute anchor is on the shared edge between
  // neighboring bodies, so the joint does not start with a positional error.
  for (int i = 0; i < COUNT; ++i) {
    const float centerX =
        bridgeStartX + segmentLength * (static_cast<float>(i) + 0.5f);
    Polygon seg = makeBox(Vec2d(toX(centerX), anchorY), segmentHalfWidth,
                          segmentHalfHeight, {.mass = 20.0f, .friction = 0.2f});
    Body *segBody = world.addBody(seg);

    const float anchorX = bridgeStartX + segmentLength * static_cast<float>(i);
    world.addRevoluteConstraint(prev, segBody, Vec2d(toX(anchorX), anchorY),
                                false, false);
    prev = segBody;
  }

  world.addRevoluteConstraint(
      prev, endPostBody,
      Vec2d(toX(bridgeStartX + COUNT * segmentLength), anchorY), false, false);

  // 2 larger triangles above the raised bridge.
  for (int i = 0; i < 2; ++i) {
    float tx = toX(-8.0f + 8.0f * i);
    float ty = toY(bridgeY + 7.0f);
    Polygon tri(Vec2d(tx, ty), 4, px(1.8f), {.mass = 4.0f, .friction = 0.3f});
    world.addBody(tri);
  }

  // 3 larger circles above the raised bridge, radius 0.8.
  for (int i = 0; i < 3; ++i) {
    float cx = toX(-6.0f + 6.0f * i);
    float cy = toY(bridgeY + 5.0f);
    Circle ball(Vec2d(cx, cy), px(1.2f),
                {.mass = 3.0f, .friction = 0.3f, .restitution = 0.3f});
    world.addBody(ball);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

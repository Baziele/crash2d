#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 800;

// Axis-aligned box centred at `center` with the given half extents.
Polygon makeBox(Vec2d center, float halfWidth, float halfHeight,
                const Properties &props) {
  return Polygon(center,
                 std::vector<Vec2d>{Vec2d(-halfWidth, -halfHeight),
                                    Vec2d(halfWidth, -halfHeight),
                                    Vec2d(halfWidth, halfHeight),
                                    Vec2d(-halfWidth, halfHeight)},
                 props);
}

// Regular convex polygon (n sides) inscribed in a circle of `radius`.
Polygon makeRegular(Vec2d center, int n, float radius,
                    const Properties &props) {
  return Polygon(center, n, radius, props);
}

int main() {
  World world(Vec2d(0, 980));

  // ===================================================================
  // Enclosing arena: floor, ceiling, and side walls (all static boxes).
  // ===================================================================

  Properties wallProps;
  wallProps.isStatic = true;
  wallProps.friction = 0.3f;
  wallProps.restitution = 0.2f;

  Polygon floor = makeBox(Vec2d(600, 790), 600, 10, wallProps);
  Polygon ceiling = makeBox(Vec2d(600, 10), 600, 10, wallProps);
  Polygon leftWall = makeBox(Vec2d(10, 400), 10, 400, wallProps);
  Polygon rightWall = makeBox(Vec2d(1190, 400), 10, 400, wallProps);
  world.addBody(floor);
  world.addBody(ceiling);
  world.addBody(leftWall);
  world.addBody(rightWall);

  // ===================================================================
  // Static angled deflectors — turn falling polygons into lateral motion
  // and force polygon-on-polygon contacts at oblique angles.
  // ===================================================================

  Polygon rampL = makeBox(Vec2d(300, 560), 220, 12, wallProps);
  rampL.setOrientationRad(-0.45f);
  world.addBody(rampL);

  Polygon rampR = makeBox(Vec2d(900, 460), 220, 12, wallProps);
  rampR.setOrientationRad(0.5f);
  world.addBody(rampR);

  // Static pedestal in the middle: a wide box the stack rests on.
  Polygon pedestal = makeBox(Vec2d(600, 720), 180, 14, wallProps);
  world.addBody(pedestal);

  // ===================================================================
  // Box pyramid stack — classic polygon stacking, knocked about by rain.
  // ===================================================================

  Properties boxProps;
  boxProps.mass = 1.0f;
  boxProps.friction = 0.6f;
  boxProps.restitution = 0.05f;

  const float boxHalf = 20.0f;
  const int rows = 5;
  const float startX = 600.0f;
  const float startY = 706.0f - boxHalf; // sits on the pedestal top (706)
  const float spacing = 2.0f * boxHalf;

  for (int r = 0; r < rows; ++r) {
    int count = rows - r;
    float rowY = startY - r * spacing;
    float rowWidth = (count - 1) * spacing;
    for (int c = 0; c < count; ++c) {
      float x = startX - rowWidth / 2 + c * spacing;
      Polygon box = makeBox(Vec2d(x, rowY), boxHalf, boxHalf, boxProps);
      world.addBody(box);
    }
  }

  // ===================================================================
  // Rain of regular polygons — triangle through octagon, varied size and
  // spin, so every contact is a different vertex/edge combination.
  // ===================================================================

  Properties polyProps;
  polyProps.mass = 1.5f;
  polyProps.friction = 0.3f;
  polyProps.restitution = 0.25f;
  polyProps.drag = 0.001f;

  struct DropSpec {
    Vec2d pos;
    int sides;
    float radius;
    float orientRad;
    Vec2d vel;
    float spinDeg;
  };

  const std::vector<DropSpec> drops = {
      {Vec2d(150, 120), 3, 34, 0.2f, Vec2d(1.5f, 0.0f), 60.0f},
      {Vec2d(250, 80), 4, 30, 0.785f, Vec2d(0.8f, 0.0f), -45.0f},
      {Vec2d(360, 160), 5, 32, 0.0f, Vec2d(0.0f, 0.0f), 90.0f},
      {Vec2d(470, 100), 6, 30, 0.3f, Vec2d(-1.0f, 0.0f), -70.0f},
      {Vec2d(600, 60), 7, 34, 0.0f, Vec2d(0.0f, 0.0f), 30.0f},
      {Vec2d(730, 130), 8, 30, 0.15f, Vec2d(1.2f, 0.0f), -120.0f},
      {Vec2d(840, 90), 6, 38, 0.5f, Vec2d(-0.6f, 0.0f), 80.0f},
      {Vec2d(960, 170), 5, 36, -0.2f, Vec2d(0.0f, 0.0f), -50.0f},
      {Vec2d(1070, 110), 4, 28, 0.4f, Vec2d(-1.4f, 0.0f), 100.0f},
      {Vec2d(180, 260), 3, 26, -0.5f, Vec2d(2.0f, 0.0f), 150.0f},
      {Vec2d(420, 240), 8, 24, 0.0f, Vec2d(-1.2f, 0.0f), -90.0f},
      {Vec2d(700, 280), 7, 28, 0.6f, Vec2d(0.8f, 0.0f), 40.0f},
      {Vec2d(1020, 300), 6, 26, -0.3f, Vec2d(-1.6f, 0.0f), -110.0f},
  };

  for (const DropSpec &d : drops) {
    Polygon p = makeRegular(d.pos, d.sides, d.radius, polyProps);
    Body *body = world.addBody(p);
    body->setOrientationRad(d.orientRad);
    body->setVelocity(d.vel);
    body->setAngularVelocityDeg(d.spinDeg);
  }

  // ===================================================================
  // Irregular convex polygons — asymmetric shapes that produce off-centre
  // contacts and interesting rotational responses.
  // ===================================================================

  Properties irregularProps;
  irregularProps.mass = 1.2f;
  irregularProps.friction = 0.4f;
  irregularProps.restitution = 0.3f;
  irregularProps.drag = 0.001f;

  // Kite / diamond: tall vertical, narrow horizontal.
  Polygon kite(Vec2d(120, 400),
               std::vector<Vec2d>{Vec2d(0, -45), Vec2d(22, 0),
                                  Vec2d(0, 45), Vec2d(-22, 0)},
               irregularProps);
  kite.setVelocity(Vec2d(4.0f, 0.0f));
  kite.setAngularVelocityDeg(120.0f);
  world.addBody(kite);

  // Flat-top pentagon-ish wedge (house silhouette): square + triangle roof.
  Polygon wedge(Vec2d(1080, 400),
                std::vector<Vec2d>{Vec2d(-30, -20), Vec2d(30, -20),
                                   Vec2d(30, 20), Vec2d(0, 45),
                                   Vec2d(-30, 20)},
                irregularProps);
  wedge.setVelocity(Vec2d(-3.5f, 0.0f));
  wedge.setAngularVelocityDeg(-100.0f);
  world.addBody(wedge);

  // Skinny chevron — long thin diagonal arms, unstable on contact.
  Polygon chevron(Vec2d(600, 380),
                  std::vector<Vec2d>{Vec2d(-50, -8), Vec2d(0, -8),
                                     Vec2d(50, 8), Vec2d(0, 8)},
                  irregularProps);
  chevron.setOrientationRad(0.3f);
  chevron.setAngularVelocityDeg(200.0f);
  world.addBody(chevron);

  // ===================================================================
  // Long spinning planks — high moment-of-inertia contacts that hammer
  // whatever is below them.
  // ===================================================================

  Properties plankProps;
  plankProps.mass = 3.0f;
  plankProps.friction = 0.4f;
  plankProps.restitution = 0.1f;
  plankProps.drag = 0.001f;

  Polygon plankL = makeBox(Vec2d(300, 200), 90, 10, plankProps);
  plankL.setOrientationRad(0.4f);
  plankL.setAngularVelocityDeg(80.0f);
  world.addBody(plankL);

  Polygon plankR = makeBox(Vec2d(900, 200), 90, 10, plankProps);
  plankR.setOrientationRad(-0.4f);
  plankR.setAngularVelocityDeg(-80.0f);
  world.addBody(plankR);

  // ===================================================================
  // Heavy hexagon — dropped from the top to flatten the pyramid stack.
  // ===================================================================

  Properties heavyProps;
  heavyProps.mass = 12.0f;
  heavyProps.friction = 0.5f;
  heavyProps.restitution = 0.1f;
  heavyProps.drag = 0.001f;

  Polygon heavyPoly = makeRegular(Vec2d(600, 150), 6, 45, heavyProps);
  Body *heavy = world.addBody(heavyPoly);
  heavy->setAngularVelocityDeg(30.0f);

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

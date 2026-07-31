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

// Scale: 1 meter = 30 pixels (same convention as the rest of the examples).
const float SCALE = 30.0f;
const float CX = 600.0f;
const float GROUND_TOP = 750.0f;
constexpr float kPi = 3.14159265358979f;

inline float px(float m) { return m * SCALE; }
inline float toX(float xp) { return CX + px(xp); }
inline float toY(float yp) { return GROUND_TOP - px(yp); }

// --- Shape authoring helpers ----------------------------------------------

// Axis-aligned box centred at the body origin.
PolygonShape makeBoxShape(float halfW, float halfH) {
  return PolygonShape{std::vector<Vec2d>{Vec2d(-halfW, -halfH),
                                         Vec2d(halfW, -halfH),
                                         Vec2d(halfW, halfH),
                                         Vec2d(-halfW, halfH)}};
}

// Axis-aligned box centred at a body-local offset.
PolygonShape makeBoxShapeAt(float halfW, float halfH, Vec2d localCenter) {
  return PolygonShape{std::vector<Vec2d>{
      localCenter + Vec2d(-halfW, -halfH), localCenter + Vec2d(halfW, -halfH),
      localCenter + Vec2d(halfW, halfH), localCenter + Vec2d(-halfW, halfH)}};
}

// Thin bar of half-length `halfLen` and half-thickness `halfThick`, passing
// through the body origin at `angleRad` (0 = horizontal, pi/2 = vertical).
PolygonShape makeBarShape(float halfLen, float halfThick, float angleRad) {
  float c = std::cos(angleRad), s = std::sin(angleRad);
  Vec2d along = Vec2d(c, s) * halfLen;
  Vec2d perp = Vec2d(-s, c) * halfThick;
  Vec2d negAlong = along * -1.0f;
  Vec2d negPerp = perp * -1.0f;
  return PolygonShape{std::vector<Vec2d>{along + perp, along + negPerp,
                                          negAlong + negPerp, negAlong + perp}};
}

// Single-box convenience for the static geometry and the target blocks.
Polygon makeBox(Vec2d center, float halfW, float halfH,
                const Properties &props) {
  return Polygon(center, makeBoxShape(halfW, halfH).vertices, props);
}

int main() {
  World world(Vec2d(0, 980));

  // ===================================================================
  // Static arena: ground, side walls, and a left-high ramp.
  // ===================================================================

  Properties staticProps;
  staticProps.isStatic = true;
  staticProps.friction = 0.5f;
  staticProps.restitution = 0.1f;

  Polygon ground = makeBox(Vec2d(toX(0), toY(-0.5f)), px(20.0f), px(0.5f),
                           staticProps);
  Polygon leftWall = makeBox(Vec2d(toX(-20.0f), 400.0f), px(0.5f), 400.0f,
                             staticProps);
  Polygon rightWall = makeBox(Vec2d(toX(20.0f), 400.0f), px(0.5f), 400.0f,
                              staticProps);
  world.addBody(ground);
  world.addBody(leftWall);
  world.addBody(rightWall);

  // Left-high ramp: oriented +0.4 rad raises the left end.
  Polygon ramp = makeBox(Vec2d(toX(-13.0f), toY(3.0f)), px(7.0f), px(0.25f),
                         staticProps);
  ramp.setOrientationRad(0.4f);
  world.addBody(ramp);

  // ===================================================================
  // Spoked wheels: a disc with two crossed bars welded through it.
  // Placed on the ground to the right of the ramp with a gentle push.
  // ===================================================================

  Properties wheelProps;
  wheelProps.mass = 2.0f;
  wheelProps.friction = 0.7f;
  wheelProps.restitution = 0.1f;
  wheelProps.drag = 0.001f;

  const float wheelR = px(1.3f);
  auto addWheel = [&](Vec2d center, float spinDeg) {
    Body w;
    w.addShape(CircleShape{wheelR, Vec2d(0.0f, 0.0f)});
    w.addShape(makeBarShape(wheelR * 0.95f, wheelR * 0.12f, 0.0f));
    w.addShape(makeBarShape(wheelR * 0.95f, wheelR * 0.12f, kPi / 2.0f));
    w.center = center;
    w.setProperties(wheelProps);
    w.finalize();
    w.setVelocity(Vec2d(1.5f, 0.0f));
    w.setAngularVelocityDeg(spinDeg);
    world.addBody(w);
  };

  // Wheels sit on the ground (y = GROUND_TOP - wheelR) right of the ramp.
  addWheel(Vec2d(toX(-6.0f), GROUND_TOP - wheelR), 40.0f);
  addWheel(Vec2d(toX(-4.0f), GROUND_TOP - wheelR), 40.0f);
  addWheel(Vec2d(toX(-2.0f), GROUND_TOP - wheelR), 40.0f);

  // ===================================================================
  // Pendulum mace: a thick bar with a heavy disc welded to the tip,
  // hinged at the top to a static anchor. Pulled left at start so it
  // swings down and smashes the block pyramid directly below the pivot.
  // ===================================================================

  Circle maceAnchor(Vec2d(toX(0.0f), toY(7.0f)), px(0.2f),
                    {.isStatic = true, .isCollidable = false});
  Body *maceAnchorBody = world.addBody(maceAnchor);

  Body mace;
  // Bar: thick enough not to tunnel, spans from pivot (local 0) downward.
  mace.addShape(
      makeBoxShapeAt(px(0.3f), px(3.0f), Vec2d(0.0f, px(3.0f))));  // bar
  mace.addShape(CircleShape{px(1.0f), Vec2d(0.0f, px(6.0f))});     // head
  mace.center = Vec2d(toX(0.0f), toY(7.0f));
  mace.setProperties({.mass = 6.0f, .friction = 0.5f, .restitution = 0.2f,
                      .drag = 0.001f});
  mace.finalize();
  Body *maceBody = world.addBody(mace);

  // Rotate AFTER the constraint is added so the solver sees the
  // positional error and swings the mace.  Using rotateRad preserves
  // zero angular velocity while creating the offset.
  world.addRevoluteConstraint(maceAnchorBody, maceBody,
                              Vec2d(toX(0.0f), toY(7.0f)), false, true);
  maceBody->rotateRad(0.6f);

  // Block pyramid directly below the pivot, in the mace's swing arc.
  const float blockHalf = px(0.5f);
  const float blockSpacing = 2.0f * blockHalf;
  const int rows = 4;
  const float pyrCenterX = toX(0.0f);
  for (int r = 0; r < rows; ++r) {
    int count = rows - r;
    float rowY = GROUND_TOP - blockHalf - r * blockSpacing;
    float rowWidth = (count - 1) * blockSpacing;
    for (int c = 0; c < count; ++c) {
      float x = pyrCenterX - rowWidth / 2.0f + c * blockSpacing;
      Polygon block = makeBox(Vec2d(x, rowY), blockHalf, blockHalf,
                              {.mass = 0.6f, .friction = 0.6f,
                               .restitution = 0.1f});
      world.addBody(block);
    }
  }

  // ===================================================================
  // Dumbbells: two heavy discs joined by a thin bar, one rigid body.
  // Dropped from a low height with moderate spin.
  // ===================================================================

  Properties dumbbellProps;
  dumbbellProps.mass = 4.0f;
  dumbbellProps.friction = 0.3f;
  dumbbellProps.restitution = 0.2f;
  dumbbellProps.drag = 0.001f;

  auto addDumbbell = [&](Vec2d center, float orientRad, float spinDeg) {
    Body d;
    const float halfSpan = px(1.5f);
    const float headR = px(0.6f);
    d.addShape(CircleShape{headR, Vec2d(-halfSpan, 0.0f)});
    d.addShape(CircleShape{headR, Vec2d(halfSpan, 0.0f)});
    d.addShape(makeBarShape(halfSpan, px(0.18f), 0.0f));
    d.center = center;
    d.setProperties(dumbbellProps);
    d.finalize();
    d.setOrientationRad(orientRad);
    d.setAngularVelocityDeg(spinDeg);
    world.addBody(d);
  };

  addDumbbell(Vec2d(toX(5.0f), toY(4.5f)), 0.3f, 40.0f);
  addDumbbell(Vec2d(toX(6.0f), toY(3.5f)), -0.6f, -30.0f);

  // ===================================================================
  // Hammers: a heavy square head welded to a long thin handle.
  // Dropped from a low height with moderate spin.
  // ===================================================================

  Properties hammerProps;
  hammerProps.mass = 3.0f;
  hammerProps.friction = 0.4f;
  hammerProps.restitution = 0.2f;
  hammerProps.drag = 0.001f;

  auto addHammer = [&](Vec2d center, float orientRad, float spinDeg) {
    Body h;
    h.addShape(makeBoxShapeAt(px(0.55f), px(0.45f),
                              Vec2d(0.0f, 0.0f)));                 // head
    h.addShape(makeBoxShapeAt(px(0.15f), px(1.2f),
                              Vec2d(0.0f, px(1.6f))));            // handle
    h.center = center;
    h.setProperties(hammerProps);
    h.finalize();
    h.setOrientationRad(orientRad);
    h.setAngularVelocityDeg(spinDeg);
    world.addBody(h);
  };

  addHammer(Vec2d(toX(8.0f), toY(4.0f)), 0.5f, 50.0f);
  addHammer(Vec2d(toX(9.0f), toY(3.5f)), -0.4f, -45.0f);
  addHammer(Vec2d(toX(10.0f), toY(4.5f)), 1.2f, 30.0f);

  // ===================================================================
  // Ninja stars: four bars crossed at 0/45/90/135 deg, welded into one
  // rigid body. Moderate spin so the points don't tunnel.
  // ===================================================================

  Properties starProps;
  starProps.mass = 1.5f;
  starProps.friction = 0.3f;
  starProps.restitution = 0.1f;
  starProps.drag = 0.001f;

  auto addStar = [&](Vec2d center, float spinDeg) {
    Body s;
    const float halfLen = px(0.9f);
    const float halfThick = px(0.13f);
    s.addShape(makeBarShape(halfLen, halfThick, 0.0f));
    s.addShape(makeBarShape(halfLen, halfThick, kPi / 4.0f));
    s.addShape(makeBarShape(halfLen, halfThick, kPi / 2.0f));
    s.addShape(makeBarShape(halfLen, halfThick, 3.0f * kPi / 4.0f));
    s.center = center;
    s.setProperties(starProps);
    s.finalize();
    s.setAngularVelocityDeg(spinDeg);
    world.addBody(s);
  };

  addStar(Vec2d(toX(7.0f), toY(4.0f)), 60.0f);
  addStar(Vec2d(toX(7.5f), toY(3.0f)), -50.0f);

  // ===================================================================
  // Catapult: a composite capsule beam (box + two circle end-caps)
  // pivoted at its centre on a static post. A heavy weight dropped onto
  // the right end flings a light projectile off the left end.
  // ===================================================================

  // Static post and pivot pin.
  Polygon post = makeBox(Vec2d(toX(13.0f), toY(2.0f)), px(0.5f), px(2.0f),
                         staticProps);
  world.addBody(post);
  // Pivot pin sits above the post top (y=4.0) so the beam clears the post
  // instead of penetrating it. With the beam buried 0.3m inside the post,
  // the contact solver (post-vs-beam) and the revolute joint fought every
  // step, producing the persistent twitch. collideConnected=false only
  // suppresses pivotPin-vs-beam, not post-vs-beam.
  Circle pivotPin(Vec2d(toX(13.0f), toY(4.55f)), px(0.2f),
                  {.isStatic = true, .isCollidable = false});
  Body *pivotBody = world.addBody(pivotPin);

  // Composite capsule beam — thick enough to absorb the drop-weight hit.
  Body beam;
  const float beamHalfLen = px(2.0f);
  const float beamHalfThick = px(0.35f);
  beam.addShape(makeBoxShape(beamHalfLen, beamHalfThick));
  beam.addShape(CircleShape{beamHalfThick, Vec2d(-beamHalfLen, 0.0f)});
  beam.addShape(CircleShape{beamHalfThick, Vec2d(beamHalfLen, 0.0f)});
  beam.center = Vec2d(toX(13.0f), toY(4.55f));
  beam.setProperties({.mass = 6.0f, .friction = 0.7f, .restitution = 0.1f,
                      .drag = 0.001f});
  beam.finalize();
  Body *beamBody = world.addBody(beam);

  world.addRevoluteConstraint(pivotBody, beamBody,
                              Vec2d(toX(13.0f), toY(4.55f)), false, true);

  // Light projectile resting on the left end of the beam.
  Polygon projectile = makeBox(Vec2d(toX(12.0f), toY(5.25f)), px(0.35f),
                               px(0.35f),
                               {.mass = 0.4f, .friction = 0.6f,
                                .restitution = 0.4f});
  world.addBody(projectile);

  // Heavy drop weight, just above the right end of the beam.
  Polygon dropWeight = makeBox(Vec2d(toX(14.0f), toY(5.8f)), px(0.85f),
                               px(0.85f),
                               {.mass = 20.0f, .friction = 0.4f,
                                .restitution = 0.1f});
  world.addBody(dropWeight);

  // Target stack the launched projectile can knock over.
  for (int i = 0; i < 3; ++i) {
    Polygon target = makeBox(Vec2d(toX(10.5f), toY(0.5f + 1.0f * i)),
                             px(0.5f), px(0.5f),
                             {.mass = 0.7f, .friction = 0.6f});
    world.addBody(target);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

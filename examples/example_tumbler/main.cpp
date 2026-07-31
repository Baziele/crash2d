// Recreates the Planck.js "Tumbler" testbed demo: a rotating square
// container with 200 small boxes tumbling inside. Used as a performance
// stress test for the O(n^2) collision solver.
//
// Planck source:
//   testbed.hz = 40
//   world gravity = (0, -10)
//   container = dynamic body at (0, 10), 4 wall fixtures forming a 40x40 box
//   revolute joint to ground at (0, 10) with motor at 0.08*PI rad/s
//   200 dynamic boxes (1x1) spawned at random positions inside
//
// Crash2D has no joint motor, so the container is driven by setting an
// initial angular velocity. The engine applies no drag, so the spin
// persists; the container is made heavy enough (mass 200 vs 0.5 per box)
// that collision impulses barely slow it.

#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/bodies/shape.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <cstdlib>
#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 800;

// --- Tumbler geometry (pixels) -------------------------------------------
// Container is a 500x500 square centred in the window. Wall thickness 16px.
const float CONTAINER_CX = 600.0f;
const float CONTAINER_CY = 400.0f;
const float CONTAINER_HALF = 250.0f;  // wall centre offset from body centre
const float WALL_HALF = 8.0f;         // wall half-thickness

// --- Small boxes ----------------------------------------------------------
const int BOX_COUNT = 200;
const float BOX_HALF = 8.0f;           // 16x16 px boxes

// --- Motor ---------------------------------------------------------------
// Planck: 0.08 * PI rad/s.  At 60 Hz that is 0.08*180/60 = 0.24 deg/step.
const float MOTOR_SPEED_DEG_PER_STEP = 0.08f * 180.0f / 60.0f;

// --- Shape helpers -------------------------------------------------------

PolygonShape makeBoxShapeAt(float halfW, float halfH, Vec2d localCenter) {
  return PolygonShape{std::vector<Vec2d>{
      localCenter + Vec2d(-halfW, -halfH), localCenter + Vec2d(halfW, -halfH),
      localCenter + Vec2d(halfW, halfH), localCenter + Vec2d(-halfW, halfH)}};
}

Polygon makeBox(Vec2d center, float halfW, float halfH,
                const Properties &props) {
  return Polygon(center,
                 std::vector<Vec2d>{Vec2d(-halfW, -halfH),
                                    Vec2d(halfW, -halfH),
                                    Vec2d(halfW, halfH),
                                    Vec2d(-halfW, halfH)},
                 props);
}

float randf(float lo, float hi) {
  return lo + (hi - lo) * (static_cast<float>(rand()) / static_cast<float>(RAND_MAX));
}

int main() {
  World world(Vec2d(0, 980));

  // --- Static anchor for the revolute joint ------------------------------
  Circle anchor(Vec2d(CONTAINER_CX, CONTAINER_CY), 4.0f,
                {.isStatic = true, .isCollidable = false});
  Body *anchorBody = world.addBody(anchor);

  // --- Rotating container: 4 wall shapes welded into one body ------------
  //  Wall centres sit at +/-CONTAINER_HALF on each axis, matching the
  //  Planck fixture offsets.  Interior is 2*(CONTAINER_HALF - WALL_HALF)
  //  = 484 px square.
  Body container;
  container.addShape(
      makeBoxShapeAt(WALL_HALF, CONTAINER_HALF,
                     Vec2d(CONTAINER_HALF, 0.0f)));            // right
  container.addShape(
      makeBoxShapeAt(WALL_HALF, CONTAINER_HALF,
                     Vec2d(-CONTAINER_HALF, 0.0f)));           // left
  container.addShape(
      makeBoxShapeAt(CONTAINER_HALF, WALL_HALF,
                     Vec2d(0.0f, CONTAINER_HALF)));            // top
  container.addShape(
      makeBoxShapeAt(CONTAINER_HALF, WALL_HALF,
                     Vec2d(0.0f, -CONTAINER_HALF)));           // bottom
  container.center = Vec2d(CONTAINER_CX, CONTAINER_CY);
  container.oldCenter = container.center;
  container.setProperties({.mass = 200.0f, .friction = 0.5f,
                           .restitution = 0.1f, .drag = 0.0f});
  container.finalize();
  Body *containerBody = world.addBody(container);

  // Revolute joint pins the container to the static anchor at its centre.
  world.addRevoluteConstraint(anchorBody, containerBody,
                              Vec2d(CONTAINER_CX, CONTAINER_CY), false, true);

  // Drive the container: set angular velocity AFTER the joint so the
  // reference angle is captured at zero rotation.
  containerBody->setAngularVelocityDeg(MOTOR_SPEED_DEG_PER_STEP);

  // --- 200 small boxes inside the container ------------------------------
  //  Spawned in the central region (well clear of the walls) with a fixed
  //  seed so the test is reproducible.
  srand(42);
  Properties boxProps;
  boxProps.mass = 0.5f;
  boxProps.friction = 0.5f;
  boxProps.restitution = 0.1f;
  boxProps.drag = 0.0f;

  const float spawnRange = CONTAINER_HALF - WALL_HALF - BOX_HALF - 2.0f;
  for (int i = 0; i < BOX_COUNT; ++i) {
    float x = CONTAINER_CX + randf(-spawnRange, spawnRange);
    float y = CONTAINER_CY + randf(-spawnRange, spawnRange);
    Polygon box = makeBox(Vec2d(x, y), BOX_HALF, BOX_HALF, boxProps);
    world.addBody(box);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}

#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 800;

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
  World world(Vec2d(0, 980));

  const float floorTop = 780.0f;

  Properties wallProps;
  wallProps.isStatic = true;
  wallProps.friction = 0.5f;
  wallProps.restitution = 0.2f;

  Polygon floor = makeBox(Vec2d(600, floorTop + 10), 600, 10, wallProps);
  Polygon leftWall = makeBox(Vec2d(-10, 400), 10, 400, wallProps);
  Polygon rightWall = makeBox(Vec2d(1210, 400), 10, 400, wallProps);
  world.addBody(floor);
  world.addBody(leftWall);
  world.addBody(rightWall);

  // ===================================================================
  // Stage 1: Ball rolls right along the ground into dominoes
  // ===================================================================

  Circle triggerBall(Vec2d(50, floorTop - 18), 18,
                     {.mass = 3.0f, .friction = 0.4f, .restitution = 0.2f});
  triggerBall.setVelocity(Vec2d(5.0f, 0.0f));
  world.addBody(triggerBall);

  // ===================================================================
  // Stage 2: Domino chain on the ground
  // ===================================================================

  float dominoW = 7.0f;
  float dominoH = 38.0f;
  float dominoSpacing = 22.0f;
  float dominoStartX = 150.0f;

  for (int i = 0; i < 12; ++i) {
    float x = dominoStartX + i * dominoSpacing;
    Polygon domino(
        Vec2d(x, floorTop - dominoH),
        std::vector<Vec2d>{Vec2d(-dominoW, -dominoH), Vec2d(dominoW, -dominoH),
                           Vec2d(dominoW, dominoH), Vec2d(-dominoW, dominoH)},
        {.mass = 0.4f, .friction = 0.7f, .restitution = 0.05f});
    world.addBody(domino);
  }

  // ===================================================================
  // Stage 3: Ball pushed by last domino rolls onto the seesaw
  // ===================================================================

  Circle pushedBall(Vec2d(dominoStartX + 12 * dominoSpacing + 16,
                          floorTop - 15),
                    15, {.mass = 1.0f, .friction = 0.4f, .restitution = 0.3f});
  world.addBody(pushedBall);

  // ===================================================================
  // Stage 4: Seesaw catapult (revolute constraint)
  // ===================================================================

  float seesawPivotX = 480.0f;
  float seesawY = floorTop - 16.0f;

  Circle pivotPin(Vec2d(seesawPivotX, seesawY), 6,
                  {.isStatic = true, .isCollidable = false});
  Body *pivotBody = world.addBody(pivotPin);

  Polygon seesawPlank(
      Vec2d(seesawPivotX, seesawY),
      std::vector<Vec2d>{Vec2d(-150, -6), Vec2d(150, -6), Vec2d(150, 6),
                         Vec2d(-150, 6)},
      {.mass = 2.0f, .friction = 0.8f, .restitution = 0.2f});
  Body *seesawBody = world.addBody(seesawPlank);

  world.addRevoluteConstraint(pivotBody, seesawBody,
                              Vec2d(seesawPivotX, seesawY), false, true);

  // Small lip on the right end to keep the catapult ball from sliding off
  Polygon seesawLip(
      Vec2d(seesawPivotX + 145, seesawY - 10),
      std::vector<Vec2d>{Vec2d(-4, -8), Vec2d(4, -8), Vec2d(4, 8),
                         Vec2d(-4, 8)},
      {.mass = 0.3f, .friction = 0.8f, .restitution = 0.2f});
  Body *lipBody = world.addBody(seesawLip);

  // Catapult ball sits on the right end of the seesaw
  Circle catapultBall(Vec2d(seesawPivotX + 110, seesawY - 18), 12,
                      {.mass = 1.0f, .friction = 0.5f, .restitution = 0.5f});
  world.addBody(catapultBall);

  // ===================================================================
  // Stage 5: Hanging pendulum (distance constraint / spring)
  //            positioned so the catapult ball can reach it
  // ===================================================================

  float pend1AnchorX = 650.0f;
  float pend1AnchorY = 50.0f;
  float pend1Rope = 380.0f;

  Circle pend1Anchor(Vec2d(pend1AnchorX, pend1AnchorY), 5,
                     {.isStatic = true, .isCollidable = false});
  Body *pend1AnchorBody = world.addBody(pend1Anchor);

  // Start offset to the LEFT so it swings right when simulation starts
  Circle pend1Ball(Vec2d(pend1AnchorX - 80, pend1AnchorY + 370), 24,
                  {.mass = 5.0f, .friction = 0.3f, .restitution = 0.6f});
  Body *pend1BallBody = world.addBody(pend1Ball);

  world.addDistanceConstraint(pend1AnchorBody, pend1BallBody,
                              Vec2d(pend1AnchorX, pend1AnchorY),
                              Vec2d(pend1AnchorX - 80, pend1AnchorY + 370),
                              pend1Rope, 0.7f, false, true);

  // ===================================================================
  // Stage 6: Second pendulum connected by a spring to the first
  // ===================================================================

  float pend2AnchorX = 810.0f;
  float pend2AnchorY = 50.0f;
  float pend2Rope = 380.0f;

  Circle pend2Anchor(Vec2d(pend2AnchorX, pend2AnchorY), 5,
                     {.isStatic = true, .isCollidable = false});
  Body *pend2AnchorBody = world.addBody(pend2Anchor);

  Circle pend2Ball(Vec2d(pend2AnchorX, pend2AnchorY + pend2Rope), 24,
                  {.mass = 5.0f, .friction = 0.3f, .restitution = 0.6f});
  Body *pend2BallBody = world.addBody(pend2Ball);

  world.addDistanceConstraint(pend2AnchorBody, pend2BallBody,
                              Vec2d(pend2AnchorX, pend2AnchorY),
                              Vec2d(pend2AnchorX, pend2AnchorY + pend2Rope),
                              pend2Rope, 0.7f, false, true);

  // Spring connecting the two pendulum balls
  world.addDistanceConstraint(pend1BallBody, pend2BallBody,
                              Vec2d(pend1AnchorX - 80, pend1AnchorY + 370),
                              Vec2d(pend2AnchorX, pend2AnchorY + pend2Rope),
                              180, 0.04f, true, true);

  // ===================================================================
  // Stage 7: Wrecking ball on a rope (rope constraint)
  // ===================================================================

  float wreckAnchorX = 960.0f;
  float wreckAnchorY = 40.0f;

  Circle wreckAnchor(Vec2d(wreckAnchorX, wreckAnchorY), 6,
                     {.isStatic = true, .isCollidable = false});
  Body *wreckAnchorBody = world.addBody(wreckAnchor);

  Circle wreckBall(Vec2d(wreckAnchorX, wreckAnchorY + 720), 42,
                   {.mass = 25.0f, .friction = 0.5f, .restitution = 0.3f});
  Body *wreckBallBody = world.addBody(wreckBall);

  world.addRopeConstraint(wreckAnchorBody, wreckBallBody,
                          Vec2d(wreckAnchorX, wreckAnchorY),
                          Vec2d(wreckAnchorX, wreckAnchorY + 720), 720, false,
                          true);

  // Give wrecking ball initial leftward push to start swinging toward blocks
  wreckBallBody->setVelocity(Vec2d(-2.0f, 0.0f));

  // Spring connecting pendulum 2 to the wrecking ball
  world.addDistanceConstraint(pend2BallBody, wreckBallBody,
                              Vec2d(pend2AnchorX, pend2AnchorY + pend2Rope),
                              Vec2d(wreckAnchorX, wreckAnchorY + 720), 200,
                              0.02f, true, true);

  // ===================================================================
  // Stage 8: Block pyramid target
  // ===================================================================

  float bSize = 24.0f;
  float pyrX = 1080.0f;
  for (int row = 0; row < 6; ++row) {
    int count = 6 - row;
    for (int col = 0; col < count; ++col) {
      float x = pyrX - (count - 1) * bSize / 2.0f + col * bSize;
      float y = floorTop - bSize / 2.0f - row * bSize;
      Polygon block(
          Vec2d(x, y),
          std::vector<Vec2d>{Vec2d(-bSize / 2, -bSize / 2),
                             Vec2d(bSize / 2, -bSize / 2),
                             Vec2d(bSize / 2, bSize / 2),
                             Vec2d(-bSize / 2, bSize / 2)},
          {.mass = 0.5f, .friction = 0.5f, .restitution = 0.1f});
      world.addBody(block);
    }
  }

  // ===================================================================
  // Stage 9: Spring-suspended platform (distance constraints)
  // ===================================================================

  float platAnchorLX = 340.0f;
  float platAnchorRX = 460.0f;
  float platAnchorY = 60.0f;
  float platY = 320.0f;

  Circle platAnchorL(Vec2d(platAnchorLX, platAnchorY), 4,
                     {.isStatic = true, .isCollidable = false});
  Circle platAnchorR(Vec2d(platAnchorRX, platAnchorY), 4,
                     {.isStatic = true, .isCollidable = false});
  Body *platAnchorLBody = world.addBody(platAnchorL);
  Body *platAnchorRBody = world.addBody(platAnchorR);

  Polygon springPlat(
      Vec2d(400, platY),
      std::vector<Vec2d>{Vec2d(-55, -5), Vec2d(55, -5), Vec2d(55, 5),
                         Vec2d(-55, 5)},
      {.mass = 3.0f, .friction = 0.6f, .restitution = 0.3f});
  Body *springPlatBody = world.addBody(springPlat);

  world.addDistanceConstraint(platAnchorLBody, springPlatBody,
                              Vec2d(platAnchorLX, platAnchorY),
                              Vec2d(platAnchorLX + 50, platY), 280, 0.06f,
                              false, true);
  world.addDistanceConstraint(platAnchorRBody, springPlatBody,
                              Vec2d(platAnchorRX, platAnchorY),
                              Vec2d(platAnchorRX - 50, platY), 280, 0.06f,
                              false, true);

  // Balls resting on the spring platform
  for (int i = 0; i < 3; ++i) {
    Circle platBall(Vec2d(360 + i * 30, platY - 20), 12,
                    {.mass = 0.5f, .friction = 0.3f, .restitution = 0.5f});
    world.addBody(platBall);
  }

  // ===================================================================
  // Stage 10: Newton's cradle style hanging balls (distance constraints)
  // ===================================================================

  for (int i = 0; i < 5; ++i) {
    float anchorX = 520.0f + i * 35;
    float anchorY = 80.0f;
    float ropeLen = 200.0f;

    Circle anchor(Vec2d(anchorX, anchorY), 3,
                  {.isStatic = true, .isCollidable = false});
    Body *anchorBody = world.addBody(anchor);

    float ballY = anchorY + ropeLen;
    float offsetX = (i == 0) ? -60.0f : 0.0f;
    Circle cradleBall(Vec2d(anchorX + offsetX, ballY), 14,
                      {.mass = 2.0f, .friction = 0.3f, .restitution = 0.9f});
    Body *cradleBody = world.addBody(cradleBall);

    world.addDistanceConstraint(anchorBody, cradleBody,
                                Vec2d(anchorX, anchorY),
                                Vec2d(anchorX + offsetX, ballY), ropeLen, 0.9f,
                                false, true);
  }

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}
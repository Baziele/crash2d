#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"
#include "../../include/world/render.h"
#include "../../include/world/runner.h"
#include "../../include/world/world.h"

#include <vector>

const int WINDOW_WIDTH = 1200;
const int WINDOW_HEIGHT = 700;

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
  World world(Vec2d(0, 0));

  Properties wallProps;
  wallProps.isStatic = true;
  wallProps.friction = 0.05f;
  wallProps.restitution = 0.95f;

  Polygon topWall = makeBox(Vec2d(600, 8), 592, 8, wallProps);
  Polygon bottomWall = makeBox(Vec2d(600, 692), 592, 8, wallProps);
  Polygon leftWall = makeBox(Vec2d(8, 350), 8, 342, wallProps);
  Polygon rightWall = makeBox(Vec2d(1192, 350), 8, 342, wallProps);
  world.addBody(topWall);
  world.addBody(bottomWall);
  world.addBody(leftWall);
  world.addBody(rightWall);

  // ===================================================================
  // Main event: billiard break shot
  // ===================================================================

  const float r = 13.0f;
  const float rowDt = r * 1.732f;

  Properties ballProps;
  ballProps.mass = 1.0f;
  ballProps.friction = 0.02f;
  ballProps.restitution = 0.95f;
  ballProps.drag = 0.001f;

  Circle cueBall(Vec2d(220, 350), r, ballProps);
  cueBall.setVelocity(Vec2d(8.0f, 0.0f));
  world.addBody(cueBall);

  float rackX = 780;
  float rackY = 350;
  for (int row = 0; row < 5; ++row) {
    for (int col = 0; col <= row; ++col) {
      float x = rackX + row * rowDt;
      float y = rackY + (2 * col - row) * r;
      Circle ball(Vec2d(x, y), r, ballProps);
      world.addBody(ball);
    }
  }

  // ===================================================================
  // Heavy ball - barely moves when hit, displaces lighter balls
  // ===================================================================

  Circle heavyBall(Vec2d(160, 180), 35, ballProps);
  heavyBall.setMass(20.0f);
  heavyBall.setVelocity(Vec2d(3.0f, 1.0f));
  world.addBody(heavyBall);

  // ===================================================================
  // Fast small balls - scatter dramatically on impact
  // ===================================================================

  Properties smallBallProps;
  smallBallProps.mass = 0.3f;
  smallBallProps.friction = 0.02f;
  smallBallProps.restitution = 0.95f;
  smallBallProps.drag = 0.001f;

  for (int i = 0; i < 6; ++i) {
    float x = 280.0f + i * 30.0f;
    float y = 100.0f + ((i % 2) * 30.0f);
    Circle ball(Vec2d(x, y), 8, smallBallProps);
    ball.setVelocity(Vec2d(5.5f - i * 0.8f, 2.0f));
    world.addBody(ball);
  }

  // ===================================================================
  // Circular bumpers - deflect balls in unexpected directions
  // ===================================================================

  Properties bumperProps;
  bumperProps.isStatic = true;
  bumperProps.friction = 0.0f;
  bumperProps.restitution = 1.0f;

  Circle bumper1(Vec2d(420, 200), 30, bumperProps);
  Circle bumper2(Vec2d(1050, 500), 30, bumperProps);
  Circle bumper3(Vec2d(500, 560), 25, bumperProps);
  Circle bumper4(Vec2d(850, 180), 25, bumperProps);
  Circle bumper5(Vec2d(300, 500), 35, bumperProps);
  world.addBody(bumper1);
  world.addBody(bumper2);
  world.addBody(bumper3);
  world.addBody(bumper4);
  world.addBody(bumper5);

  // ===================================================================
  // Orbiting pair - two balls connected by springs to a central
  // anchor, spinning and colliding with other balls
  // ===================================================================

  Circle orbitAnchor(Vec2d(1050, 350), 5,
                     {.isStatic = true, .isCollidable = false});
  Body *orbitAnchorBody = world.addBody(orbitAnchor);

  Properties orbitProps;
  orbitProps.mass = 1.5f;
  orbitProps.friction = 0.02f;
  orbitProps.restitution = 0.9f;
  orbitProps.drag = 0.001f;

  Circle orbitBall1(Vec2d(980, 350), 16, orbitProps);
  orbitBall1.setVelocity(Vec2d(0.0f, -5.0f));
  Body *orbitBall1Body = world.addBody(orbitBall1);

  Circle orbitBall2(Vec2d(1120, 350), 16, orbitProps);
  orbitBall2.setVelocity(Vec2d(0.0f, 5.0f));
  Body *orbitBall2Body = world.addBody(orbitBall2);

  world.addDistanceConstraint(orbitAnchorBody, orbitBall1Body,
                              Vec2d(1050, 350), Vec2d(980, 350), 70, 0.5f,
                              false, true);
  world.addDistanceConstraint(orbitAnchorBody, orbitBall2Body,
                              Vec2d(1050, 350), Vec2d(1120, 350), 70, 0.5f,
                              false, true);
  world.addDistanceConstraint(orbitBall1Body, orbitBall2Body,
                              Vec2d(996, 350), Vec2d(1104, 350), 140, 0.3f,
                              true, true);

  // ===================================================================
  // Bottom cluster - tight group of balls that scatter on impact
  // ===================================================================

  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 2; ++j) {
      Circle ball(Vec2d(600.0f + i * 26, 600.0f + j * 26), 12, ballProps);
      world.addBody(ball);
    }
  }

  // ===================================================================
  // Slow drifters - large low-mass balls pushed easily by collisions
  // ===================================================================

  Properties drifterProps;
  drifterProps.mass = 0.15f;
  drifterProps.friction = 0.02f;
  drifterProps.restitution = 0.97f;
  drifterProps.drag = 0.001f;

  Circle drifter1(Vec2d(900, 600), 22, drifterProps);
  drifter1.setVelocity(Vec2d(-2.0f, -1.5f));
  world.addBody(drifter1);

  Circle drifter2(Vec2d(700, 100), 22, drifterProps);
  drifter2.setVelocity(Vec2d(1.0f, 3.0f));
  world.addBody(drifter2);

  Circle drifter3(Vec2d(150, 550), 22, drifterProps);
  drifter3.setVelocity(Vec2d(3.5f, -1.0f));
  world.addBody(drifter3);

  Render render(WINDOW_WIDTH, WINDOW_HEIGHT);
  Runner(world, render);
  return 0;
}
#pragma once

#include "../../include/utils/vec2d.h"
#include "../bodies/body.h"
#include "../solver/projection.h"

#include <vector>

// Minimum-translation-vector result of a Separating-Axis-Theorem check.
// `normal` always points from the reference body toward the incident body
// so the downstream solver never has to re-derive direction.
//
// Body back-references are stored as `const Body*` (not typed Polygon*/Circle*)
// so the solver is decoupled from concrete shape types; the shape-pair that
// produced this MTV is implicit in which check function was called.
class MTV {
public:
  Vec2d normal;
  float overlap;
  bool isColliding;
  const Body *referenceBody;
  const Body *incidentBody;

  MTV(Vec2d normal, float overlap)
      : normal(normal), overlap(overlap), isColliding(true),
        referenceBody(nullptr), incidentBody(nullptr) {}

  explicit MTV(bool isColliding)
      : normal(0, 0), overlap(0), isColliding(isColliding),
        referenceBody(nullptr), incidentBody(nullptr) {}
};

// Contact data produced after reference-face / incident-face clipping.
class Manifold {
public:
  Vec2d normal;
  std::vector<Vec2d> contactPoints;
  const Body *referenceBody;
  const Body *incidentBody;
  float penetration;
  Vec2d referenceEdgeA;
  Vec2d referenceEdgeB;
  Vec2d incidentEdgeA;
  Vec2d incidentEdgeB;

  Manifold(Vec2d normal, std::vector<Vec2d> contactPoints,
           const Body *referenceBody, const Body *incidentBody,
           float penetration = 0.0f, Vec2d referenceEdgeA = Vec2d(0, 0),
           Vec2d referenceEdgeB = Vec2d(0, 0),
           Vec2d incidentEdgeA = Vec2d(0, 0), Vec2d incidentEdgeB = Vec2d(0, 0))
      : normal(normal), contactPoints(contactPoints),
        referenceBody(referenceBody), incidentBody(incidentBody),
        penetration(penetration), referenceEdgeA(referenceEdgeA),
        referenceEdgeB(referenceEdgeB), incidentEdgeA(incidentEdgeA),
        incidentEdgeB(incidentEdgeB) {}
};

// SAT narrow-phase check between two convex polygons, given their world-space
// vertices and centers. bodyA/bodyB are stamped into the MTV for downstream
// position correction and manifold generation.
MTV checkCollision(const std::vector<Vec2d> &worldVertsA, const Vec2d &centerA,
                   const std::vector<Vec2d> &worldVertsB, const Vec2d &centerB,
                   const Body *bodyA, const Body *bodyB);

// Sutherland-Hodgman segment clip against a single half-plane defined by
// (linePoint, lineNormal). Returns 0, 1, or 2 surviving points.
std::vector<Vec2d> clipSegmentToLine(Vec2d p1, Vec2d p2, Vec2d linePoint,
                                      Vec2d lineNormal);

// Build the contact manifold (reference face + clipped incident face) from
// an MTV produced by checkCollision(). The polygon world vertices are passed
// in so the generator does not need to go back to the body for geometry.
Manifold generateManifold(const MTV &mtv,
                          const std::vector<Vec2d> &refWorldVerts,
                          const std::vector<Vec2d> &incWorldVerts);

// Sequential-impulse contact resolution: applies a normal impulse (with
// restitution) and a tangential Coulomb-friction impulse at a single contact.
// Shape-agnostic — works on any Body (single-shape or composite).
void resolveCollision(Body &bodyA, Body &bodyB, const Vec2d &contactPoint,
                      const Vec2d &normal, float restitution = 0.0f,
                      float friction = 0.5f, float impulseScale = 1.0f);

// Circle-circle SAT, given world-space centers and radii.
MTV checkCircleCircleCollision(Vec2d centerA, float radiusA, Vec2d centerB,
                               float radiusB, const Body *bodyA,
                               const Body *bodyB);
Manifold generateCircleCircleManifold(const MTV &mtv, Vec2d refCenter,
                                      float refRadius);

// Circle-polygon SAT, given the circle's world center + radius and the
// polygon's world vertices + center. The circle is the reference body.
MTV checkCirclePolygonCollision(Vec2d circleCenter, float circleRadius,
                                const std::vector<Vec2d> &polyWorldVerts,
                                const Vec2d &polyCenter,
                                const Body *circleBody, const Body *polyBody);
Manifold generateCirclePolygonManifold(const MTV &mtv, Vec2d circleCenter,
                                       float circleRadius);

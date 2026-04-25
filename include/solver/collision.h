#pragma once

#include "../../include/utils/vec2d.h"
#include "../bodies/circle.h"
#include "../bodies/polygon.h"
#include <variant>
#include <vector>

// Minimum-translation-vector result of a Separating-Axis-Theorem check.
// `normal` always points from the reference body toward the incident body
// so the downstream solver never has to re-derive direction.
class MTV {
public:
  Vec2d normal;
  float overlap;
  bool isColliding;
  std::variant<std::monostate, const Polygon *, const Circle *> referenceBody;
  std::variant<std::monostate, const Polygon *, const Circle *> incidentBody;

  MTV(Vec2d normal, float overlap)
      : normal(normal), overlap(overlap), isColliding(true),
        referenceBody(std::monostate()), incidentBody(std::monostate()) {}

  explicit MTV(bool isColliding)
      : normal(0, 0), overlap(0), isColliding(isColliding),
        referenceBody(std::monostate()), incidentBody(std::monostate()) {}
};

// Contact data produced after reference-face / incident-face clipping.
class Manifold {
public:
  Vec2d normal;
  std::vector<Vec2d> contactPoints;
  std::variant<std::monostate, const Polygon *, const Circle *> referenceBody;
  std::variant<std::monostate, const Polygon *, const Circle *> incidentBody;
  float penetration;
  Vec2d referenceEdgeA;
  Vec2d referenceEdgeB;
  Vec2d incidentEdgeA;
  Vec2d incidentEdgeB;

  Manifold(Vec2d normal, std::vector<Vec2d> contactPoints,
           std::variant<std::monostate, const Polygon *, const Circle *>
               referenceBody,
           std::variant<std::monostate, const Polygon *, const Circle *>
               incidentBody,
           float penetration = 0.0f, Vec2d referenceEdgeA = Vec2d(0, 0),
           Vec2d referenceEdgeB = Vec2d(0, 0),
           Vec2d incidentEdgeA = Vec2d(0, 0), Vec2d incidentEdgeB = Vec2d(0, 0))
      : normal(normal), contactPoints(contactPoints),
        referenceBody(referenceBody), incidentBody(incidentBody),
        penetration(penetration), referenceEdgeA(referenceEdgeA),
        referenceEdgeB(referenceEdgeB), incidentEdgeA(incidentEdgeA),
        incidentEdgeB(incidentEdgeB) {}
};

// SAT narrow-phase check between two convex polygons.
MTV checkCollision(const Polygon &body1, const Polygon &body2);

// Sutherland-Hodgman segment clip against a single half-plane defined by
// (linePoint, lineNormal). Returns 0, 1, or 2 surviving points.
std::vector<Vec2d> clipSegmentToLine(Vec2d p1, Vec2d p2, Vec2d linePoint,
                                     Vec2d lineNormal);

// Build the contact manifold (reference face + clipped incident face) from
// an MTV produced by checkCollision().
Manifold generateManifold(const MTV &mtv);

// Sequential-impulse contact resolution: applies a normal impulse (with
// restitution) and a tangential Coulomb-friction impulse at a single contact.
void resolveCollision(Body &bodyA, Body &bodyB, const Vec2d &contactPoint,
                      const Vec2d &normal, float restitution = 0.0f,
                      float friction = 0.5f, float impulseScale = 1.0f);

MTV checkCircleCircleCollision(const Circle &body1, const Circle &body2);
Manifold generateCircleCircleManifold(const MTV &mtv);
void resolveCircleCircleCollision(Circle &circle1, Circle &circle2,
                                  const Vec2d &contactPoint,
                                  const Vec2d &normal,
                                  float restitution = 0.0f,
                                  float friction = 0.5f,
                                  float impulseScale = 1.0f);

MTV checkCirclePolygonCollision(const Circle &circle, const Polygon &polygon);
Manifold generateCirclePolygonManifold(const MTV &mtv);
void resolveCirclePolygonCollision(Circle &circle, Polygon &polygon,
                                   const Vec2d &contactPoint,
                                   const Vec2d &normal,
                                   float restitution = 0.0f,
                                   float friction = 0.5f,
                                   float impulseScale = 1.0f);
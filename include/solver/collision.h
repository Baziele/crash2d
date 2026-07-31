#pragma once

#include "../../include/utils/vec2d.h"
#include "../bodies/body.h"
#include "../solver/projection.h"

#include <vector>

// Penetration slop. Contacts at or below this depth are kept by the manifold
// builder (so resting bodies still get a supporting contact + friction) but
// are NOT pushed apart by the position solver, so resting stacks park at a
// small allowed penetration rather than fighting over-correction jitter.
// Sharing one value here keeps the clipping-retention threshold and the
// position-correction threshold in lock-step (a previous mismatch left a
// 0.01-wide band that was "in contact but never corrected").
//
// Tuned for pixel-unit worlds: at gravity ~980 px/s^2 and 60 Hz, per-step
// velocity is ~0.27 px/step, so a 0.01 px slop is dwarfed by single-step
// penetration. ~0.5 px is ~1-2% of typical body sizes (30-60 px) — wide
// enough to keep both vertices of a resting pentagon in the manifold (so
// friction damps rocking) and to absorb sub-step penetration differences
// without injecting Baumgarte torque, but small enough to be visually
// imperceptible.
inline constexpr float kContactSlop = 0.5f;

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

  // Index (into the reference / incident body's world-vertex ring) of the
  // edge used as the reference / incident face. Used by the persistent
  // arbiter to match contacts across frames even when bodies swap roles.
  // SIZE_MAX means "n/a" (single-contact manifolds like circle-circle).
  std::size_t refFaceIndex = static_cast<std::size_t>(-1);
  std::size_t incFaceIndex = static_cast<std::size_t>(-1);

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

#pragma once

#include "../../include/utils/vec2d.h"
#include "../solver/projection.h"

#include <variant>
#include <vector>

// Value-typed shape primitives stored inline inside a Body. Shapes hold
// local-space geometry only; world-space queries take the owning body's
// transform (center + orientationRad) so a single shape can be reused and
// so composites share one rigid-body state across many shapes.

struct CircleShape {
  float radius = 0.0f;
  Vec2d offset; // body-local offset of the circle's center
};

struct PolygonShape {
  // Body-local vertices, authored relative to the body center.
  std::vector<Vec2d> vertices;
};

using Shape = std::variant<CircleShape, PolygonShape>;

// --- Generic queries (work for any shape kind) ---------------------------

// World-space center of the shape. For a circle this is
// bodyCenter + rotate(offset, orientationRad); for a polygon it is just
// bodyCenter because polygon vertices are authored relative to it.
Vec2d shapeWorldCenter(const Shape &shape, const Vec2d &bodyCenter,
                       float bodyOrientationRad);

// SAT projection of the shape onto a world-space axis.
Projection shapeProject(const Shape &shape, const Vec2d &axis,
                        const Vec2d &bodyCenter, float bodyOrientationRad);

// Point-in-shape test in world space.
bool shapeContainsPoint(const Shape &shape, const Vec2d &worldPoint,
                        const Vec2d &bodyCenter, float bodyOrientationRad);

// --- Polygon-only queries ------------------------------------------------
// Callers dispatch on shape kind first; these assume a PolygonShape.

std::vector<Vec2d> polygonWorldVertices(const PolygonShape &poly,
                                        const Vec2d &bodyCenter,
                                        float bodyOrientationRad);
std::vector<Vec2d> polygonEdgeNormals(const PolygonShape &poly,
                                      const Vec2d &bodyCenter,
                                      float bodyOrientationRad);
Vec2d polygonClosestVertexTo(const PolygonShape &poly, const Vec2d &worldPoint,
                             const Vec2d &bodyCenter,
                             float bodyOrientationRad);

// --- Mass properties (used by Body::finalize) ----------------------------
// All return values in body-local space; inertia is about the body origin.

float shapeArea(const Shape &shape);
Vec2d shapeCentroidLocal(const Shape &shape);
float shapeInertiaAboutOrigin(const Shape &shape, float density);

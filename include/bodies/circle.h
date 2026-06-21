#pragma once

#include "../../include/utils/vec2d.h"
#include "../solver/projection.h"
#include "body.h"

// Thin convenience subclass: a Body with a single CircleShape centred at the
// body origin. radius is kept as a public member for backward compatibility
// with code that reads it directly (e.g. the renderer until Step 6).
class Circle : public Body {
public:
  float radius;

  Circle();
  Circle(Vec2d center, float radius,
         const Properties &bodyProperties = Properties{});

  // Kept for backward compatibility; physics queries go through Body::shapes.
  Projection project(const Vec2d &axis) const;
};

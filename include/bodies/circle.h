#pragma once

#include "../../include/utils/vec2d.h"
#include "../solver/projection.h"
#include "body.h"

class Circle : public Body {
public:
  float radius;
  BodyType TYPE = BodyType::CIRCLE;

  Circle();
  Circle(Vec2d center, float radius,
         const Properties &bodyProperties = Properties{});
  Projection project(const Vec2d &axis) const;
  bool containsPoint(const Vec2d &point) const override;
  float getMomentOfInertia() const override;
  float getInverseMomentOfInertia() const override;
};

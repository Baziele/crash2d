#pragma once

#include "../../include/utils/vec2d.h"
#include "../solver/projection.h"
#include "body.h"
#include <vector>

class Polygon : public Body {
public:
  // Local-space vertices relative to center. World-space vertices are
  // produced on demand by getWorldVertices().
  std::vector<Vec2d> vertices;
  BodyType TYPE = BodyType::POLYGON;

  Polygon();
  Polygon(Vec2d center, int numVertices, float radius,
          const Properties &bodyProperties);
  Polygon(Vec2d center, std::vector<Vec2d> vertices,
          const Properties &bodyProperties);

  std::vector<Vec2d> getWorldVertices() const;
  void setVertices(std::vector<Vec2d> vertices);

  // Outward edge normals of the (world-space) polygon, one per edge, used
  // by the SAT collision check as projection axes.
  std::vector<Vec2d> getEdgeNormals() const;
  Vec2d getClosestVertexTo(const Vec2d &point) const;

  Projection project(const Vec2d &axis) const;
  bool containsPoint(const Vec2d &point) const override;
  float getMomentOfInertia() const override;
  float getInverseMomentOfInertia() const override;
};

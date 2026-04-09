#pragma once

#include "../../include/utils/vec2d.h"
#include "body.h"
#include "../solver/projection.h"
#include <vector>

class Polygon : public Body
{
public:
    // Vec2d center;
    // Vec2d oldCenter;
    // float orientation; // Angle in degrees
    // float oldOrientation;
    std::vector<Vec2d> vertices;
    BodyType TYPE = BodyType::POLYGON;

    Polygon();
    Polygon(Vec2d center, int numVertices, float radius, const Properties &bodyProperties);
    Polygon(Vec2d center, std::vector<Vec2d> vertices, const Properties &bodyProperties);
    std::vector<Vec2d> getVertices() const;
    void setVertices(std::vector<Vec2d> vertices);
    std::vector<Vec2d> getAxis() const;
    Projection project(const Vec2d &axis) const;
    float getMomentOfInertia() const override;
    // void update(float deltaTime);
    // void setVelocity(Vec2d velocity);
    // void setAngularVelocity(float angularVelocity);
};
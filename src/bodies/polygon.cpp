#include "../../include/utils/vec2d.h"
#include "../../include/bodies/polygon.h"
#include "../../include/solver/projection.h"
#include <stdio.h>
#include <cmath>

Polygon::Polygon()
{
    center = Vec2d(0, 0);
    oldCenter = Vec2d(0, 0);
    orientation = 0;
    oldOrientation = 0;
}
Polygon::Polygon(Vec2d center, int numVertices, float radius)
{
    this->center = center;
    oldCenter = center;
    orientation = 0;
    oldOrientation = 0;
    mass = 1.0f;
    // Initialize vertices for a regular polygon
    vertices.resize(numVertices);
    for (int i = 0; i < numVertices; ++i)
    {
        float angle = (2 * M_PI * i) / numVertices;
        vertices[i] = Vec2d(radius * cos(angle), radius * sin(angle));
    }
}

Polygon::Polygon(Vec2d center, std::vector<Vec2d> vertices) : vertices(std::move(vertices))
{
    this->center = center;
    oldCenter = center;
    orientation = 0;
    oldOrientation = 0;
    mass = 1.0f;
}

std::vector<Vec2d> Polygon::getVertices() const
{
    std::vector<Vec2d> worldVertices(vertices.size());
    for (size_t i = 0; i < vertices.size(); ++i)
    {
        // Rotate the vertex by the polygon's orientation and then translate it to world position
        float angleRad = orientation * (M_PI / 180.0f);
        float cosA = cos(angleRad);
        float sinA = sin(angleRad);
        Vec2d rotatedVertex(
            vertices[i].x * cosA - vertices[i].y * sinA,
            vertices[i].x * sinA + vertices[i].y * cosA);
        worldVertices[i] = rotatedVertex + center;
    }
    return worldVertices;
}

void Polygon::setVertices(std::vector<Vec2d> vertices)
{
    this->vertices = std::move(vertices);
}

std::vector<Vec2d> Polygon::getAxis() const
{
    std::vector<Vec2d> axes(vertices.size());
    for (size_t i = 0; i < vertices.size(); ++i)
    {
        Vec2d edge = vertices[(i + 1) % vertices.size()] - vertices[i];
        axes[i] = edge.perpendicular().normalize();
    }
    return axes;
}

Projection Polygon::project(const Vec2d &axis) const
{
    // Implementation for projecting the body onto an axis
    std::vector<Vec2d> worldVertices = getVertices();
    float min = axis.x * worldVertices[0].x + axis.y * worldVertices[0].y;
    float max = min;
    for (size_t i = 1; i < worldVertices.size(); ++i)
    {
        float projection = axis.x * worldVertices[i].x + axis.y * worldVertices[i].y;
        if (projection < min)
        {
            min = projection;
        }
        else if (projection > max)
        {
            max = projection;
        }
    }
    return Projection(min, max);
}

// void Polygon::update(float deltaTime)
// {
//     // Linear Velovity
//     Vec2d velocity = center - oldCenter;
//     oldCenter = center;         // Store the current position as oldCenter for the next update
//     center = center + velocity; // Vec2d(0, 9.81) * deltaTime * deltaTime; // Adding gravity effect
//     printf(" with velocity (%.2f, %.2f)\n", velocity.x, velocity.y);

//     // Angular velocity
//     float angluarAcceleration = orientation - oldOrientation;
//     oldOrientation = orientation;
//     orientation = orientation + angluarAcceleration;
// }

// void Polygon::setVelocity(Vec2d velocity)
// {
//     oldCenter = center - velocity;
// }

// void Polygon::setAngularVelocity(float angularVelocity)
// {
//     oldOrientation = orientation - angularVelocity;
// }
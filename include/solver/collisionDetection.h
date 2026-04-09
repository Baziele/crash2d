#pragma once

#include <vector>
#include "../../include/utils/vec2d.h"
#include "../bodies/polygon.h"
#include <limits>
#include <stdio.h>

class MTV
{
public:
    Vec2d axis;
    float overlap;
    bool isColliding;
    const Polygon *referenceBody;
    const Polygon *incidentBody;
    MTV(Vec2d axis, float overlap) : axis(axis), overlap(overlap), isColliding(true) {};
    MTV(bool isColliding) : axis(Vec2d(0, 0)), overlap(0), isColliding(isColliding) {};
};

inline MTV checkCollision(const Polygon &body1, const Polygon &body2)
{
    MTV result = MTV(false);
    result.overlap = 1000000000;
    std::vector<Vec2d> axes1 = body1.getAxis();
    std::vector<Vec2d> axes2 = body2.getAxis();

    auto processAxis = [&](const Vec2d &rawAxis, const Polygon *refBody, const Polygon *incBody)
    {
        Vec2d axis = rawAxis.normalize();
        Projection p1 = body1.project(axis);
        Projection p2 = body2.project(axis);

        if (!p1.overlaps(p2))
        {
            return false;
        }

        float overlap = p1.getOverlap(p2);
        if (overlap < result.overlap)
        {
            result.overlap = overlap;
            result.axis = axis;
            result.referenceBody = refBody;
            result.incidentBody = incBody;
        }
        return true;
    };

    for (int i = 0; i < axes1.size(); i++)
    {
        if (!processAxis(axes1[i], &body1, &body2))
        {
            return MTV(false);
        }
    }

    for (int i = 0; i < axes2.size(); i++)
    {
        if (!processAxis(axes2[i], &body2, &body1))
        {

            return MTV(false);
        }
    }

    // Ensure normal points from reference to incident.
    if (result.referenceBody && result.incidentBody)
    {
        Vec2d diff = result.incidentBody->center - result.referenceBody->center;
        if (result.axis * diff < 0)
        {
            // Do not swap reference and incident bodies or invert the axis.
            // Swapping bodies disconnects the minimum penetration axis from its source polygon,
            // which breaks reference face selection in the manifold generation step.
            result.axis = result.axis * -1.0f;
            // std::swap(result.referenceBody, result.incidentBody);
        }
    }

    result.isColliding = true;
    return result;
}

// Helper: Clips a line segment (v1, v2) against a line defined by a point and a normal.
// Returns an array of valid points (0, 1, or 2 points).
inline std::vector<Vec2d> clipSegmentToLine(Vec2d p1, Vec2d p2, Vec2d linePoint, Vec2d lineNormal)
{
    std::vector<Vec2d> clippedPoints;

    // Calculate distance from each vertex to the clipping line
    float distance1 = (p1 - linePoint) * lineNormal;
    float distance2 = (p2 - linePoint) * lineNormal;

    // If point is behind the plane (distance <= 0), it's valid
    if (distance1 <= 0)
        clippedPoints.push_back(p1);

    if (distance2 <= 0)
        clippedPoints.push_back(p2);
    // If the points are on opposite sides, calculate the intersection point
    if (distance1 * distance2 < 0)
    {
        float t = distance1 / (distance1 - distance2);
        Vec2d intersection = p1 + (p2 - p1) * t;
        clippedPoints.push_back(intersection);
    }
    return clippedPoints;
}

// Main Manifold Generation Function
// function generateManifold(refFace, incFace)
// {
//     // refFace and incFace contain: { v1, v2, normal }

//     // 1. Calculate side plane normals (perpendicular to the reference face normal)
//     // In 2D, perpendicular to (x, y) is (-y, x) or (y, -x) depending on winding order
//     let sideNormal1 = {x : -refFace.normal.y, y : refFace.normal.x};
//     let sideNormal2 = {x : refFace.normal.y, y : -refFace.normal.x};

//     // 2. Clip incident face against Side Plane 1 (using refFace.v1 as the point)
//     let clip1 = clipSegmentToLine(incFace.v1, incFace.v2, refFace.v1, sideNormal1);

//     if (clip1.length < 2)
//         return []; // Clipping failed, shapes aren't actually touching properly

//     // 3. Clip the result against Side Plane 2 (using refFace.v2 as the point)
//     let clip2 = clipSegmentToLine(clip1[0], clip1[1], refFace.v2, sideNormal2);

//     if (clip2.length < 2)
//         return [];

//     // 4. Clip against the Reference Face itself to find penetration
//     // We want points that are BEHIND the reference face normal (penetrating)
//     // So the normal we pass to clipSegmentToLine is inverted
//     let invRefNormal = {x : -refFace.normal.x, y : -refFace.normal.y};
//     let finalContacts = clipSegmentToLine(clip2[0], clip2[1], refFace.v1, invRefNormal);

//     return finalContacts; // Returns an array of 1 or 2 contact points
// }

class Manifold
{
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

    Manifold(Vec2d normal,
             std::vector<Vec2d> contactPoints,
             const Body *referenceBody,
             const Body *incidentBody,
             float penetration = 0.0f,
             Vec2d referenceEdgeA = Vec2d(0, 0),
             Vec2d referenceEdgeB = Vec2d(0, 0),
             Vec2d incidentEdgeA = Vec2d(0, 0),
             Vec2d incidentEdgeB = Vec2d(0, 0))
        : normal(normal), contactPoints(contactPoints), referenceBody(referenceBody), incidentBody(incidentBody), penetration(penetration),
          referenceEdgeA(referenceEdgeA), referenceEdgeB(referenceEdgeB), incidentEdgeA(incidentEdgeA), incidentEdgeB(incidentEdgeB) {}
};

inline Manifold generateManifold(const MTV &mtv)
{
    Vec2d refNormal = mtv.axis;
    // Vec2d sideNormal1(-refNormal.y, refNormal.x);
    // Vec2d sideNormal2(refNormal.y, -refNormal.x);
    const Polygon *refBody = mtv.referenceBody;
    const Polygon *incBody = mtv.incidentBody;

    // Find the reference face (the edge of the reference body that is most perpendicular to the collision normal)
    std::vector<Vec2d> refVertices = refBody->getVertices();
    int refFaceIndex = 0;
    float maxDot = -1000000000;
    for (int i = 0; i < refVertices.size(); i++)
    {
        Vec2d edge = refVertices[(i + 1) % refVertices.size()] - refVertices[i];
        float dot = (edge.perpendicular() * -1.0f).normalize() * refNormal;
        if (dot > maxDot)
        {
            maxDot = dot;
            refFaceIndex = i;
        }
    }

    Vec2d ref1 = refVertices[refFaceIndex];
    Vec2d ref2 = refVertices[(refFaceIndex + 1) % refVertices.size()];

    // Clip incident face against side planes
    std::vector<Vec2d> incVertices = incBody->getVertices();
    int incFaceIndex = 0;
    float minDot = 100000000;
    for (int i = 0; i < incVertices.size(); i++)
    {
        Vec2d edge = incVertices[(i + 1) % incVertices.size()] - incVertices[i];
        float dot = (edge.perpendicular() * -1.0f).normalize() * refNormal;
        if (dot < minDot)
        {
            minDot = dot;
            incFaceIndex = i;
        }
    }

    Vec2d inc1 = incVertices[incFaceIndex];
    Vec2d inc2 = incVertices[(incFaceIndex + 1) % incVertices.size()];

    Vec2d refEdgeVector = (ref2 - ref1).normalize();

    // Side 1 is at ref1, pointing AWAY from ref2
    Vec2d sideNormal1 = refEdgeVector * -1.0f;
    // Side 2 is at ref2, pointing AWAY from ref1
    Vec2d sideNormal2 = refEdgeVector;

    std::vector<Vec2d> clip1 = clipSegmentToLine(inc1, inc2, ref1, sideNormal1);
    if (clip1.size() < 2)
        return Manifold(Vec2d(0, 0), {}, refBody, incBody); // No contact points, return empty manifold

    std::vector<Vec2d> clip2 = clipSegmentToLine(clip1[0], clip1[1], ref2, sideNormal2);
    if (clip2.size() < 2)
        return Manifold(Vec2d(0, 0), {}, refBody, incBody); // No contact points, return empty manifold

    // clipSegmentToLine keeps points where distance <= 0.
    // Since refNormal points outward from the reference face, penetrating points
    // are logically \"behind\" the face, naturally resulting in a negative distance.
    std::vector<Vec2d> lastContacts = clipSegmentToLine(clip2[0], clip2[1], ref1, refNormal.perpendicular() * -1.0f);

    // Keep points that are behind the reference face (penetrating)
    std::vector<Vec2d> finalContacts;
    for (const Vec2d &pt : lastContacts)
    {
        float distance = (pt - ref2) * refNormal;
        if (distance <= 0.02f) // Allow a small slop for numerical stability
            finalContacts.push_back(pt);
    }

    // printf("axis: (%f, %f), overlap: %f\n", refNormal.x, refNormal.y, mtv.overlap);
    return Manifold(refNormal, finalContacts, refBody, incBody, mtv.overlap, ref1, ref2, inc1, inc2);
}

inline float crossProduct2DVectors(const Vec2d &a, const Vec2d &b)
{
    return a.x * b.y - a.y * b.x;
}

inline Vec2d crossProduct2D(float scalar, const Vec2d &v)
{
    return Vec2d(-scalar * v.y, scalar * v.x);
}

inline void resolveCollision(Body &bodyA, Body &bodyB, const Vec2d &contactPoint, const Vec2d &normal, float restitution = 0.2f)
{
    // 1. Radii from centers to contact point
    Vec2d rA = contactPoint - bodyA.center;
    Vec2d rB = contactPoint - bodyB.center;

    // 2. Velocities at contact
    Vec2d velA = bodyA.center - bodyA.oldCenter;
    Vec2d velB = bodyB.center - bodyB.oldCenter;
    float angA = bodyA.getAngularVelocity();
    float angB = bodyB.getAngularVelocity();

    Vec2d velAtA = velA + crossProduct2D(angA, rA);
    Vec2d velAtB = velB + crossProduct2D(angB, rB);
    Vec2d relativeVelocity = velAtB - velAtA;
    if (relativeVelocity.length() < 0.1)
        restitution = 0.0f; // Prevent small bounces at low velocity

    float velocityAlongNormal = relativeVelocity * normal;
    if (velocityAlongNormal > 0)
        return; // Separating or resting

    if (bodyA.isStatic() && bodyB.isStatic())
        return;

    float invMassA = bodyA.getInverseMass();
    float invMassB = bodyB.getInverseMass();
    float invInertiaA = (1.0f / bodyA.getMomentOfInertia()) * 1; // Simple approximation
    float invInertiaB = (1.0f / bodyB.getMomentOfInertia()) * 1; // Simple approximation
    printf("invMassA: %f, invMassB: %f, invInertiaA: %f, invInertiaB: %f\n", invMassA, invMassB, invInertiaA, invInertiaB);
    float rACrossN = crossProduct2DVectors(rA, normal);
    float rBCrossN = crossProduct2DVectors(rB, normal);

    float denominator = invMassA + invMassB + (rACrossN * rACrossN) * invInertiaA + (rBCrossN * rBCrossN) * invInertiaB;
    if (denominator <= 0.0f)
        return;

    float j = -(1.0f + restitution) * velocityAlongNormal;
    j /= denominator;
    printf("j: %f\n", j);

    Vec2d impulse = normal * j;

    if (invMassA > 0.0f)
    {
        bodyA.setVelocity(velA - impulse * invMassA);
        bodyA.setAngularVelocity(angA - rACrossN * j * invInertiaA);
        // printf("angA: %f, rACrossN: %f, j: %f, invInertiaA: %f\n", angA, rACrossN, j, invInertiaA);
    }

    if (invMassB > 0.0f)
    {
        bodyB.setVelocity(velB + impulse * invMassB);
        bodyB.setAngularVelocity(angB + rBCrossN * j * invInertiaB);
        // print angb rbcrossn j invInertiaB
    }
}

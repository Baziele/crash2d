#include "../../include/solver/collision.h"
#include "../../include/solver/projection.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/polygon.h"
#include "../../include/utils/vec2d.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
// 2D cross of a scalar (z-axis only in 2D) with a vector: (omega z-hat) x v.
inline Vec2d cross(float scalar, const Vec2d &v)
{
    return Vec2d(-scalar * v.y, scalar * v.x);
}

// Outward edge normal in the winding used by Polygon (screen-space CW):
// rotating an edge vector 90 degrees the "right" way gives the outward
// direction.
inline Vec2d outwardEdgeNormal(const Vec2d &edge)
{
    return (edge.perpendicular() * -1.0f).normalize();
}
} // namespace

MTV checkCollision(const Polygon &body1, const Polygon &body2)
{
    MTV result(false);
    result.overlap = std::numeric_limits<float>::max();

    auto processAxis = [&](const Vec2d &rawAxis,
                           const Polygon *refBody,
                           const Polygon *incBody) -> bool
    {
        Vec2d axis = rawAxis.normalize();
        Projection p1 = body1.project(axis);
        Projection p2 = body2.project(axis);

        if (!p1.overlaps(p2))
            return false;

        float overlap = p1.getOverlap(p2);
        if (overlap < result.overlap)
        {
            result.overlap = overlap;
            result.normal = axis;
            result.referenceBody = refBody;
            result.incidentBody = incBody;
        }
        return true;
    };

    std::vector<Vec2d> axes1 = body1.getEdgeNormals();
    for (size_t i = 0; i < axes1.size(); ++i)
    {
        if (!processAxis(axes1[i], &body1, &body2))
            return MTV(false);
    }

    std::vector<Vec2d> axes2 = body2.getEdgeNormals();
    for (size_t i = 0; i < axes2.size(); ++i)
    {
        if (!processAxis(axes2[i], &body2, &body1))
            return MTV(false);
    }

    // Flip so the normal points from reference toward incident. We do NOT
    // swap the body pointers; the reference-body face used for clipping must
    // remain the one that produced the minimum-penetration axis.
    if (result.referenceBody && result.incidentBody)
    {
        Vec2d diff = result.incidentBody->center - result.referenceBody->center;
        if (result.normal.dot(diff) < 0.0f)
            result.normal = result.normal * -1.0f;
    }

    result.isColliding = true;
    return result;
}

std::vector<Vec2d> clipSegmentToLine(Vec2d p1, Vec2d p2, Vec2d linePoint, Vec2d lineNormal)
{
    std::vector<Vec2d> clippedPoints;

    float distance1 = (p1 - linePoint).dot(lineNormal);
    float distance2 = (p2 - linePoint).dot(lineNormal);

    // Keep endpoints lying behind (or on) the plane.
    if (distance1 <= 0.0f)
        clippedPoints.push_back(p1);
    if (distance2 <= 0.0f)
        clippedPoints.push_back(p2);

    // If the endpoints straddle the plane, interpolate the crossing.
    if (distance1 * distance2 < 0.0f)
    {
        float t = distance1 / (distance1 - distance2);
        Vec2d intersection = p1 + (p2 - p1) * t;
        clippedPoints.push_back(intersection);
    }

    return clippedPoints;
}

Manifold generateManifold(const MTV &mtv)
{
    const Vec2d refNormal = mtv.normal;
    const Polygon *refBody = mtv.referenceBody;
    const Polygon *incBody = mtv.incidentBody;

    // 1) Reference face = edge of the reference body whose outward normal is
    //    most aligned with the collision normal.
    std::vector<Vec2d> refVertices = refBody->getWorldVertices();
    size_t refFaceIndex = 0;
    float maxDot = -std::numeric_limits<float>::max();
    for (size_t i = 0; i < refVertices.size(); ++i)
    {
        Vec2d edge = refVertices[(i + 1) % refVertices.size()] - refVertices[i];
        float dot = outwardEdgeNormal(edge).dot(refNormal);
        if (dot > maxDot)
        {
            maxDot = dot;
            refFaceIndex = i;
        }
    }
    Vec2d ref1 = refVertices[refFaceIndex];
    Vec2d ref2 = refVertices[(refFaceIndex + 1) % refVertices.size()];

    // 2) Incident face = edge of the incident body whose outward normal is
    //    the most opposed to the collision normal.
    std::vector<Vec2d> incVertices = incBody->getWorldVertices();
    size_t incFaceIndex = 0;
    float minDot = std::numeric_limits<float>::max();
    for (size_t i = 0; i < incVertices.size(); ++i)
    {
        Vec2d edge = incVertices[(i + 1) % incVertices.size()] - incVertices[i];
        float dot = outwardEdgeNormal(edge).dot(refNormal);
        if (dot < minDot)
        {
            minDot = dot;
            incFaceIndex = i;
        }
    }
    Vec2d inc1 = incVertices[incFaceIndex];
    Vec2d inc2 = incVertices[(incFaceIndex + 1) % incVertices.size()];

    // 3) Clip the incident segment against both side planes of the reference
    //    face (planes perpendicular to the ref edge, at ref1 and ref2).
    Vec2d refEdgeDir = (ref2 - ref1).normalize();
    Vec2d sideNormalAtRef1 = refEdgeDir * -1.0f; // points away from ref2
    Vec2d sideNormalAtRef2 = refEdgeDir;         // points away from ref1

    std::vector<Vec2d> clip1 = clipSegmentToLine(inc1, inc2, ref1, sideNormalAtRef1);
    if (clip1.empty())
        return Manifold(Vec2d(0, 0), {}, refBody, incBody);

    std::vector<Vec2d> clip2;
    if (clip1.size() == 1)
    {
        if ((clip1[0] - ref2).dot(sideNormalAtRef2) <= 0.0f)
            clip2.push_back(clip1[0]);
    }
    else
    {
        clip2 = clipSegmentToLine(clip1[0], clip1[1], ref2, sideNormalAtRef2);
    }
    if (clip2.empty())
        return Manifold(Vec2d(0, 0), {}, refBody, incBody);

    // 4) Final clip against the reference face itself. clipSegmentToLine
    //    keeps points with distance <= 0 along the supplied normal, so we
    //    pass the OUTWARD normal and naturally keep the penetrating points.
    std::vector<Vec2d> lastContacts;
    if (clip2.size() == 1)
    {
        if ((clip2[0] - ref1).dot(refNormal) <= 0.0f)
            lastContacts.push_back(clip2[0]);
    }
    else
    {
        lastContacts = clipSegmentToLine(clip2[0], clip2[1], ref1, refNormal);
    }

    // Small slop so numerically-borderline contacts aren't discarded.
    constexpr float kContactSlop = 0.02f;
    std::vector<Vec2d> finalContacts;
    for (const Vec2d &pt : lastContacts)
    {
        float distance = (pt - ref2).dot(refNormal);
        if (distance <= kContactSlop)
            finalContacts.push_back(pt);
    }

    return Manifold(refNormal, finalContacts, refBody, incBody,
                    mtv.overlap, ref1, ref2, inc1, inc2);
}

void resolveCollision(Body &bodyA, Body &bodyB, const Vec2d &contactPoint,
                      const Vec2d &normal, float restitution, float friction,
                      float impulseScale)
{
    if (bodyA.isStatic() && bodyB.isStatic())
        return;

    // Radii from each center to the contact point.
    const Vec2d rA = contactPoint - bodyA.center;
    const Vec2d rB = contactPoint - bodyB.center;

    const float invMassA = bodyA.getInverseMass();
    const float invMassB = bodyB.getInverseMass();
    auto getInverseInertia = [](const Body &body)
    {
        if (body.isStatic())
            return 0.0f;
        float inertia = body.getMomentOfInertia();
        return (inertia > 0.0f) ? (1.0f / inertia) : 0.0f;
    };
    const float invInertiaA = getInverseInertia(bodyA);
    const float invInertiaB = getInverseInertia(bodyB);

    // --- Normal impulse ---------------------------------------------------
    Vec2d velA = bodyA.getVelocity();
    Vec2d velB = bodyB.getVelocity();
    float angA = bodyA.getAngularVelocityRad();
    float angB = bodyB.getAngularVelocityRad();

    Vec2d velAtA = velA + cross(angA, rA);
    Vec2d velAtB = velB + cross(angB, rB);
    Vec2d relativeVelocity = velAtB - velAtA;
    float velocityAlongNormal = relativeVelocity.dot(normal);
    if (velocityAlongNormal > 0.0f)
        return; // Contacts are separating, no impulse needed.

    float effectiveRestitution = restitution;
    if (std::abs(velocityAlongNormal) < 1.0f)
        effectiveRestitution = 0.0f; // Settle resting contacts.

    const float rACrossN = rA.cross(normal);
    const float rBCrossN = rB.cross(normal);
    const float denominator = invMassA + invMassB
                              + (rACrossN * rACrossN) * invInertiaA
                              + (rBCrossN * rBCrossN) * invInertiaB;
    if (denominator <= 0.0f)
        return;

    float j = -(1.0f + effectiveRestitution) * velocityAlongNormal / denominator;
    j *= impulseScale;
    if (j <= 0.0f)
        return;

    const Vec2d impulse = normal * j;

    if (invMassA > 0.0f)
    {
        bodyA.setVelocity(velA - impulse * invMassA);
        bodyA.setAngularVelocityRad(angA - rACrossN * j * invInertiaA);
    }
    if (invMassB > 0.0f)
    {
        bodyB.setVelocity(velB + impulse * invMassB);
        bodyB.setAngularVelocityRad(angB + rBCrossN * j * invInertiaB);
    }

    // --- Friction impulse (Coulomb) --------------------------------------
    // Recompute the relative velocity after the normal impulse so the tangent
    // direction reflects what is actually sliding.
    velA = bodyA.getVelocity();
    velB = bodyB.getVelocity();
    angA = bodyA.getAngularVelocityRad();
    angB = bodyB.getAngularVelocityRad();
    velAtA = velA + cross(angA, rA);
    velAtB = velB + cross(angB, rB);
    relativeVelocity = velAtB - velAtA;

    Vec2d tangent = relativeVelocity - normal * relativeVelocity.dot(normal);
    float tangentLen = tangent.length();
    if (tangentLen < 1e-6f)
        return;
    tangent = tangent * (1.0f / tangentLen);

    const float rACrossT = rA.cross(tangent);
    const float rBCrossT = rB.cross(tangent);
    const float denomT = invMassA + invMassB
                         + (rACrossT * rACrossT) * invInertiaA
                         + (rBCrossT * rBCrossT) * invInertiaB;
    if (denomT <= 0.0f)
        return;

    float jt = -relativeVelocity.dot(tangent) / denomT;
    jt *= impulseScale;

    // Clamp tangential impulse to the Coulomb friction cone: |jt| <= mu * j.
    const float maxFriction = friction * j;
    jt = std::max(-maxFriction, std::min(jt, maxFriction));

    const Vec2d tangentImpulse = tangent * jt;

    if (invMassA > 0.0f)
    {
        bodyA.setVelocity(velA - tangentImpulse * invMassA);
        bodyA.setAngularVelocityRad(angA - rACrossT * jt * invInertiaA);
    }
    if (invMassB > 0.0f)
    {
        bodyB.setVelocity(velB + tangentImpulse * invMassB);
        bodyB.setAngularVelocityRad(angB + rBCrossT * jt * invInertiaB);
    }
}

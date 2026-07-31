#include "../../include/solver/collision.h"
#include "../../include/utils/vec2d.h"

#include <cmath>
#include <limits>

std::vector<Vec2d> clipSegmentToLine(Vec2d p1, Vec2d p2, Vec2d linePoint,
                                      Vec2d lineNormal) {
  std::vector<Vec2d> clippedPoints;

  float distance1 = (p1 - linePoint).dot(lineNormal);
  float distance2 = (p2 - linePoint).dot(lineNormal);

  // Keep endpoints lying behind (or on) the plane.
  if (distance1 <= 0.0f)
    clippedPoints.push_back(p1);
  if (distance2 <= 0.0f)
    clippedPoints.push_back(p2);

  // If the endpoints straddle the plane, interpolate the crossing.
  if (distance1 * distance2 < 0.0f) {
    float t = distance1 / (distance1 - distance2);
    Vec2d intersection = p1 + (p2 - p1) * t;
    clippedPoints.push_back(intersection);
  }

  return clippedPoints;
}

Manifold generateManifold(const MTV &mtv,
                          const std::vector<Vec2d> &refWorldVerts,
                          const std::vector<Vec2d> &incWorldVerts) {
  const Vec2d refNormal = mtv.normal;
  if (!mtv.referenceBody || !mtv.incidentBody)
    return Manifold(Vec2d(0, 0), {}, nullptr, nullptr);

  // 1) Reference face = edge of the reference body whose outward normal is
  //    most aligned with the collision normal.
  size_t refFaceIndex = 0;
  float maxDot = -std::numeric_limits<float>::max();
  for (size_t i = 0; i < refWorldVerts.size(); ++i) {
    Vec2d edge =
        refWorldVerts[(i + 1) % refWorldVerts.size()] - refWorldVerts[i];
    float dot = edge.inversePerpendicular().dot(refNormal);
    if (dot > maxDot) {
      maxDot = dot;
      refFaceIndex = i;
    }
  }
  Vec2d ref1 = refWorldVerts[refFaceIndex];
  Vec2d ref2 = refWorldVerts[(refFaceIndex + 1) % refWorldVerts.size()];

  // 2) Incident face = edge of the incident body whose outward normal is
  //    the most opposed to the collision normal.
  size_t incFaceIndex = 0;
  float minDot = std::numeric_limits<float>::max();
  for (size_t i = 0; i < incWorldVerts.size(); ++i) {
    Vec2d edge =
        incWorldVerts[(i + 1) % incWorldVerts.size()] - incWorldVerts[i];
    float dot = edge.inversePerpendicular().dot(refNormal);
    if (dot < minDot) {
      minDot = dot;
      incFaceIndex = i;
    }
  }
  Vec2d inc1 = incWorldVerts[incFaceIndex];
  Vec2d inc2 = incWorldVerts[(incFaceIndex + 1) % incWorldVerts.size()];

  // 3) Clip the incident segment against both side planes of the reference
  //    face (planes perpendicular to the ref edge, at ref1 and ref2).
  Vec2d edge = ref2 - ref1;
  if (edge.length() < 1e-6f)
    return Manifold(Vec2d(0, 0), {}, mtv.referenceBody, mtv.incidentBody);

  Vec2d refEdgeDir = edge.normalize();
  Vec2d sideNormalAtRef1 = refEdgeDir * -1.0f; // points away from ref2
  Vec2d sideNormalAtRef2 = refEdgeDir;         // points away from ref1

  std::vector<Vec2d> clip1 =
      clipSegmentToLine(inc1, inc2, ref1, sideNormalAtRef1);
  if (clip1.empty())
    return Manifold(Vec2d(0, 0), {}, mtv.referenceBody, mtv.incidentBody);

  std::vector<Vec2d> clip2;
  if (clip1.size() == 1) {
    if ((clip1[0] - ref2).dot(sideNormalAtRef2) <= 0.0f)
      clip2.push_back(clip1[0]);
  } else {
    clip2 = clipSegmentToLine(clip1[0], clip1[1], ref2, sideNormalAtRef2);
  }
  if (clip2.empty())
    return Manifold(Vec2d(0, 0), {}, mtv.referenceBody, mtv.incidentBody);

  // 4) Final clip against the reference face itself. clipSegmentToLine
  //    keeps points with distance <= 0 along the supplied normal, so we
  //    pass the OUTWARD normal and naturally keep the penetrating points.
  std::vector<Vec2d> lastContacts;
  if (clip2.size() == 1) {
    if ((clip2[0] - ref1).dot(refNormal) <= 0.0f)
      lastContacts.push_back(clip2[0]);
  } else {
    lastContacts = clipSegmentToLine(clip2[0], clip2[1], ref1, refNormal);
  }

  // Small slop so numerically-borderline contacts aren't discarded. Use the
  // shared kContactSlop so retention matches the position-correction threshold.
  std::vector<Vec2d> finalContacts;
  for (const Vec2d &pt : lastContacts) {
    float distance = (pt - ref1).dot(refNormal);
    if (distance <= kContactSlop)
      finalContacts.push_back(pt);
  }

  Manifold m(refNormal, finalContacts, mtv.referenceBody, mtv.incidentBody,
             mtv.overlap, ref1, ref2, inc1, inc2);
  m.refFaceIndex = refFaceIndex;
  m.incFaceIndex = incFaceIndex;
  return m;
}

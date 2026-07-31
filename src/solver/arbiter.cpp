#include "../../include/solver/arbiter.h"
#include "../../include/solver/collision.h"

#include <algorithm>
#include <cmath>
#include <limits>

ArbiterKey::ArbiterKey(Body *a, std::size_t sa, Body *b, std::size_t sb) {
  // Canonicalise body order by pointer so the same shape-pair always maps
  // to the same key regardless of the iteration order that produced it.
  if (a < b) {
    this->a = a;
    this->shapeA = sa;
    this->b = b;
    this->shapeB = sb;
  } else {
    this->a = b;
    this->shapeA = sb;
    this->b = a;
    this->shapeB = sa;
  }
}

bool ArbiterKey::operator<(const ArbiterKey &o) const {
  if (a != o.a) return a < o.a;
  if (b != o.b) return b < o.b;
  if (shapeA != o.shapeA) return shapeA < o.shapeA;
  return shapeB < o.shapeB;
}

bool ArbiterKey::operator==(const ArbiterKey &o) const {
  return a == o.a && b == o.b && shapeA == o.shapeA && shapeB == o.shapeB;
}

Arbiter::Arbiter(Body *a, std::size_t sa, Body *b, std::size_t sb)
    : bodyA(a), bodyB(b), shapeA(sa), shapeB(sb),
      friction(std::sqrt(std::max(0.0f, a->getFriction() * b->getFriction()))) {}

void Arbiter::Update(const std::vector<Contact> &newContacts) {
  // Match each new contact against the previous frame's contacts by feature
  // ID (and, within the same feature, by nearest position). Matched contacts
  // inherit the old accumulated Pn/Pt so the next step can warm-start.
  std::vector<Contact> merged;
  merged.reserve(newContacts.size());

  std::vector<bool> used(contacts.size(), false);

  for (const Contact &nc : newContacts) {
    Contact c = nc;
    int best = -1;
    float bestDist = std::numeric_limits<float>::max();
    for (std::size_t j = 0; j < contacts.size(); ++j) {
      if (used[j])
        continue;
      if (contacts[j].feature != nc.feature)
        continue;
      float d = (contacts[j].position - nc.position).length();
      if (d < bestDist) {
        bestDist = d;
        best = static_cast<int>(j);
      }
    }
    if (best >= 0) {
      used[static_cast<std::size_t>(best)] = true;
      c.Pn = contacts[static_cast<std::size_t>(best)].Pn;
      c.Pt = contacts[static_cast<std::size_t>(best)].Pt;
    }
    merged.push_back(c);
  }

  contacts = std::move(merged);
}

void Arbiter::PreStep() {
  const float invMassA = bodyA->getInverseMass();
  const float invMassB = bodyB->getInverseMass();
  const float invInertiaA = bodyA->getInverseMomentOfInertia();
  const float invInertiaB = bodyB->getInverseMomentOfInertia();
  const float restitution = std::max(bodyA->getRestitution(),
                                      bodyB->getRestitution());

  for (Contact &c : contacts) {
    Vec2d rA = c.position - bodyA->center;
    Vec2d rB = c.position - bodyB->center;

    // Effective normal mass:
    //   1 / (invMassA + invMassB
    //        + invInertiaA * (|rA|^2 - (rA.n)^2) + invInertiaB * (|rB|^2 - (rB.n)^2))
    float rnA = rA.dot(c.normal);
    float rnB = rB.dot(c.normal);
    float kNormal = invMassA + invMassB +
                    invInertiaA * (rA.dot(rA) - rnA * rnA) +
                    invInertiaB * (rB.dot(rB) - rnB * rnB);
    c.massNormal = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;

    // Effective tangent mass, same form along the tangent direction.
    Vec2d tangent = c.normal.perpendicular();
    float rtA = rA.dot(tangent);
    float rtB = rB.dot(tangent);
    float kTangent = invMassA + invMassB +
                     invInertiaA * (rA.dot(rA) - rtA * rtA) +
                     invInertiaB * (rB.dot(rB) - rtB * rtB);
    c.massTangent = kTangent > 0.0f ? 1.0f / kTangent : 0.0f;

    // Baumgarte penetration bias (per-step). Only when penetrating past slop.
    c.bias = -kArbiterBiasFactor *
             std::min(0.0f, c.separation + kContactSlop);

    // Restitution bias: capture the approaching normal velocity at PreStep
    // (before any impulses) and add back e*|v_approach| as a target bounce.
    // Stripped for slow contacts so resting stacks don't micro-bounce.
    Vec2d dv = bodyB->getVelocity() + rB.cross(bodyB->getAngularVelocityRad()) -
               bodyA->getVelocity() - rA.cross(bodyA->getAngularVelocityRad());
    float vn0 = dv.dot(c.normal);
    if (vn0 < -kRestitutionSlop)
      c.restitutionBias = -restitution * vn0;
    else
      c.restitutionBias = 0.0f;

    // Warm-start: re-apply the accumulated normal+tangent impulse so the
    // step starts with the supporting impulse already in the velocities.
    Vec2d P = c.normal * c.Pn + tangent * c.Pt;
    bodyA->setVelocity(bodyA->getVelocity() - P * invMassA);
    bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() -
                                 rA.cross(P) * invInertiaA);
    bodyB->setVelocity(bodyB->getVelocity() + P * invMassB);
    bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() +
                                 rB.cross(P) * invInertiaB);
  }
}

void Arbiter::ApplyImpulse() {
  const float invMassA = bodyA->getInverseMass();
  const float invMassB = bodyB->getInverseMass();
  const float invInertiaA = bodyA->getInverseMomentOfInertia();
  const float invInertiaB = bodyB->getInverseMomentOfInertia();

  for (Contact &c : contacts) {
    Vec2d rA = c.position - bodyA->center;
    Vec2d rB = c.position - bodyB->center;

    // Relative velocity at the contact.
    Vec2d dv = bodyB->getVelocity() + rB.cross(bodyB->getAngularVelocityRad()) -
               bodyA->getVelocity() - rA.cross(bodyA->getAngularVelocityRad());

    // --- Normal impulse with cumulative clamp ---
    float vn = dv.dot(c.normal);
    float dPn = c.massNormal * (-vn + c.bias + c.restitutionBias);

    float Pn0 = c.Pn;
    c.Pn = std::max(Pn0 + dPn, 0.0f);
    dPn = c.Pn - Pn0;

    Vec2d Pn = c.normal * dPn;
    bodyA->setVelocity(bodyA->getVelocity() - Pn * invMassA);
    bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() -
                                 rA.cross(Pn) * invInertiaA);
    bodyB->setVelocity(bodyB->getVelocity() + Pn * invMassB);
    bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() +
                                 rB.cross(Pn) * invInertiaB);

    // --- Friction (tangent) impulse with Coulomb cone clamp ---
    // Recompute relative velocity after the normal impulse so the tangent
    // direction reflects the actual sliding motion.
    dv = bodyB->getVelocity() + rB.cross(bodyB->getAngularVelocityRad()) -
         bodyA->getVelocity() - rA.cross(bodyA->getAngularVelocityRad());

    Vec2d tangent = c.normal.perpendicular();
    float vt = dv.dot(tangent);
    float dPt = c.massTangent * (-vt);

    // Clamp the accumulated tangent impulse to the friction cone, sized by
    // the *accumulated* normal impulse (not just this iteration's delta).
    float maxPt = friction * c.Pn;
    float Pt0 = c.Pt;
    c.Pt = std::max(-maxPt, std::min(Pt0 + dPt, maxPt));
    dPt = c.Pt - Pt0;

    Vec2d Pt = tangent * dPt;
    bodyA->setVelocity(bodyA->getVelocity() - Pt * invMassA);
    bodyA->setAngularVelocityRad(bodyA->getAngularVelocityRad() -
                                 rA.cross(Pt) * invInertiaA);
    bodyB->setVelocity(bodyB->getVelocity() + Pt * invMassB);
    bodyB->setAngularVelocityRad(bodyB->getAngularVelocityRad() +
                                 rB.cross(Pt) * invInertiaB);
  }
}
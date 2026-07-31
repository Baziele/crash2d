#pragma once

#include "../../include/bodies/body.h"
#include "../../include/utils/vec2d.h"
#include "../../include/solver/collision.h"

#include <cstddef>
#include <cstdint>
#include <vector>

// Baumgarte bias factor for the velocity-level penetration correction.
// In per-step velocity units the bias is rate-independent:
//   bias = -kArbiterBiasFactor * min(0, separation + kContactSlop)
// (the per-second form `-kBias * inv_dt * pen` collapses to this once you
// multiply by dt to bring it back into per-step units). A small factor
// (0.2) damps the correction so resting stacks settle without overshoot.
inline constexpr float kArbiterBiasFactor = 0.2f;

// Restitution is suppressed for slow-approaching contacts below this
// per-step normal velocity; otherwise resting stacks jitter from repeated
// micro-bounces. Units: pixels/step (same scale as body.velocity).
inline constexpr float kRestitutionSlop = 1.0f;

// One contact point of a persistent arbiter. Carries accumulated normal
// (`Pn`) and tangent (`Pt`) impulses across frames so the velocity solver
// can warm-start instead of rediscovering the supporting impulse from zero
// each step — the single biggest source of resting-stack jitter before this
// refactor.
struct Contact {
  Vec2d position;    // world-space contact point (snapped onto reference face)
  Vec2d normal;      // unit, oriented from key-body A toward key-body B
  float separation;   // signed distance; negative when penetrating

  // Accumulated impulses, persisted across frames by Arbiter::Update.
  float Pn = 0.0f;    // normal impulse, clamped to >= 0
  float Pt = 0.0f;    // tangent (friction) impulse, |Pt| <= friction * Pn

  // Per-step precomputation (PreStep):
  float massNormal = 0.0f;
  float massTangent = 0.0f;
  float bias = 0.0f;            // Baumgarte penetration bias (per-step units)
  float restitutionBias = 0.0f; // restitution velocity bias (per-step units)

  // Stable identity for matching contacts across frames even when the
  // reference/incident roles swap. Packed as (faceOnKeyA << 16) | faceOnKeyB.
  // 0xFFFFFFFF is used for single-contact manifolds (circle-circle,
  // circle-polygon) which always match themselves.
  uint32_t feature = 0xFFFFFFFFu;
};

// Stable identity for one (bodyA, shapeA, bodyB, shapeB) shape-pair contact
// relationship. Bodies are canonicalised so the lower pointer is `a`, which
// keeps the key (and the contact normal direction) frame-invariant regardless
// of which body happened to be the SAT "reference" this step.
class ArbiterKey {
public:
  Body *a;
  Body *b;
  std::size_t shapeA;
  std::size_t shapeB;

  ArbiterKey(Body *a, std::size_t sa, Body *b, std::size_t sb);
  bool operator<(const ArbiterKey &other) const;
  bool operator==(const ArbiterKey &other) const;
};

// Persistent contact relationship between one shape on body A and one shape
// on body B. Survives across World steps (unlike the old per-step Manifold
// vector) so accumulated normal/friction impulses can be warm-started. The
// sequential-impulse solver calls PreStep once per step (mass/bias setup +
// warm-start injection) and ApplyImpulse N times (Gauss-Seidel iterations).
class Arbiter {
public:
  Body *bodyA;   // key-a (canonical lower pointer)
  Body *bodyB;   // key-b
  std::size_t shapeA;
  std::size_t shapeB;
  float friction; // pair friction: sqrt(muA * muB)

  std::vector<Contact> contacts;

  Arbiter(Body *a, std::size_t sa, Body *b, std::size_t sb);

  // Replace this arbiter's contacts with `newContacts`, preserving accumulated
  // impulses (Pn/Pt) for any new contact whose feature matches an old one.
  // Called once per step from BroadPhase.
  void Update(const std::vector<Contact> &newContacts);

  // Compute effective masses, Baumgarte bias, restitution bias, then apply
  // the warm-start impulse accumulated from prior frames.
  void PreStep();

  // One iteration of sequential impulses: normal impulse with cumulative
  // clamp (Pn >= 0), then Coulomb friction impulse clamped to |Pt| <= mu*Pn
  // using the *accumulated* normal impulse (so static friction scales with
  // the actual contact load, not this iteration's delta).
  void ApplyImpulse();
};
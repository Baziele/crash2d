#pragma once

#include "../../include/utils/vec2d.h"
#include "../bodies/shape.h"

#include <vector>

struct Properties {
  float mass = 1.0f;
  float friction = 0.5f;
  float restitution = 0.0f;
  float drag = 0.01f;
  bool isStatic = false;
  bool isCollidable = true;
};

// Rigid body integrated with per-step semi-implicit Euler. Time is in
// step units (1/60 s default) so `velocity` and `angularVelocity` are
// per-step deltas (not per-second); gravity and impulses are scaled by
// dt^2 within the integrator. This is mathematically equivalent to the
// previous Position-Verlet (center / oldCenter) for free-fall and for
// constraint impulses, but stores velocity as first-class state so the
// sequential-impulse solver / warm-start can read and write it directly
// without going through the position history.
//
// A body owns zero or more Shapes (stored inline as std::variant). Single-shape
// bodies (Circle, Polygon) are thin convenience subclasses; arbitrary composites
// are built by constructing a Body directly and calling addShape() + finalize().
class Body {
public:
  Vec2d center;
  Vec2d velocity;          // per-step linear displacement (center_next - center)

  // Internal orientation is ALWAYS in radians. Degree values exist only as
  // a convenience at the rendering / user-facing boundary.
  float orientationRad;
  float angularVelocity;   // per-step angular displacement (rad/step)

  // Shapes owned by this body, in body-local space. Public so World can
  // iterate them for shape-pair collision dispatch.
  std::vector<Shape> shapes;

  bool colliding = false;

protected:
  float m_mass;
  float m_inertia;
  float m_friction;
  float m_restitution;
  float m_drag;
  bool m_isStatic;
  bool m_isCollidable;

  // Force / torque accumulators. applyForce / applyTorque add to these over a
  // step; update() integrates them once and clears them. Accumulation is what
  // lets several forces (gravity already folded in separately, plus contact
  // and joint reactions applied as forces) compose correctly instead of each
  // caller clobbering the previous one's velocity change.
  Vec2d m_forceAccum;
  float m_torqueAccum;

public:
  Body();
  virtual ~Body() = default;

  // Integrate accumulated forces + gravity into velocity (no position change).
  // Called once at the start of the step, before the constraint solver runs.
  void integrateForces(float deltaTime, Vec2d gravity);

  // Integrate velocity into position. Called once at the end of the step,
  // after the constraint solver has resolved contacts and joints, so that
  // constraint impulses are baked into the new position.
  void integrateVelocities();

  // Combo of integrateForces + integrateVelocities for callers that don't
  // need a solver pass in between (e.g. kinematic preview).
  void update(float deltaTime, Vec2d gravity);

  // Add a shape (by value; moved into internal storage). Call finalize()
  // after all shapes are added to compute mass properties.
  void addShape(Shape shape);

  // Recompute mass, centre of mass, and moment of inertia from the current
  // set of shapes. Shapes are re-centred so the body origin coincides with
  // the centre of mass (required for correct Verlet rotation). body.center
  // is adjusted to keep the world-space appearance unchanged.
  void finalize();

  // Linear velocity (per-step units: center_next - center_now).
  Vec2d getVelocity() const;
  void setVelocity(Vec2d velocity);

  // Angular velocity in radians per step. The unit is encoded in the method
  // name - pick the variant that matches the caller's world.
  float getAngularVelocityRad() const;
  float getAngularVelocityDeg() const;
  void setAngularVelocityRad(float angularVelocityRad);
  void setAngularVelocityDeg(float angularVelocityDeg);

  // Legacy unit-less aliases kept for source compatibility with older
  // callers. Degrees are assumed - prefer the *Rad / *Deg variants above
  // for new code so the unit is unambiguous at the call site.
  float getAngularVelocity() const { return getAngularVelocityDeg(); }
  void setAngularVelocity(float angularVelocityDeg) {
    setAngularVelocityDeg(angularVelocityDeg);
  }

  // Read / write orientation with explicit units. The angular setters zero the
  // per-step angular velocity (consistent with the old Verlet behaviour where
  // setting the orientation also overwrote oldOrientationRad).
  float getOrientationRad() const { return orientationRad; }
  float getOrientationDeg() const;
  void setOrientationRad(float orientationRad);
  void setOrientationDeg(float orientationDeg);

  // Legacy unit-less alias (assumes degrees). Prefer setOrientationDeg /
  // setOrientationRad for new code.
  void setOrientation(float orientationDeg) {
    setOrientationDeg(orientationDeg);
  }

  void applyForce(Vec2d force);
  void applyForce(Vec2d force, Vec2d point);
  void applyTorque(float torque);

  void setMass(float mass);
  float getMass() const { return m_mass; }
  float getInverseMass() const {
    return (m_isStatic || m_mass <= 0.0f) ? 0.0f : 1.0f / m_mass;
  }

  void setColliding(bool colliding) { this->colliding = colliding; }

  float getFriction() const { return m_friction; }
  float getRestitution() const { return m_restitution; }
  float getDrag() const { return m_drag; }
  bool isStatic() const { return m_isStatic; }
  bool isCollidable() const { return m_isCollidable; }

  void setProperties(const Properties &properties);
  void setFriction(float friction) { this->m_friction = friction; }
  void setRestitution(float restitution) { this->m_restitution = restitution; }
  void setDrag(float drag) { this->m_drag = drag; }
  void setStatic(bool isStatic) { m_isStatic = isStatic; }
  void setCollidable(bool isCollidable) { m_isCollidable = isCollidable; }

  // Additive rotation that preserves current angular velocity.
  void rotateRad(float angleRad);
  void rotateDeg(float angleDeg);
  // Convenience alias kept for backwards-compatible call sites; the param
  // name documents the unit.
  void rotate(float angleDeg) { rotateDeg(angleDeg); }

  virtual float getMomentOfInertia() const { return m_inertia; }
  virtual float getInverseMomentOfInertia() const {
    return (m_isStatic || m_inertia <= 0.0f) ? 0.0f : 1.0f / m_inertia;
  }
  virtual bool containsPoint(const Vec2d &point) const;
};

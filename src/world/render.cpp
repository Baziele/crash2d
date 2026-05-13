#include <SFML/Graphics.hpp>
#include <SFML/System/Angle.hpp>

#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/constraints/constraint.h"
#include "../../include/world/render.h"

#include <cmath>
#include <cstddef>
#include <optional>

struct Render::RenderWindow {
  sf::RenderWindow window;

  RenderWindow(int width, int height) {
    sf::ContextSettings settings;
    settings.antiAliasingLevel = 8;
    window.create(sf::VideoMode({static_cast<unsigned int>(width),
                                 static_cast<unsigned int>(height)}),
                  "Crash2D", sf::Style::Default, sf::State::Windowed,
                  settings);
  }
};

Render::Render(int width, int height) {
  window = std::make_unique<RenderWindow>(width, height);
}

Render::~Render() = default;

namespace {
// All values are expressed in engine-step units to match the fixed-step Verlet
// integrator used by World::update (1/60 s per step).
constexpr float kMouseTimeStep = 1.0f / 60.0f;
constexpr float kMouseFrequencyHz = 6.0f;
constexpr float kMouseDampingRatio = 1.0f;
// Max per-step delta velocity the joint can impart at the anchor. A small cap
// here is what prevents the violent reaction when the cursor is yanked far
// from the anchor of a heavy or off-center body.
constexpr float kMouseMaxDeltaPerStep = 8.0f;

bool mouseHitsBody(const Body &body, int mouseX, int mouseY) {
  return body.containsPoint(
      Vec2d(static_cast<float>(mouseX), static_cast<float>(mouseY)));
}

Body *bodyAtIndex(const World &world, int index) {
  if (index < 0 || static_cast<size_t>(index) >= world.bodies.size())
    return nullptr;
  return world.bodies[static_cast<size_t>(index)].get();
}

Vec2d rotatePoint(const Vec2d &point, float angleRad) {
  float cosA = std::cos(angleRad);
  float sinA = std::sin(angleRad);
  return Vec2d(point.x * cosA - point.y * sinA,
               point.x * sinA + point.y * cosA);
}

Vec2d worldToLocal(const Body &body, const Vec2d &worldPoint) {
  return rotatePoint(worldPoint - body.center, -body.orientationRad);
}

Vec2d localToWorld(const Body &body, const Vec2d &localPoint) {
  return body.center + rotatePoint(localPoint, body.orientationRad);
}

void applyMouseJoint(Body &body, const Vec2d &localAnchor,
                     const Vec2d &target) {
  if (body.isStatic())
    return;

  const float invMass = body.getInverseMass();
  if (invMass <= 0.0f)
    return;
  const float invInertia = body.getInverseMomentOfInertia();

  const Vec2d anchor = localToWorld(body, localAnchor);
  const Vec2d radius = anchor - body.center;
  const Vec2d velocity = body.getVelocity();
  const float angularVelocity = body.getAngularVelocityRad();
  const Vec2d anchorVelocity = velocity + radius.cross(angularVelocity);

  // Discrete spring/damper expressed directly in per-step units so it stays
  // consistent with Verlet velocity (which is dx per step, not per second):
  //   delta_v_step = omega^2 * dt^2 * (target - anchor)
  //                  - 2 * zeta * omega * dt * v_anchor_step
  const float dt = kMouseTimeStep;
  const float omega = 2.0f * static_cast<float>(M_PI) * kMouseFrequencyHz;
  const float springCoef = omega * omega * dt * dt;
  const float dampingCoef = 2.0f * kMouseDampingRatio * omega * dt;

  Vec2d desiredDelta =
      (target - anchor) * springCoef - anchorVelocity * dampingCoef;

  const float deltaLength = desiredDelta.length();
  if (deltaLength > kMouseMaxDeltaPerStep)
    desiredDelta = desiredDelta * (kMouseMaxDeltaPerStep / deltaLength);

  // Effective-mass matrix at the anchor:
  //   K = invMass * I + invInertia * [[ry^2, -rx*ry], [-rx*ry, rx^2]]
  // Solve K * j = delta_v to get the impulse that produces the desired
  // anchor velocity change while letting the body rotate freely.
  const float k11 = invMass + radius.y * radius.y * invInertia;
  const float k12 = -radius.x * radius.y * invInertia;
  const float k22 = invMass + radius.x * radius.x * invInertia;
  const float det = k11 * k22 - k12 * k12;
  if (det <= 1e-9f)
    return;
  const float invDet = 1.0f / det;

  Vec2d impulse((k22 * desiredDelta.x - k12 * desiredDelta.y) * invDet,
                (-k12 * desiredDelta.x + k11 * desiredDelta.y) * invDet);

  body.setVelocity(velocity + impulse * invMass);
  if (invInertia > 0.0f)
    body.setAngularVelocityRad(angularVelocity +
                               radius.cross(impulse) * invInertia);
}

void drawLine(sf::RenderWindow &window, const Vec2d &start, const Vec2d &end,
              sf::Color color) {
  sf::Vertex line[] = {
      {{start.x, start.y}, color},
      {{end.x, end.y}, color},
  };
  window.draw(line, 2, sf::PrimitiveType::Lines);
}
} // namespace

void Render::renderWorld(const World &world) const {
  while (const std::optional<sf::Event> optEvent =
             window->window.pollEvent()) {
    const sf::Event &event = *optEvent;
    if (event.is<sf::Event::Closed>()) {
      window->window.close();
    } else if (const auto *pressed =
                   event.getIf<sf::Event::MouseButtonPressed>()) {
      if (pressed->button == sf::Mouse::Button::Left) {
        const sf::Vector2i mousePos = pressed->position;
        dragTarget = Vec2d(static_cast<float>(mousePos.x),
                           static_cast<float>(mousePos.y));
        for (size_t i = 0; i < world.bodies.size(); ++i) {
          const auto &body = world.bodies[i];
          if (!mouseHitsBody(*body, mousePos.x, mousePos.y))
            continue;
          if (body->isStatic())
            continue;
          draggedBodyIndex = static_cast<int>(i);
          dragLocalAnchor = worldToLocal(*body, dragTarget);
          break;
        }
      }
    } else if (const auto *released =
                   event.getIf<sf::Event::MouseButtonReleased>()) {
      if (released->button == sf::Mouse::Button::Left)
        draggedBodyIndex = -1;
    } else if (const auto *moved = event.getIf<sf::Event::MouseMoved>()) {
      if (draggedBodyIndex >= 0) {
        dragTarget = Vec2d(static_cast<float>(moved->position.x),
                           static_cast<float>(moved->position.y));
      }
    } else if (const auto *wheel =
                   event.getIf<sf::Event::MouseWheelScrolled>()) {
      const sf::Vector2i mousePos = wheel->position;
      for (auto const &body : world.bodies) {
        if (!mouseHitsBody(*body, mousePos.x, mousePos.y))
          continue;
        body->setOrientationDeg(body->getOrientationDeg() +
                                wheel->delta * 10.0f);
        break;
      }
    }
  }

  if (draggedBodyIndex >= 0) {
    sf::Vector2i mousePos = sf::Mouse::getPosition(window->window);
    dragTarget = Vec2d(static_cast<float>(mousePos.x),
                       static_cast<float>(mousePos.y));
    Body *draggedBody = bodyAtIndex(world, draggedBodyIndex);
    if (draggedBody)
      applyMouseJoint(*draggedBody, dragLocalAnchor, dragTarget);
    else
      draggedBodyIndex = -1;
  }

  window->window.clear();

  for (auto const &body : world.bodies) {
    if (auto circle = dynamic_cast<Circle const *>(body.get())) {
      sf::CircleShape shape(circle->radius);
      shape.setOrigin({circle->radius, circle->radius});
      shape.setPosition({circle->center.x, circle->center.y});
      shape.setFillColor(sf::Color::Transparent);
      shape.setOutlineColor(circle->colliding ? sf::Color::White
                                              : sf::Color::White);
      shape.setOutlineThickness(-2);
      window->window.draw(shape);

      sf::RectangleShape orientationLine({circle->radius, 2});
      orientationLine.rotate(sf::degrees(circle->getOrientationDeg()));
      orientationLine.setPosition({circle->center.x, circle->center.y});
      orientationLine.setFillColor(sf::Color::White);
      window->window.draw(orientationLine);
    } else if (auto polygon = dynamic_cast<Polygon const *>(body.get())) {
      sf::ConvexShape shape;
      shape.setPointCount(polygon->vertices.size());
      for (size_t j = 0; j < polygon->vertices.size(); ++j) {
        shape.setPoint(
            j, sf::Vector2f(polygon->vertices[j].x + polygon->center.x,
                            polygon->vertices[j].y + polygon->center.y));
      }
      shape.setOrigin({polygon->center.x, polygon->center.y});
      shape.setPosition({polygon->center.x, polygon->center.y});
      shape.rotate(sf::degrees(polygon->getOrientationDeg()));
      shape.setFillColor(sf::Color::Transparent);
      shape.setOutlineColor(polygon->colliding ? sf::Color::White
                                               : sf::Color::White);
      shape.setOutlineThickness(-2);
      window->window.draw(shape);

      // sf::RectangleShape orientationLine({30, 2});
      // orientationLine.rotate(polygon->getOrientationDeg());
      // orientationLine.setPosition({polygon->center.x, polygon->center.y});
      // orientationLine.setFillColor(sf::Color::Red);
      // window->window.draw(orientationLine);
    }
  }

  for (const auto &constraint : world.constraints) {
    if (!constraint->shouldRender)
      continue;

    Vec2d anchorA = constraint->getAnchorA();
    Vec2d anchorB = constraint->getAnchorB();
    sf::Color color = sf::Color(120, 200, 255);
    if (dynamic_cast<const RopeConstraint *>(constraint.get()))
      color = sf::Color(255, 180, 90);
    if (dynamic_cast<const RevoluteConstraint *>(constraint.get()))
      color = sf::Color(180, 255, 120);

    drawLine(window->window, anchorA, anchorB, color);

    sf::CircleShape anchorDot(4);
    anchorDot.setOrigin({4.f, 4.f});
    anchorDot.setFillColor(color);
    anchorDot.setPosition({anchorA.x, anchorA.y});
    window->window.draw(anchorDot);
    anchorDot.setPosition({anchorB.x, anchorB.y});
    window->window.draw(anchorDot);

    if (dynamic_cast<const RevoluteConstraint *>(constraint.get())) {
      Vec2d hinge = (anchorA + anchorB) * 0.5f;
      sf::CircleShape hingeDot(7);
      hingeDot.setOrigin({7.f, 7.f});
      hingeDot.setFillColor(sf::Color::Transparent);
      hingeDot.setOutlineColor(color);
      hingeDot.setOutlineThickness(2);
      hingeDot.setPosition({hinge.x, hinge.y});
      window->window.draw(hingeDot);
    }
  }

  if (draggedBodyIndex >= 0) {
    Body *draggedBody = bodyAtIndex(world, draggedBodyIndex);
    if (draggedBody) {
      Vec2d anchor = localToWorld(*draggedBody, dragLocalAnchor);
      drawLine(window->window, anchor, dragTarget, sf::Color(255, 120, 200));
      sf::CircleShape targetDot(5);
      targetDot.setOrigin({5.f, 5.f});
      targetDot.setFillColor(sf::Color(255, 120, 200));
      targetDot.setPosition({dragTarget.x, dragTarget.y});
      window->window.draw(targetDot);
    }
  }

  // Draw the collision manifolds
  // for (const auto &manifold : world.manifolds) {
  //   for (const auto &contactPoint : manifold.contactPoints) {
  //     sf::CircleShape dot(3);
  //     dot.setOrigin(3, 3);
  //     dot.setPosition(contactPoint.x, contactPoint.y);
  //     dot.setFillColor(sf::Color::Yellow);
  //     window->window.draw(dot);
  //   }

  //   if (std::holds_alternative<std::monostate>(manifold.referenceBody) ||
  //       std::holds_alternative<std::monostate>(manifold.incidentBody))
  //     continue;
  //   if (std::isnan(manifold.normal.x) || std::isnan(manifold.normal.y) ||
  //       manifold.normal.length() < 1e-5f)
  //     continue;

  //   sf::Vertex refEdge[] =
  //   {sf::Vertex(sf::Vector2f(manifold.referenceEdgeA.x,
  //                                                   manifold.referenceEdgeA.y),
  //                                      sf::Color::Green),
  //                           sf::Vertex(sf::Vector2f(manifold.referenceEdgeB.x,
  //                                                   manifold.referenceEdgeB.y),
  //                                      sf::Color::Green)};
  //   window->window.draw(refEdge, 2, sf::Lines);

  //   sf::Vertex incEdge[] = {sf::Vertex(sf::Vector2f(manifold.incidentEdgeA.x,
  //                                                   manifold.incidentEdgeA.y),
  //                                      sf::Color::Cyan),
  //                           sf::Vertex(sf::Vector2f(manifold.incidentEdgeB.x,
  //                                                   manifold.incidentEdgeB.y),
  //                                      sf::Color::Cyan)};
  //   window->window.draw(incEdge, 2, sf::Lines);

  // Separation axis drawn from the midpoint of the reference edge.
  // Vec2d refMid = (manifold.referenceEdgeA + manifold.referenceEdgeB) *
  // 0.5f; Vec2d axis = manifold.normal.normalize(); Vec2d axisEnd = refMid +
  // axis * 100.0f;

  // sf::Vertex axisLine[] = {
  //     sf::Vertex(sf::Vector2f(refMid.x, refMid.y), sf::Color::Red),
  //     sf::Vertex(sf::Vector2f(axisEnd.x, axisEnd.y), sf::Color::Red)};
  // window->window.draw(axisLine, 2, sf::Lines);
  // }
  // for (const auto &manifold : world.circleCircleManifolds) {
  //   for (const auto &contactPoint : manifold.contactPoints) {
  //     sf::CircleShape dot(3);
  //     dot.setOrigin(3, 3);
  //     dot.setPosition(contactPoint.x, contactPoint.y);
  //     dot.setFillColor(sf::Color::Yellow);
  //     window->window.draw(dot);
  //   }
  // }

  window->window.display();
}

bool Render::isWindowOpen() const { return window->window.isOpen(); }

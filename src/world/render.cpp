#include <SFML/Graphics.hpp>

#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include "../../include/world/render.h"

#include <cmath>
#include <cstddef>

struct Render::RenderWindow {
  sf::RenderWindow window;

  RenderWindow(int width, int height) {
    sf::ContextSettings settings;
    settings.antialiasingLevel = 8;
    window.create(sf::VideoMode({static_cast<unsigned int>(width),
                                 static_cast<unsigned int>(height)}),
                  "Crash2D", sf::Style::Default, settings);
  }
};

Render::Render(int width, int height) {
  window = std::make_unique<RenderWindow>(width, height);
}

Render::~Render() = default;

namespace {
bool mouseHitsBody(const Body &body, int mouseX, int mouseY) {
  return body.containsPoint(
      Vec2d(static_cast<float>(mouseX), static_cast<float>(mouseY)));
}

Body *bodyAtIndex(const World &world, int index) {
  if (index < 0 || static_cast<size_t>(index) >= world.bodies.size())
    return nullptr;
  return world.bodies[static_cast<size_t>(index)].get();
}
} // namespace

void Render::renderWorld(const World &world) const {
  sf::Event event;
  while (window->window.pollEvent(event)) {
    if (event.type == sf::Event::Closed) {
      window->window.close();
    } else if (event.type == sf::Event::MouseButtonPressed &&
               event.mouseButton.button == sf::Mouse::Left) {
      sf::Vector2i mousePos = sf::Mouse::getPosition(window->window);
      for (size_t i = 0; i < world.bodies.size(); ++i) {
        const auto &body = world.bodies[i];
        if (!mouseHitsBody(*body, mousePos.x, mousePos.y))
          continue;
        draggedBodyIndex = static_cast<int>(i);
        dragOffset =
            Vec2d(mousePos.x - body->center.x, mousePos.y - body->center.y);
        break;
      }
    } else if (event.type == sf::Event::MouseButtonReleased &&
               event.mouseButton.button == sf::Mouse::Left) {
      draggedBodyIndex = -1;
    } else if (event.type == sf::Event::MouseMoved && draggedBodyIndex >= 0) {
      Body *draggedBody = bodyAtIndex(world, draggedBodyIndex);
      if (!draggedBody) {
        draggedBodyIndex = -1;
        continue;
      }
      draggedBody->center.x = event.mouseMove.x - dragOffset.x;
      draggedBody->center.y = event.mouseMove.y - dragOffset.y;
      // Reset oldCenter so the drag does not inject Verlet velocity.
      draggedBody->oldCenter = draggedBody->center;
    } else if (event.type == sf::Event::MouseWheelScrolled) {
      sf::Vector2i mousePos = sf::Mouse::getPosition(window->window);
      for (auto const &body : world.bodies) {
        if (!mouseHitsBody(*body, mousePos.x, mousePos.y))
          continue;
        // Rotate by 10 degrees per notch, preserving the fact that
        // the body was steady (no implied angular velocity).
        body->setOrientationDeg(body->getOrientationDeg() +
                                event.mouseWheelScroll.delta * 10.0f);
        break;
      }
    }
  }

  window->window.clear();

  for (auto const &body : world.bodies) {
    if (auto circle = dynamic_cast<Circle const *>(body.get())) {
      sf::CircleShape shape(circle->radius);
      shape.setOrigin(circle->radius, circle->radius);
      shape.setPosition(circle->center.x, circle->center.y);
      shape.setFillColor(sf::Color::Transparent);
      shape.setOutlineColor(circle->colliding ? sf::Color::White
                                              : sf::Color::White);
      shape.setOutlineThickness(-2);
      window->window.draw(shape);

      sf::RectangleShape orientationLine({circle->radius, 2});
      orientationLine.rotate(circle->getOrientationDeg());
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
      shape.setOrigin(polygon->center.x, polygon->center.y);
      shape.setPosition(polygon->center.x, polygon->center.y);
      shape.rotate(polygon->getOrientationDeg());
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

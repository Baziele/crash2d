#include <SFML/Graphics.hpp>
#include "../../include/world/render.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
#include <cmath>
#include <stdio.h>
// #include "../../include/world/world.h"

struct Render::RenderWindow
{
    sf::RenderWindow window;

    RenderWindow(int width, int height)
    {
        sf::ContextSettings settings;
        settings.antialiasingLevel = 8; // 8 is usually the sweet spot for smoothness
        window.create(sf::VideoMode({static_cast<unsigned int>(width), static_cast<unsigned int>(height)}), "Crash2D", sf::Style::Default, settings);
    }
};

Render::Render(int width, int height)
{
    window = std::make_unique<RenderWindow>(width, height);
}

Render::~Render() = default;

void Render::renderWorld(const World &world) const
{
    static Body *draggedBody = nullptr;
    static sf::Vector2f dragOffset;
    // Process events
    sf::Event event;
    while (window->window.pollEvent(event))
    {
        if (event.type == sf::Event::Closed)
        {
            window->window.close();
        }
        else if (event.type == sf::Event::MouseButtonPressed && event.mouseButton.button == sf::Mouse::Left)
        {
            sf::Vector2i mousePos = sf::Mouse::getPosition(window->window);
            for (auto const &body : world.Bodies)
            {
                if (auto circle = dynamic_cast<Circle const *>(body.get()))
                {
                    float dx = mousePos.x - circle->center.x;
                    float dy = mousePos.y - circle->center.y;
                    if (dx * dx + dy * dy <= circle->radius * circle->radius)
                    {
                        draggedBody = body.get();
                        dragOffset = sf::Vector2f(dx, dy);
                        break;
                    }
                }
                else if (auto polygon = dynamic_cast<Polygon const *>(body.get()))
                {
                    float dx = mousePos.x - polygon->center.x;
                    float dy = mousePos.y - polygon->center.y;
                    float max_rad_sq = 0;
                    for (auto const &v : polygon->vertices)
                    {
                        float r2 = v.x * v.x + v.y * v.y;
                        if (r2 > max_rad_sq)
                            max_rad_sq = r2;
                    }
                    if (dx * dx + dy * dy <= max_rad_sq)
                    {
                        draggedBody = body.get();
                        dragOffset = sf::Vector2f(dx, dy);
                        break;
                    }
                }
            }
        }
        else if (event.type == sf::Event::MouseButtonReleased && event.mouseButton.button == sf::Mouse::Left)
        {
            draggedBody = nullptr;
        }
        else if (event.type == sf::Event::MouseMoved)
        {
            if (draggedBody)
            {
                draggedBody->center.x = event.mouseMove.x - dragOffset.x;
                draggedBody->center.y = event.mouseMove.y - dragOffset.y;
                draggedBody->oldCenter.x = draggedBody->center.x; // prevent physics velocity building up
                draggedBody->oldCenter.y = draggedBody->center.y;
            }
        }
        else if (event.type == sf::Event::MouseWheelScrolled)
        {
            sf::Vector2i mousePos = sf::Mouse::getPosition(window->window);
            for (auto const &body : world.Bodies)
            {
                bool hovered = false;
                if (auto circle = dynamic_cast<Circle const *>(body.get()))
                {
                    float dx = mousePos.x - circle->center.x;
                    float dy = mousePos.y - circle->center.y;
                    if (dx * dx + dy * dy <= circle->radius * circle->radius)
                        hovered = true;
                }
                else if (auto polygon = dynamic_cast<Polygon const *>(body.get()))
                {
                    float dx = mousePos.x - polygon->center.x;
                    float dy = mousePos.y - polygon->center.y;
                    float max_rad_sq = 0;
                    for (auto const &v : polygon->vertices)
                    {
                        float r2 = v.x * v.x + v.y * v.y;
                        if (r2 > max_rad_sq)
                            max_rad_sq = r2;
                    }
                    if (dx * dx + dy * dy <= max_rad_sq)
                        hovered = true;
                }

                if (hovered)
                {
                    body->orientation += event.mouseWheelScroll.delta * 10.0f; // rotate by 10 deg per notch
                    body->oldOrientation = body->orientation;
                    break;
                }
            }
        }
    };
    // Clear screen
    window->window.clear();

    for (auto const &body : world.Bodies)
    {

        //  auto body = &world.Bodies[i];
        if (auto circle = dynamic_cast<Circle const *>(body.get()))
        {
            sf::CircleShape shape(circle->radius);
            shape.setOrigin(circle->radius, circle->radius); // Set origin to the center of the circle
            shape.setPosition(circle->center.x, circle->center.y);
            shape.setFillColor(sf::Color::Transparent);
            shape.setOutlineColor(sf::Color::White);
            shape.setOutlineThickness(-2);
            window->window.draw(shape);

            sf::RectangleShape line({circle->radius, 2});
            line.rotate(circle->orientation);
            line.setPosition({circle->center.x, circle->center.y});
            line.setFillColor(sf::Color::Red);
            window->window.draw(line);
        }
        else if (auto polygon = dynamic_cast<Polygon const *>(body.get()))
        {
            sf::ConvexShape shape;
            shape.setPointCount(polygon->vertices.size());
            for (size_t j = 0; j < polygon->vertices.size(); ++j)
            {
                shape.setPoint(j, sf::Vector2f(polygon->vertices[j].x + polygon->center.x, polygon->vertices[j].y + polygon->center.y));
            }
            shape.setOrigin(polygon->center.x, polygon->center.y); // Set origin to the center of the polygon
            shape.setPosition(polygon->center.x, polygon->center.y);
            shape.rotate(polygon->orientation);
            shape.setFillColor(sf::Color::Transparent);
            shape.setOutlineColor(sf::Color::White);
            if (polygon->colliding)
            {
                shape.setOutlineColor(sf::Color::Red);
            }
            shape.setOutlineThickness(-2);
            window->window.draw(shape);

            sf::RectangleShape line2({30, 2});
            line2.rotate(polygon->orientation);
            line2.setPosition({polygon->center.x, polygon->center.y});
            line2.setFillColor(sf::Color::Red);
            window->window.draw(line2);
        }
    }

    // Draw manifolds
    for (const auto &manifold : world.manifolds)
    {
        // Contact points
        for (const auto &contactPoint : manifold.contactPoints)
        {
            sf::CircleShape shape(3);
            shape.setOrigin(3, 3);
            shape.setPosition(contactPoint.x, contactPoint.y);
            shape.setFillColor(sf::Color::Yellow);
            window->window.draw(shape);
        }

        if (manifold.referenceBody && manifold.incidentBody)
        {

            if (std::isnan(manifold.normal.x) || std::isnan(manifold.normal.y) || manifold.normal.length() < 1e-5f)
            {

                continue;
            }

            // Reference edge (green)
            sf::Vertex refEdge[] = {
                sf::Vertex(sf::Vector2f(manifold.referenceEdgeA.x, manifold.referenceEdgeA.y), sf::Color::Green),
                sf::Vertex(sf::Vector2f(manifold.referenceEdgeB.x, manifold.referenceEdgeB.y), sf::Color::Green)};
            window->window.draw(refEdge, 2, sf::Lines);

            // Incident edge (cyan)
            sf::Vertex incEdge[] = {
                sf::Vertex(sf::Vector2f(manifold.incidentEdgeA.x, manifold.incidentEdgeA.y), sf::Color::Cyan),
                sf::Vertex(sf::Vector2f(manifold.incidentEdgeB.x, manifold.incidentEdgeB.y), sf::Color::Cyan)};
            window->window.draw(incEdge, 2, sf::Lines);

            // Separation axis (red) from midpoint of reference edge
            Vec2d refMid = (manifold.referenceEdgeA + manifold.referenceEdgeB) * 0.5f;
            Vec2d axis = manifold.normal.normalize();
            Vec2d axisEnd = refMid + axis * 100.0f;

            sf::Vertex axisLine[] = {
                sf::Vertex(sf::Vector2f(refMid.x, refMid.y), sf::Color::Red),
                sf::Vertex(sf::Vector2f(axisEnd.x, axisEnd.y), sf::Color::Red)};
            window->window.draw(axisLine, 2, sf::Lines);

            // Projections to axis for each endpoint of reference/incident edges
            auto drawProjection = [&](const Vec2d &pt, sf::Color color)
            {
                float proj = (pt.x * axis.x + pt.y * axis.y);
                Vec2d projPt = axis * proj;

                sf::CircleShape projDot(3);
                projDot.setOrigin(3, 3);
                projDot.setPosition(projPt.x, projPt.y);
                projDot.setFillColor(color);
                window->window.draw(projDot);

                // Draw connecting line from original point to projection on axis
                sf::Vertex line[] = {
                    sf::Vertex(sf::Vector2f(pt.x, pt.y), color),
                    sf::Vertex(sf::Vector2f(projPt.x, projPt.y), color)};
                window->window.draw(line, 2, sf::Lines);
            };

            // drawProjection(manifold.referenceEdgeA, sf::Color::Green);
            // drawProjection(manifold.referenceEdgeB, sf::Color::Green);
            // drawProjection(manifold.incidentEdgeA, sf::Color::Cyan);
            // drawProjection(manifold.incidentEdgeB, sf::Color::Cyan);
        }
    }

    // printf("body type: %d\n", Body::BodyType::CIRCLE);
    // if (body->TYPE == Body::BodyType::CIRCLE)
    // {
    //     const Circle *circle = dynamic_cast<const Circle *>(body);
    //     if (circle)
    //     {
    //         sf::CircleShape shape(circle->radius);
    //         shape.setOrigin(circle->radius, circle->radius); // Set origin to the center of the circle
    //         shape.setPosition(body->center.x, body->center.y);
    //         shape.setFillColor(sf::Color::Transparent);
    //         shape.setOutlineColor(sf::Color::White);
    //         shape.setOutlineThickness(-2);
    //         window->window.draw(shape);

    //         sf::RectangleShape line({circle->radius, 2});
    //         line.rotate(body->orientation);
    //         line.setPosition({body->center.x, body->center.y});
    //         line.setFillColor(sf::Color::Red);
    //         window->window.draw(line);
    //     }
    // }
    // else if (body->TYPE == Body::BodyType::POLYGON)
    // {
    //     const Polygon *polygon = dynamic_cast<const Polygon *>(body);
    //     if (polygon)
    //     {
    //         sf::ConvexShape shape;
    //         shape.setPointCount(polygon->vertices.size());
    //         for (size_t j = 0; j < polygon->vertices.size(); ++j)
    //         {
    //             shape.setPoint(j, sf::Vector2f(polygon->vertices[j].x, polygon->vertices[j].y));
    //         }
    //         shape.setFillColor(sf::Color::Transparent);
    //         shape.setOutlineColor(sf::Color::White);
    //         shape.setOutlineThickness(-2);
    //         window->window.draw(shape);
    //     }
    // }
    // Update the window (display what has been drawn)
    window->window.display();
}

bool Render::isWindowOpen() const
{
    return window->window.isOpen();
}

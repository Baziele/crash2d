#include <SFML/Graphics.hpp>
#include "../../include/world/render.h"
#include "../../include/bodies/body.h"
#include "../../include/bodies/circle.h"
#include "../../include/bodies/polygon.h"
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
    // Process events
    sf::Event event;
    while (window->window.pollEvent(event))
    {
        if (event.type == sf::Event::Closed)
            window->window.close();
    }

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
        for (const auto &contactPoint : manifold.contactPoints)
        {
            sf::CircleShape shape(3);
            shape.setOrigin(3, 3); // Set origin to the center of the circle
            shape.setPosition(contactPoint.x, contactPoint.y);
            shape.setFillColor(sf::Color::Yellow);
            window->window.draw(shape);
        }
    }

    // Draw collision normal on reference body
    for (const auto &manifold : world.manifolds)
    {
        const Polygon *refBody = manifold.referenceBody;
        Vec2d normalEnd = refBody->center + manifold.normal * 50.0f; // Scale normal for visibility

        sf::Vertex line[] =
            {
                sf::Vertex(sf::Vector2f(refBody->center.x, refBody->center.y), sf::Color::Green),
                sf::Vertex(sf::Vector2f(normalEnd.x, normalEnd.y), sf::Color::Green)};

        window->window.draw(line, 2, sf::Lines);
        printf("Normal: (%f, %f)\n", manifold.normal.x, manifold.normal.y);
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

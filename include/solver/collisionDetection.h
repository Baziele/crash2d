#include <vector>
#include "../../include/utils/vec2d.h"
#include "../bodies/polygon.h"

bool checkCollision(const Polygon &body1, const Polygon &body2)
{
    std::vector<Vec2d> axes1 = body1.getAxis();
    std::vector<Vec2d> axes2 = body2.getAxis();
    for (int i = 0; i < axes1.size(); i++)
    {
        Vec2d axis = axes1[i];
        Projection p1 = body1.project(axis);
        Projection p2 = body2.project(axis);
        if (!p1.overlaps(p2))
        {
            return false;
        }
    }

    for (int i = 0; i < axes2.size(); i++)
    {
        Vec2d axis = axes2[i];
        Projection p1 = body1.project(axis);
        Projection p2 = body2.project(axis);
        if (!p1.overlaps(p2))
        {
            return false;
        }
    }
    return true;
}

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoSupportPolygon.h"
#include "DQ_MujocoCenterOfMass.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace DQ_robotics_extensions
{

namespace
{
constexpr mjtNum MIN_NORMAL_Z = 0.5;           // cos(60 degrees)
constexpr mjtNum MIN_WEIGHT_FRACTION = 0.01;
constexpr mjtNum TOLERANCE = 1e-6;             // in meters, for repeated and collinear points

/// The z component of cross(b - a, c - a): positive if a, b, c turn counterclockwise, seen from above
mjtNum turn(const Point& a, const Point& b, const mjtNum* c)
{
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

mjtNum horizontal_distance(const Point& a, const Point& b)
{
    return std::hypot(b[0] - a[0], b[1] - a[1]);
}

/// The horizontal distance from p to the segment from a to b
mjtNum distance_to_segment(const Point& a, const Point& b, const mjtNum p[3])
{
    const mjtNum x = b[0] - a[0], y = b[1] - a[1], squared_length = x * x + y * y;
    const mjtNum t = squared_length > 0
                         ? std::clamp(((p[0] - a[0]) * x + (p[1] - a[1]) * y) / squared_length, mjtNum(0), mjtNum(1))
                         : 0;
    return std::hypot(p[0] - a[0] - t * x, p[1] - a[1] - t * y);
}

/// Andrew's monotone chain
std::vector<Point> convex_hull(std::vector<Point> points)
{
    if (points.size() < 2)
        return points;
    // Points with the same x, except for rounding errors, are sorted by y: in another order, the chain
    // would go back over an edge and drop its corner
    std::sort(points.begin(), points.end());
    for (std::size_t i = 1; i < points.size(); i++)
        if (points[i][0] - points[i - 1][0] < TOLERANCE)
            points[i][0] = points[i - 1][0];
    std::sort(points.begin(), points.end());
    std::vector<Point> hull;
    auto add_chain = [&hull](auto begin, auto end) {
        const std::size_t start = hull.size();
        for (auto p = begin; p != end; ++p)
        {
            while (hull.size() >= start + 2
                   && turn(hull[hull.size() - 2], hull.back(), p->data())
                          <= TOLERANCE * horizontal_distance(hull[hull.size() - 2], *p))
                hull.pop_back();
            hull.push_back(*p);
        }
        hull.pop_back();  // the first point of the other chain
    };
    add_chain(points.begin(), points.end());
    add_chain(points.rbegin(), points.rend());
    if (hull.size() == 2 && horizontal_distance(hull[0], hull[1]) < TOLERANCE)
        hull.pop_back();
    return hull;
}
}  // namespace

std::vector<Point> support_polygon(const mjModel* m, const std::vector<BodyContact>& contacts, const int& body)
{
    // The contacts that hold the body from below: the surface of another one pushes it up
    struct Support
    {
        int body;      // the one that is held, e.g., a foot
        Point point;   // on the surface of the other one
    };
    std::vector<Support> supports;
    std::map<int, mjtNum> forces;  // normal forces, by body
    for (const BodyContact& contact : contacts)
    {
        if (std::abs(contact.normal[2]) < MIN_NORMAL_Z)
            continue;
        // The normal points from bodies[0] to bodies[1]: the one above is held
        const int above = contact.normal[2] > 0 ? 1 : 0;
        const int held = contact.bodies[above], other = contact.bodies[1 - above];
        if (held < 0 || !is_attached_to(m, held, body))
            continue;
        if (other >= 0 && m->body_rootid[other] == m->body_rootid[body])
            continue;  // the robot with itself
        Support& support = supports.emplace_back();
        support.body = held;
        // The point of the contact is in the middle of the penetration
        const mjtNum to_surface = (above == 1 ? -0.5 : 0.5) * contact.distance;
        mju_addScl3(support.point.data(), contact.point.data(), contact.normal.data(), to_surface);
        forces[held] += mju_dot3(contact.force.data(), contact.normal.data());
    }

    const mjtNum min_force = MIN_WEIGHT_FRACTION * m->body_subtreemass[body] * mju_norm3(m->opt.gravity);
    std::vector<Point> points;
    for (const Support& support : supports)
        if (forces[support.body] > min_force)
            points.push_back(support.point);
    return convex_hull(std::move(points));
}

double stability_margin(const std::vector<Point>& polygon, const mjtNum point[3])
{
    double distance = std::numeric_limits<double>::infinity();
    bool inside = polygon.size() > 2;
    for (std::size_t i = 0; i < polygon.size(); i++)
    {
        const Point& a = polygon[i];
        const Point& b = polygon[(i + 1) % polygon.size()];
        distance = std::min<double>(distance, distance_to_segment(a, b, point));
        inside = inside && turn(a, b, point) >= 0;
    }
    return inside ? distance : -distance;
}

void draw_support_polygons(const mjvScene& scn, const std::vector<SupportPolygonMarker>& markers)
{
    if (markers.empty())
        return;
    draw_over_scene(scn, [&markers](const double& factor) {
        for (const SupportPolygonMarker& marker : markers)
        {
            auto color = [&](const double& alpha) {
                if (marker.stable)
                    glColor4d(0.1, 0.8, 0.35, factor * alpha);
                else
                    glColor4d(0.95, 0.2, 0.15, factor * alpha);
            };
            auto draw = [&marker](const GLenum& mode) {
                glBegin(mode);
                for (const Point& p : marker.vertices)
                    glVertex3d(p[0], p[1], p[2] + 0.001);  // just above the ground
                glEnd();
            };
            color(marker.opacity);
            draw(GL_TRIANGLE_FAN);  // nothing with fewer than three vertices
            color(1.0);
            glLineWidth(3.0f);
            draw(GL_LINE_LOOP);
            // The vertices, which are all there is with a single one
            glPointSize(8.0f);
            glEnable(GL_POINT_SMOOTH);
            draw(GL_POINTS);
        }
    });
}

}  // namespace DQ_robotics_extensions

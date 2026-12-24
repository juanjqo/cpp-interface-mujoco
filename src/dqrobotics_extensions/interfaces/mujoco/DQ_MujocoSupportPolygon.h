/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include <mujoco/mujoco.h>
#include <array>
#include <vector>

namespace DQ_robotics_extensions
{

using Point = std::array<mjtNum, 3>;

/**
 * @brief A contact that holds a body from below: the surface of another one pushes it up.
 */
struct SupportContact
{
    int body;        // the one that is held
    int other_root;  // the root body of the other one (0: the world, -1: a flex)
    mjtNum force;    // normal force, in N
    Point point;     // on the surface of the other one, in the world
};

/**
 * @brief find_support_contacts writes the contacts whose normal is at most 60 degrees from the vertical.
 *        The others (e.g., a hand on a wall) do not support a body from below.
 */
void find_support_contacts(const mjModel* m, const mjData* d, std::vector<SupportContact>& contacts);

/**
 * @brief support_polygon returns the convex hull, seen from above, of the contacts of a body and everything
 *        attached below it with the environment, i.e., with anything that is not of the same robot.
 * @return The vertices, counterclockwise from above: two if the support is a line, one if it is a point, and
 *         none in the air.
 *
 * A body (e.g., a foot) that carries less than 1% of the weight is ignored, so that the polygon does not
 * flicker when a foot grazes the ground. The limit is for the whole foot: when the robot leans, the points
 * of the sole with little force are still part of the polygon.
 */
std::vector<Point> support_polygon(const mjModel* m, const std::vector<SupportContact>& contacts, const int& body);

/**
 * @brief stability_margin returns the horizontal distance from a point to the border of a polygon: positive
 *        inside, negative outside, and -infinity if there is no polygon.
 */
double stability_margin(const std::vector<Point>& polygon, const mjtNum point[3]);

/**
 * @brief A support polygon as the viewer draws it: green if the center of mass is above it, or red.
 */
struct SupportPolygonMarker
{
    std::vector<Point> vertices;
    double opacity;  // of the area; its border is opaque
    bool stable;
};

/**
 * @brief draw_support_polygons draws the markers on the scene, as draw_centers_of_mass().
 */
void draw_support_polygons(const mjvScene& scn, const std::vector<SupportPolygonMarker>& markers);

}  // namespace DQ_robotics_extensions

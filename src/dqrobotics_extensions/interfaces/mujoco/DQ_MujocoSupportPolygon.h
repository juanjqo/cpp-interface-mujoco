/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include "DQ_MujocoContacts.h"
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief support_polygon returns the convex hull, seen from above, of the contacts of a body and everything
 *        attached below it with the environment, i.e., with anything that is not of the same robot.
 * @param contacts All those of the scene (see find_contacts()). Only those whose normal is at most 60 degrees
 *        from the vertical count: the others (e.g., a hand on a wall) do not support a body from below.
 * @return The vertices, counterclockwise from above: two if the support is a line, one if it is a point, and
 *         none in the air.
 *
 * A body (e.g., a foot) that carries less than 1% of the weight is ignored, so that the polygon does not
 * flicker when a foot grazes the ground. The limit is for the whole foot: when the robot leans, the points
 * of the sole with little force are still part of the polygon.
 */
std::vector<Point> support_polygon(const mjModel* m, const std::vector<BodyContact>& contacts, const int& body);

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

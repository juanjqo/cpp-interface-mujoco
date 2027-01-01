/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): where what is being moved is, over the floor (Simulator::VIEW_OPTION::MOVE_GUIDE).

#pragma once
#include "CameraWires.h"
#include <functional>

namespace mujoco_stage
{

/// What the handles of Move drag in the GUI
struct MovedElement
{
    int type = mjOBJ_UNKNOWN;  // mjOBJ_BODY, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_JOINT or mjOBJ_GEOM
    int id = -1;
    // Of a joint or a geometry, which only change in the model when they are released: where it is now in the world, and how far
    // it is from its place in the model
    mjtNum pos[3] = {0, 0, 0};
    mjtNum shift[3] = {0, 0, 0};
};

struct MoveGuide
{
    mjtNum point[3];   // the origin of what is moved
    mjtNum ground[3];  // the point below it, on the first surface
    mjtNum normal[3];  // of that surface
    double height;     // from the surface to the lowest point of what is moved (negative: it is lower)
};

/**
 * @brief find_move_guide finds the first surface below something that is moved, among the geometries that collide, without its own.
 * @param d With the poses of the geometries.
 * @param floor_height That of the plane where the guide ends if there is nothing below.
 * @param is_hidden Whether a body is not drawn. Its geometries do not count.
 * @return false if nothing is moved, or it no longer exists.
 *
 * The lowest point of a body is that of its geometries that collide, with those of the bodies that it carries, or of all of them if none
 * does: the height is 0 when it rests on the surface. That of the elements without a size is their origin.
 */
bool find_move_guide(const mjModel* m, const mjData* d, const MovedElement& element, const double& floor_height,
                     const std::function<bool(const int& body)>& is_hidden, MoveGuide& guide);

/**
 * @brief move_guide_wires returns the lines of a guide: a vertical dashed line, and a circle on the surface. The dashes and the circle
 *        have the same size in the view, near and far.
 * @param eye That of the view (see mjv_averageCamera()).
 */
std::vector<WireStrip> move_guide_wires(const MoveGuide& guide, const mjvGLCamera& eye);

}  // namespace mujoco_stage

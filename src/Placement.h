/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): where an object is placed when it is dropped on the 3D view.

#pragma once
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/**
 * @brief ray_of_view finds the ray of a point of the 3D view.
 * @param relx, rely The point relative to the view, from its bottom-left corner.
 * @param start, ray The result. The ray is a unit vector.
 */
void ray_of_view(const mjvScene& scene, const double& relx, const double& rely, const double& aspect_ratio, mjtNum start[3],
                 mjtNum ray[3]);

/**
 * @brief depth_of_view finds how far is what is seen in a point of the 3D view, along the direction of the view, so that a drag of the camera
 *        moves it with the cursor. If there is nothing, e.g., the sky, it is the nearest of what is seen around it.
 * @param target The distance to the target of the camera.
 * @return At most the size of the scene, or target if it is farther: with the floor at the horizon, the camera would go too far.
 */
double depth_of_view(const mjModel* m, const mjData* d, const mjtByte* geomgroup, const mjvScene& scene, const double& relx,
                     const double& rely, const double& aspect_ratio, const double& target);

/**
 * @brief place_on_scene finds where to put an object so that it rests on what a ray hits: a geometry of the scene, or the ground
 *        (z = 0) if there is none. On a wall, or on the side of another object, it is put in front of it, on what is below.
 * @param geomgroup The groups of geometries that are seen (mjNGROUP values).
 * @param low, high The box around the object, from its origin.
 * @param pos The result: the origin of the object.
 * @return false if the ray hits nothing, e.g., the sky.
 */
bool place_on_scene(const mjModel* m, const mjData* d, const mjtByte* geomgroup, const mjtNum start[3], const mjtNum ray[3],
                    const mjtNum low[3], const mjtNum high[3], mjtNum pos[3]);

}  // namespace mujoco_stage

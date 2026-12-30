/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the distance from which the view draws the objects.

#pragma once
#include <algorithm>
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/**
 * @brief fit_near_plane brings the near plane closer when the camera of the view looks at something near, so that it is not cut.
 *
 * What is nearer than this plane is not drawn. MuJoCo puts it at a fraction of the size of the scene (<map znear> * <statistic
 * extent>): at 20 cm in a room, where the user can look at a small object from 10 cm. Here it is also at most at a fraction of the
 * distance to the point that the camera looks at. It is not always that near, because the depths of what is far would not be
 * precise enough, and one surface would be seen through another. Nor is it nearer than 1 cm (that of MuJoCo in a scene of 1 m):
 * MuJoCo also uses it for the shadows of the spotlights, which would separate from the objects, above all on macOS.
 *
 * It has no effect on the cameras of the model, whose images are those of their sensors. MuJoCo puts the eye of an orthographic view
 * behind the whole model, so that nothing is cut: it stays there, unless the scene has walls around it, which would hide everything.
 * Then the eye is where it would be in perspective.
 * @param view The camera to draw with, made from camera.
 * @param has_walls Whether there is an environment in the scene (see has_environment()).
 */
inline void fit_near_plane(mjvGLCamera& view, const mjvCamera& camera, const bool& has_walls)
{
    constexpr double FRACTION = 0.02, NEAREST = 0.01;  // the second one in meters
    if ((camera.type != mjCAMERA_FREE && camera.type != mjCAMERA_TRACKING) || (view.orthographic && !has_walls) || view.frustum_near <= 0)
        return;
    if (view.orthographic)
        for (int k = 0; k < 3; k++)
            view.pos[k] = static_cast<float>(camera.lookat[k] - camera.distance*view.forward[k]);
    const float near_plane = static_cast<float>(std::max(FRACTION*camera.distance, NEAREST));
    if (near_plane >= view.frustum_near)
        return;
    // In perspective, the other sides are measured on this plane: the field of view does not change
    const float scale = view.orthographic ? 1 : near_plane/view.frustum_near;
    for (float* side : {&view.frustum_center, &view.frustum_width, &view.frustum_bottom, &view.frustum_top})
        *side *= scale;
    view.frustum_near = near_plane;
}

/**
 * @brief fit_near_plane does the same in a scene that mjv_updateScene() just made.
 *
 * MuJoCo starts the shadows of a directional light at this distance from the light, so they would change with the zoom. The light
 * is moved to start them at the same place: only its direction matters for the rest.
 */
inline void fit_near_plane(mjvScene& scene, const mjvCamera& camera, const bool& has_walls)
{
    const float before = scene.camera[0].frustum_near;
    for (mjvGLCamera& eye : scene.camera)
        fit_near_plane(eye, camera, has_walls);
    const float moved = before - scene.camera[0].frustum_near;
    for (int i = 0; i < scene.nlight; i++)
        if (scene.lights[i].type == mjLIGHT_DIRECTIONAL)
            for (int k = 0; k < 3; k++)
                scene.lights[i].pos[k] += moved*scene.lights[i].dir[k];
}

}  // namespace mujoco_stage

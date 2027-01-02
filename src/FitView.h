/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): from where an object is seen whole (see Simulator::fit_view()).

#pragma once
#include <array>
#include <set>
#include <vector>
#include "BodyLayers.h"
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/**
 * @brief The poses that are needed to know where the objects are. They are copied from the state of the simulation, which then
 *        goes on while the vertices of the meshes are read.
 */
struct ScenePoses
{
    std::vector<mjtNum> geom_xpos, geom_xmat, flexvert_xpos, site_xpos, site_xmat, cam_xpos, light_xpos, xpos;

    ScenePoses(const mjModel* m, const mjData* d);
};

/**
 * @brief What is seen whole: points that enclose it, and the point that the camera looks at.
 */
struct FitTarget
{
    std::vector<std::array<mjtNum, 3>> points;
    mjtNum center[3] = {0, 0, 0};
    double interior = 0;  ///< not 0: it is an environment, which is seen from the inside, at this distance from its center
};

/// The bodies that are an environment (the light of each one is an image), without what they carry
std::set<int> find_environments(const mjModel* m);

/// Whether the scene has an environment, e.g., a laboratory, with walls around the rest
bool has_environment(const mjModel* m);

/**
 * @brief find_fit_target finds what to fit in the view.
 * @param type, id A body (with all that hangs from it), a geometry, a site, a camera or a light. mjOBJ_UNKNOWN: the whole
 *        scene, without the floors, nor the environments if there is something else.
 * @param geomgroup The groups of geometries that are seen (mjNGROUP values). If all those of the object are hidden, they count.
 * @param hidden The bodies that are not seen, which do not count for the whole scene, unless there is nothing else.
 * @return false if there is nothing to fit, e.g., a floor alone.
 */
bool find_fit_target(const mjModel* m, const ScenePoses& poses, const mjtObj& type, const int& id, const mjtByte* geomgroup,
                     const HiddenBodies& hidden, FitTarget& target, bool visible_only = false);

/**
 * @brief fit_distance returns how far from a point must be the camera that looks at it, so that others are seen.
 * @param camera Its azimuth, elevation and orthographic are used.
 * @param lookat The point that it looks at.
 * @param fovy The vertical field of view, in degrees.
 * @param aspect_ratio Of the view: its width divided by its height.
 */
double fit_distance(const std::vector<std::array<mjtNum, 3>>& points, const mjvCamera& camera, const mjtNum lookat[3],
                    const double& fovy, const double& aspect_ratio);

/**
 * @brief stay_inside returns a distance with which the camera does not go through a wall of an environment, behind which nothing
 *        would be seen. If the wall is too near to see the object from it (less than half of distance), it returns distance.
 */
double stay_inside(const mjModel* m, const ScenePoses& poses, const mjvCamera& camera, const mjtNum lookat[3],
                   const double& distance);

/**
 * @brief A camera of the model that sees the same as a view: its pose in the world (it looks along its -z axis), its vertical field of view
 *        in degrees, and the size of its images in pixels.
 */
struct ViewCamera
{
    mjtNum pos[3], quat[4];
    double fovy;
    int width, height;
};

/**
 * @brief camera_of_view returns the camera that sees the same as the window. The one of an orthographic view is in perspective, and sees the
 *        same height at the point that the view looks at: MuJoCo puts the eye of that view behind the whole model.
 * @param eye That of the view (see mjv_averageCamera()).
 * @param view The camera of the window.
 * @param width, height The size of the view, in any unit. The images of the camera have its shape, with 640 pixels on their longest side.
 */
ViewCamera camera_of_view(const mjvGLCamera& eye, const mjvCamera& view, const double& width, const double& height);

}  // namespace mujoco_stage

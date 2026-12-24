/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once
#include "mujoco/mujoco.h"
#include <functional>
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief A center of mass as the viewer draws it: a sphere with a chess pattern and, if it is
 *        projected, a vertical line to the ground, with a disc where it lands.
 */
struct CenterOfMassMarker
{
    mjtNum position[3];
    double radius;
    double opacity;
    bool projected;
    double projection_radius;  // of the disc
    mjtNum ground[3];  // the projection, and the normal of the surface there
    mjtNum normal[3];
};

/**
 * @brief project_on_ground finds the first surface below a point, without those of the robot itself.
 * @param root The root body of the robot (m->body_rootid): the geoms of its whole tree are ignored.
 *
 * The geoms that do not collide are ignored too (e.g., the handles of the frames). If there is no
 * surface below, the projection is on the plane z = 0.
 */
void project_on_ground(const mjModel* m, const mjData* d, const int& root, const mjtNum point[3],
                       mjtNum ground[3], mjtNum normal[3]);

/**
 * @brief draw_over_scene draws markers on the scene that mjr_render() just drew, with OpenGL:
 *        mjr_render() leaves the matrices of the camera loaded, and the depth buffer of the scene.
 * @param draw Draws the markers, with their opacity multiplied by factor. It is called twice: for their
 *        parts behind the scene, fainter, and for the visible ones.
 */
void draw_over_scene(const mjvScene& scn, const std::function<void(const double& factor)>& draw);

/**
 * @brief draw_centers_of_mass draws the markers with draw_over_scene().
 *
 * The center of mass is usually inside the robot, so the parts of a marker behind the scene are
 * drawn too, but fainter.
 */
void draw_centers_of_mass(const mjvScene& scn, const std::vector<CenterOfMassMarker>& markers);

}  // namespace DQ_robotics_extensions

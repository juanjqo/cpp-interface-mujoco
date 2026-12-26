/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


#pragma once
#include "mujoco/mujoco.h"
#include "dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h"

namespace DQ_robotics_extensions
{

/**
 * @brief Where MuJoCo has an option of DQ_MujocoInterface::set_view_option(): in the flags of mjvScene (an effect of the
 *        rendering) or in those of mjvOption. index is -1 if it is not of MuJoCo.
 */
struct ViewFlag
{
    bool is_effect = false;
    int index = -1;
};
ViewFlag view_flag(const DQ_MujocoInterface::VIEW_OPTION& option);

/**
 * @brief view_mode_options returns the options to draw the scene in a mode (DQ_MujocoInterface::set_view_mode()),
 *        given those of the window. In COLLISION, all the groups of geometries are drawn, since models usually hide
 *        their collision geometries in one of them, and the meshes are their convex hulls.
 */
mjvOption view_mode_options(const DQ_MujocoInterface::VIEW_MODE& mode, const mjvOption& options);

/**
 * @brief apply_view_mode changes the geometries of a scene that mjv_updateScene() just made with
 *        view_mode_options(): their colors in DYNAMIC, and which ones are drawn in COLLISION. The rest of the
 *        scene (frames, contacts, labels, ...) stays the same.
 */
void apply_view_mode(const DQ_MujocoInterface::VIEW_MODE& mode, const mjModel* m, const mjData* d,
                     const mjvOption& options, mjvScene& scn);

/**
 * @brief draw_image draws an image (RGB, with the rows from bottom to top) over what is drawn in a rectangle of the window,
 *        which it fills, without changing its depth. The matrices of the camera are kept.
 */
void draw_image(const mjrRect& rect, const int& width, const int& height, const unsigned char* rgb);

/**
 * @brief draw_labels draws the labels of a scene, as mjr_render() does. It must have drawn the scene before in that rectangle,
 *        since the matrices of the camera are those that it leaves.
 */
void draw_labels(const mjrRect& rect, const mjvScene& scn, const mjrContext& con);

}  // namespace DQ_robotics_extensions

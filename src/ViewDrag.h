/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): how a drag of the mouse moves the camera of the window.

#pragma once
#include "mujoco/mujoco.h"
#include <cmath>

namespace mujoco_stage
{

/// The buttons over the 3D view that move the camera while they are held, as those of Blender
enum class VIEW_BUTTON { NONE, ZOOM, MOVE, ROTATE };

/**
 * @brief ViewDrag is what a movement of the mouse does with the camera (see drag_view()).
 */
struct ViewDrag
{
    mjtMouse action = mjMOUSE_NONE;
    double dy_sign = 1;

    /// Of a drag that began on one of the buttons, with the left button of the mouse
    static ViewDrag of(const VIEW_BUTTON& button, const bool& shift)
    {
        switch (button)
        {
        case VIEW_BUTTON::ZOOM:   return {mjMOUSE_ZOOM, -1};  // up: nearer, as in Blender. MuJoCo does the opposite
        case VIEW_BUTTON::MOVE:   return {shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V};
        case VIEW_BUTTON::ROTATE: return {shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V};
        case VIEW_BUTTON::NONE:   break;
        }
        return {};
    }
    /// Of a drag in the 3D view
    static ViewDrag of(const bool& left, const bool& right, const bool& shift)
    {
        if (right)
            return of(VIEW_BUTTON::MOVE, shift);
        if (left)
            return of(VIEW_BUTTON::ROTATE, shift);
        return {mjMOUSE_ZOOM};
    }
};

/**
 * @brief drag_view moves the camera of the window, as mjv_moveCamera(), except that mjMOUSE_MOVE_V moves it in the plane of the image, so that the
 *        scene always follows the cursor. That of MuJoCo goes along the z axis of the world: from above, it would go nearer or farther.
 * @param dx, dy The movement of the mouse, to the right and down, as fractions of the height of the window or, to move the camera, of the 3D view.
 */
inline void drag_view(const mjModel* m, const ViewDrag& drag, const double& dx, const double& dy, mjvCamera& cam)
{
    if (drag.action != mjMOUSE_MOVE_V)
    {
        mjv_moveCamera(m, drag.action, dx, drag.dy_sign*dy, &cam);
        return;
    }
    if (cam.type != mjCAMERA_FREE)
        return;
    // The height of what is seen at the distance of the target: how much MuJoCo moves it for the whole height of the window
    mjvCamera moved = cam;
    mjv_moveCamera(m, mjMOUSE_MOVE_V, 1, 0, &moved);
    const double height = mju_dist3(moved.lookat, cam.lookat);
    mjtNum up[3], right[3];
    mjv_cameraFrame(nullptr, nullptr, up, right, nullptr, &cam);
    mju_addToScl3(cam.lookat, right, -height*dx);
    mju_addToScl3(cam.lookat, up, height*drag.dy_sign*dy);
}

/**
 * @brief The buttons are near the right side of the window, so the cursor goes to the other side when it arrives at one, and the drag
 *        does not end there.
 * @param position Of the cursor, along the width or the height of the window.
 * @return Where it goes, or the same position if it is not at a side.
 */
inline double wrapped_position(const double& position, const int& size)
{
    constexpr double SIDE = 2, INSIDE = 8;  // it does not come back at once
    if (size < 4*INSIDE)
        return position;
    if (position <= SIDE)
        return size - INSIDE;
    if (position >= size - 1 - SIDE)
        return INSIDE;
    return position;
}

/// Whether the cursor cannot have moved that much: it is an event from before it went to the other side
inline bool is_wrap_jump(const double& movement, const int& size) { return std::abs(movement) > 0.5*size; }

}  // namespace mujoco_stage

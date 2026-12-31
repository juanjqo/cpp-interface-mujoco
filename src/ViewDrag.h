/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): how a drag of the mouse moves the camera of the window, or an object.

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
 * @param depth How far is what the mouse drags, along the view (see depth_of_view()). 0: as far as the target of the camera.
 */
inline void drag_view(const mjModel* m, const ViewDrag& drag, const double& dx, const double& dy, mjvCamera& cam, const double& depth = 0)
{
    // In perspective, what is far moves less in the image. Near its target, the camera would hardly move
    const bool moves = drag.action == mjMOUSE_MOVE_V || drag.action == mjMOUSE_MOVE_H;
    const double scale = moves && depth > 0 && !cam.orthographic && cam.distance > 0 ? depth / cam.distance : 1;
    if (drag.action != mjMOUSE_MOVE_V)
    {
        mjv_moveCamera(m, drag.action, scale*dx, scale*drag.dy_sign*dy, &cam);
        return;
    }
    if (cam.type != mjCAMERA_FREE)
        return;
    // The height of what is seen at the distance of the target: how much MuJoCo moves it for the whole height of the window
    mjvCamera moved = cam;
    mjv_moveCamera(m, mjMOUSE_MOVE_V, 1, 0, &moved);
    const double height = scale*mju_dist3(moved.lookat, cam.lookat);
    mjtNum up[3], right[3];
    mjv_cameraFrame(nullptr, nullptr, up, right, nullptr, &cam);
    mju_addToScl3(cam.lookat, right, -height*dx);
    mju_addToScl3(cam.lookat, up, height*drag.dy_sign*dy);
}

/**
 * @brief drag_object moves or rotates the body that the mouse drags, as mjv_movePerturb(), except when it is seen almost from above or below. There,
 *        that of MuJoCo would move it along the z axis of the world, towards the view, so it goes in the horizontal plane, with or without Shift, and it follows the
 *        cursor.
 * @param dx, dy The movement of the mouse, to the right and down, as fractions of the height of the 3D view.
 */
inline void drag_object(const mjModel* m, const mjData* d, const int& action, const double& dx, const double& dy, const mjvScene& scn, mjvPerturb& pert)
{
    constexpr double STEEP = 0.866;  // more than 60 degrees from the horizontal plane
    const mjvGLCamera& eye = scn.camera[0];
    if ((action != mjMOUSE_MOVE_V && action != mjMOUSE_MOVE_H) || std::abs(eye.forward[2]) < STEEP)
    {
        mjv_movePerturb(m, d, action, dx, dy, &scn, &pert);
        return;
    }
    if (pert.select <= 0 || pert.select >= m->nbody)
        return;
    // What is up and to the right in the image, along the horizontal plane. The first one is seen shorter
    const double seen = std::hypot(eye.up[0], eye.up[1]);
    const mjtNum up[3] = {eye.up[0]/seen, eye.up[1]/seen, 0};
    const double side = eye.forward[2] < 0 ? 1 : -1;
    const mjtNum right[3] = {side*up[1], -side*up[0], 0};
    for (mjtNum* position : {pert.refpos, pert.refselpos})
    {
        mju_addToScl3(position, right, pert.scale*dx);
        mju_addToScl3(position, up, -pert.scale*dy/seen);
    }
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

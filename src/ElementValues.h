/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <algorithm>
#include <string>
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/// The type of the headlight, the light that moves with the camera, in ElementValues
constexpr mjtObj HEADLIGHT = mjOBJ_MODEL;

/**
 * @brief The values of a site, a camera or a light that change without recompiling the model, or the pose of a body.
 *        Those of Simulator::set_site_properties(), etc., and of the Properties panel of the GUI. The headlight,
 *        which has no name and no pose, is the light of the type HEADLIGHT with the id 0.
 */
struct ElementValues
{
    bool moved = false;      // pos and quat are its new pose
    bool new_shape = false;  // the others are new
    mjtObj type = mjOBJ_SITE;  // or mjOBJ_CAMERA, mjOBJ_LIGHT, HEADLIGHT or mjOBJ_BODY
    int id = -1;
    mjtNum pos[3] = {0, 0, 0};  // in the frame of its body
    mjtNum quat[4] = {1, 0, 0, 0};
    int shape = mjGEOM_SPHERE;
    mjtNum size[3] = {0, 0, 0};
    float rgba[4] = {0, 0, 0, 1};  // also of a light (its diffuse color)
    mjtNum fovy = 45;  // degrees
    // Of a light
    float ambient[3] = {0, 0, 0};
    float specular[3] = {0, 0, 0};
    int light_type = mjLIGHT_SPOT;
    bool active = true;
    bool shadows = true;
    float cutoff = 45;  // half of the angle of the cone of a spot light, in degrees

    // How bright a light is: the largest component of its diffuse color
    float intensity() const { return std::max({rgba[0], rgba[1], rgba[2]}); }

    /**
     * @brief set_intensity scales the colors of a light, so that they keep their hues and their proportions. A black light
     *        becomes gray.
     */
    void set_intensity(const float& value)
    {
        const float before = intensity();
        if (before <= 0)
        {
            std::fill(rgba, rgba + 3, value);
            return;
        }
        for (float* color : {rgba, ambient, specular})
            for (int k = 0; k < 3; k++)
                color[k] *= value / before;
    }
};

/**
 * @brief read_headlight returns the values of the light that moves with the camera, and write_headlight sets them. The
 *        visual options are those of a model or of a specification.
 */
inline ElementValues read_headlight(const mjVisual& visual)
{
    ElementValues values;
    values.type = HEADLIGHT;
    values.id = 0;
    values.active = visual.headlight.active != 0;
    std::copy(visual.headlight.diffuse, visual.headlight.diffuse + 3, values.rgba);
    std::copy(visual.headlight.ambient, visual.headlight.ambient + 3, values.ambient);
    std::copy(visual.headlight.specular, visual.headlight.specular + 3, values.specular);
    return values;
}

inline void write_headlight(const ElementValues& values, mjVisual& visual)
{
    if (values.active != (visual.headlight.active != 0))  // it can also be 2: automatic
        visual.headlight.active = values.active ? 1 : 0;
    std::copy(values.rgba, values.rgba + 3, visual.headlight.diffuse);
    std::copy(values.ambient, values.ambient + 3, visual.headlight.ambient);
    std::copy(values.specular, values.specular + 3, visual.headlight.specular);
}

/// The intensity of the headlight is 0 if it is turned off, and it keeps its colors
inline float headlight_intensity(const ElementValues& values)
{
    return values.active ? values.intensity() : 0;
}

inline void set_headlight_intensity(ElementValues& values, const float& intensity)
{
    values.active = intensity > 0;
    if (values.active)
        values.set_intensity(intensity);
}

/**
 * @brief The bodies that can be placed by their pose: FREE bodies (a free joint: objects, floating bases),
 *        KINEMATIC bodies (mocap), and FIXED bodies attached to the world (e.g., the base of a
 *        fixed robot, which moves the whole robot). The others are a LINK: on another body, or moved by joints. Its place in the body that
 *        carries it is part of the model. NONE: the world, or not a body.
 */
enum class Movable { NONE, FREE, KINEMATIC, FIXED, LINK };

inline Movable movable(const mjModel* m, const int& body)
{
    if (body <= 0 || body >= m->nbody)
        return Movable::NONE;
    if (m->body_mocapid[body] >= 0)
        return Movable::KINEMATIC;
    if (m->body_jntnum[body] == 1 && m->jnt_type[m->body_jntadr[body]] == mjJNT_FREE)
        return Movable::FREE;
    if (m->body_parentid[body] == 0 && m->body_jntnum[body] == 0)
        return Movable::FIXED;
    return Movable::LINK;
}

/// Whether the pose of a body is part of the state of the simulation, which goes back to where it starts
inline bool has_own_pose(const Movable& type)
{
    return type == Movable::FREE || type == Movable::KINEMATIC;
}

/**
 * @brief move_by_joints moves a frame as the joints of a body move it, as mj_kinematics() does.
 * @param end Only the joints before this one.
 * @param pos,quat That of the body with its joints at 0, and then that with them at qpos.
 */
inline void move_by_joints(const mjModel* m, const mjtNum* qpos, const int& body, const int& end, mjtNum pos[3], mjtNum quat[4])
{
    for (int j = m->body_jntadr[body]; j < end; j++)
    {
        const int q = m->jnt_qposadr[j];
        mjtNum anchor[3], arm[3], turn[4], turned[4];
        if (m->jnt_type[j] == mjJNT_SLIDE)
        {
            mju_rotVecQuat(arm, m->jnt_axis + 3 * j, quat);
            mju_addToScl3(pos, arm, qpos[q] - m->qpos0[q]);
            continue;
        }
        mju_rotVecQuat(arm, m->jnt_pos + 3 * j, quat);
        mju_add3(anchor, pos, arm);
        if (m->jnt_type[j] == mjJNT_BALL)
        {
            mju_copy4(turn, qpos + q);
            mju_normalize4(turn);
        }
        else
            mju_axisAngle2Quat(turn, m->jnt_axis + 3 * j, qpos[q] - m->qpos0[q]);
        mju_mulQuat(turned, quat, turn);
        mju_copy4(quat, turned);
        mju_rotVecQuat(arm, m->jnt_pos + 3 * j, quat);
        mju_sub3(pos, anchor, arm);
    }
    mju_normalize4(quat);
}

/**
 * @brief place_link gives a LINK the place in the body that carries it with which its pose is another one, with its joints where they are.
 * @param d Its qpos, and the pose of the body that carries it, are those of now.
 * @param pos,quat In the world.
 */
inline void place_link(mjModel* m, const mjData* d, const int& body, const mjtNum pos[3], const mjtNum quat[4])
{
    const int parent = m->body_parentid[body];
    mjtNum motion_pos[3] = {0, 0, 0}, motion_quat[4] = {1, 0, 0, 0}, inverse_pos[3], inverse_quat[4], at_zero_pos[3], at_zero_quat[4];
    move_by_joints(m, d->qpos, body, m->body_jntadr[body] + m->body_jntnum[body], motion_pos, motion_quat);
    mju_negPose(inverse_pos, inverse_quat, motion_pos, motion_quat);
    mju_mulPose(at_zero_pos, at_zero_quat, pos, quat, inverse_pos, inverse_quat);
    mju_negPose(inverse_pos, inverse_quat, d->xpos + 3 * parent, d->xquat + 4 * parent);
    mju_mulPose(m->body_pos + 3 * body, m->body_quat + 4 * body, inverse_pos, inverse_quat, at_zero_pos, at_zero_quat);
    mju_normalize4(m->body_quat + 4 * body);
}

/**
 * @brief A light has a direction, instead of a rotation. To move it as the others, it has the rotation of a frame that
 *        looks along the light, as the cameras: along its -z axis. Its turn about that axis has no effect.
 */
inline void light_quat(const mjtNum dir[3], mjtNum quat[4])
{
    const mjtNum z[3] = {-dir[0], -dir[1], -dir[2]};
    mju_quatZ2Vec(quat, z);
}

inline void light_direction(const mjtNum quat[4], mjtNum dir[3])
{
    const mjtNum forward[3] = {0, 0, -1};
    mju_rotVecQuat(dir, forward, quat);
}

/**
 * @brief The name of the trail that the GUI adds to a body or to a site, with Simulator::add_trail_trajectory().
 *        The program does not use a name like that.
 */
inline std::string gui_trail_name(const bool& of_site, const std::string& name)
{
    return (of_site ? "gui:site:" : "gui:body:") + name;
}

inline bool is_gui_trail(const std::string& name)
{
    return name.rfind("gui:", 0) == 0;
}

}

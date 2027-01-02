/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#pragma once
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/// Whether the model has a plane or a height field: the others are drawn with a floor of the preview.
bool has_floor(const mjModel* m);

/// Background and XY grid of the viewer, immediately after mjr_render().
void draw_floor_grid(const mjvScene& scn, const mjrRect& rect, float scale);

/**
 * @brief The PreviewEnvironment class draws a light, a floor and a background with the models that do not have them, as
 *        most files of robots (Simulator::VIEW_OPTION::PREVIEW_ENVIRONMENT).
 *
 * They are only in what the window draws: neither in the model, nor in its file, nor in the physics.
 */
class PreviewEnvironment
{
public:
    /**
     * @brief update must be called when the model changes. It finds what the model does not have, and the height of the
     *        floor: z = 0, or the lowest point of the model if a good part of it is below (a hand, a drone, ...).
     */
    void update(const mjModel* m);

    /**
     * @brief make_textures adds the textures of the floor and the background to a context that mjr_makeContext() just made.
     *        mjr_freeContext() frees them. The OpenGL context must be current.
     */
    void make_textures(mjrContext& con);

    /**
     * @brief draw adds the environment to a scene that mjv_updateScene() just made, or hides the background.
     * @param visible Whether to add the preview light and background.
     * @param with_floor false to not draw the floor.
     * @param textured false to draw the floor without its tiles.
     */
    void draw(const mjModel* m, mjvScene& scn, mjrContext& con, const bool& visible, const bool& with_floor,
              const bool& textured) const;

    /// Whether the model has no floor, so that draw() adds one
    bool needs_floor() const { return needs_floor_; }

    double floor_height() const { return floor_height_; }

private:
    bool needs_floor_ = false;
    double floor_height_ = 0;
    double tile_ = 0.5;       // side of a tile of the floor, in meters
    int sky_texture_ = -1;    // in the context
    int floor_texture_ = -1;
};

}  // namespace mujoco_stage

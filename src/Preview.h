/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#pragma once
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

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
    void update(const mjModel* m, mjSpec* spec = nullptr);

    /**
     * @brief make_textures adds the textures of the floor and the background to a context that mjr_makeContext() just made.
     *        mjr_freeContext() frees them. The OpenGL context must be current.
     */
    void make_textures(mjrContext& con, const bool& with_grid = false);

    /// The editor can show a metric grid on the preview floor or the default floor of a new scene.
    bool has_grid() const { return grid_texture_ >= 0 && (needs_floor_ || default_floor_ >= 0); }

    /**
     * @brief draw adds the environment to a scene that mjv_updateScene() just made, or hides the background.
     * @param visible false to not draw it.
     * @param with_floor false to not draw the floor.
     * @param textured false to draw the floor without its tiles.
     */
    void draw(const mjModel* m, mjvScene& scn, mjrContext& con, const bool& visible, const bool& with_floor,
              const bool& textured, const bool& grid = false) const;

    /// Whether the model has no floor, so that draw() adds one
    bool needs_floor() const { return needs_floor_; }

    double floor_height() const { return floor_height_; }

private:
    bool needs_floor_ = false;
    double floor_height_ = 0;
    double tile_ = 0.5;       // side of a tile of the floor, in meters
    int sky_texture_ = -1;    // in the context
    int grid_texture_ = -1;
    int default_floor_ = -1;  // the geometry of SceneBuilder::add_floor()
    int floor_texture_ = -1;
};

}  // namespace mujoco_stage

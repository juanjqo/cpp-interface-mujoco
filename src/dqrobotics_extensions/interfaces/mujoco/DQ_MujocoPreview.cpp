/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


#include "DQ_MujocoPreview.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>

namespace DQ_robotics_extensions
{

namespace
{
constexpr double FLOOR_SIZE = 40;  // half of its side, in extents of the model (MuJoCo draws up to 50)
constexpr double MAX_DEPTH = 0.1;  // of a model below z = 0, as a fraction of its height, to keep the floor there

/**
 * @brief environment_textures returns a model with the two textures: the background (0) and the tiles of the floor (1).
 */
const mjModel* environment_textures()
{
    static const std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model = [] {
        mjSpec* spec = mj_makeSpec();
        auto set_colors = [](mjsTexture* texture, const std::array<double, 3>& rgb1, const std::array<double, 3>& rgb2) {
            std::copy(rgb1.begin(), rgb1.end(), texture->rgb1);
            std::copy(rgb2.begin(), rgb2.end(), texture->rgb2);
        };
        mjsTexture* sky = mjs_addTexture(spec, nullptr);
        mjs_setName(sky->element, "sky");
        sky->type = mjTEXTURE_SKYBOX;
        sky->builtin = mjBUILTIN_GRADIENT;
        set_colors(sky, {0.17, 0.19, 0.22}, {0.36, 0.39, 0.43});
        sky->width = sky->height = 256;

        mjsTexture* tiles = mjs_addTexture(spec, nullptr);
        mjs_setName(tiles->element, "tiles");
        tiles->type = mjTEXTURE_2D;
        tiles->builtin = mjBUILTIN_CHECKER;
        set_colors(tiles, {0.40, 0.43, 0.47}, {0.34, 0.37, 0.41});
        tiles->width = tiles->height = 256;

        mjModel* result = mj_compile(spec, nullptr);
        mj_deleteSpec(spec);
        return std::unique_ptr<mjModel, decltype(&mj_deleteModel)>(result, mj_deleteModel);
    }();
    return model.get();
}

/**
 * @brief vertical_range returns the lowest and the highest points of a geometry, for its orientation mat.
 */
std::pair<mjtNum, mjtNum> vertical_range(const mjModel* m, const int& g, const mjtNum* pos, const mjtNum* mat)
{
    const mjtNum* size = m->geom_size + 3 * g;
    const mjtNum* up = mat + 6;  // the vertical, in the frame of the geometry
    mjtNum half;
    switch (m->geom_type[g])
    {
    case mjGEOM_SPHERE:    half = size[0]; break;
    case mjGEOM_CAPSULE:   half = size[0] + size[1] * std::abs(up[2]); break;
    case mjGEOM_CYLINDER:  half = size[0] * std::hypot(up[0], up[1]) + size[1] * std::abs(up[2]); break;
    case mjGEOM_ELLIPSOID: half = std::hypot(size[0] * up[0], size[1] * up[1], size[2] * up[2]); break;
    case mjGEOM_MESH:
    {
        const int mesh = m->geom_dataid[g];
        const float* vertex = m->mesh_vert + 3 * m->mesh_vertadr[mesh];
        mjtNum lowest = std::numeric_limits<mjtNum>::max(), highest = std::numeric_limits<mjtNum>::lowest();
        for (int i = 0; i < m->mesh_vertnum[mesh]; i++, vertex += 3)
        {
            const mjtNum z = up[0] * vertex[0] + up[1] * vertex[1] + up[2] * vertex[2];
            lowest = std::min(lowest, z);
            highest = std::max(highest, z);
        }
        return {pos[2] + lowest, pos[2] + highest};
    }
    default:  // a box, or the box around it
    {
        const mjtNum* box = m->geom_aabb + 6 * g;  // center and half sizes
        half = std::abs(up[0]) * box[3] + std::abs(up[1]) * box[4] + std::abs(up[2]) * box[5];
        const mjtNum center = pos[2] + mju_dot3(up, box);
        return {center - half, center + half};
    }
    }
    return {pos[2] - half, pos[2] + half};
}

/// The closest of 1, 2 and 5 times a power of 10 that is not larger than x
double round_length(const double& x)
{
    const double power = std::pow(10.0, std::floor(std::log10(x)));
    return (x >= 5 * power ? 5 : x >= 2 * power ? 2 : 1) * power;
}
}  // namespace

void PreviewEnvironment::update(const mjModel* m)
{
    needs_floor_ = std::none_of(m->geom_type, m->geom_type + m->ngeom,
                                [](const int& type) { return type == mjGEOM_PLANE || type == mjGEOM_HFIELD; });
    floor_height_ = 0;
    tile_ = round_length(std::clamp<double>(m->stat.extent / 4, 1e-3, 1e3));
    if (!needs_floor_ || m->ngeom == 0)
        return;

    // In the initial configuration of the model, so that the floor does not move with the robot
    const std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m), mj_deleteData);
    if (!d)
        return;
    mj_kinematics(m, d.get());
    mjtNum lowest = std::numeric_limits<mjtNum>::max(), highest = std::numeric_limits<mjtNum>::lowest();
    for (int g = 0; g < m->ngeom; g++)
    {
        const auto [low, high] = vertical_range(m, g, d->geom_xpos + 3 * g, d->geom_xmat + 9 * g);
        lowest = std::min(lowest, low);
        highest = std::max(highest, high);
    }
    if (lowest < -MAX_DEPTH * (highest - lowest))
        floor_height_ = lowest;
}

void PreviewEnvironment::make_textures(mjrContext& con)
{
    sky_texture_ = floor_texture_ = -1;
    const mjModel* textures = environment_textures();
    if (!textures || con.ntexture + 2 > mjMAXTEXTURE)
        return;
    // MuJoCo uploads the textures of a model to those with the same index in a context
    const auto uploaded = std::make_unique<mjrContext>();
    mjr_defaultContext(uploaded.get());
    uploaded->ntexture = 2;
    glGenTextures(2, uploaded->texture);
    for (int i = 0; i < 2; i++)
    {
        uploaded->textureType[i] = textures->tex_type[i];
        mjr_uploadTexture(textures, uploaded.get(), i);
        con.texture[con.ntexture + i] = uploaded->texture[i];
        con.textureType[con.ntexture + i] = textures->tex_type[i];
    }
    sky_texture_ = con.ntexture;
    floor_texture_ = con.ntexture + 1;
    con.ntexture += 2;
}

void PreviewEnvironment::draw(const mjModel* m, mjvScene& scn, mjrContext& con, const bool& visible,
                              const bool& with_floor, const bool& textured) const
{
    // MuJoCo draws the first texture of this type, so the background of the model is used if it has one
    if (sky_texture_ >= 0)
        con.textureType[sky_texture_] = visible ? mjTEXTURE_SKYBOX : mjTEXTURE_CUBE;
    if (!visible)
        return;

    const double extent = m->stat.extent;
    // Many robots only have a spotlight for a part of them, and expect the lights of a scene: a weaker light fills the rest
    if ((m->nlight == 0 || needs_floor_) && scn.nlight < mjMAXLIGHT)
    {
        const float strength = m->nlight == 0 ? 1.0f : 0.5f;
        mjvLight& light = scn.lights[scn.nlight++];
        light = mjvLight{};
        light.id = light.texid = -1;
        light.type = mjLIGHT_DIRECTIONAL;
        light.castshadow = m->nlight == 0;
        light.bulbradius = 0.02f;
        light.range = 10;
        // Only tilted along x: see DQ_MujocoSceneBuilder::add_light() about the black dots of the shadows
        const mjtNum direction[3] = {0.45, 0, -0.89};
        for (int i = 0; i < 3; i++)
        {
            light.dir[i] = static_cast<float>(direction[i]);
            light.pos[i] = static_cast<float>(m->stat.center[i] - 3 * extent * direction[i]);
            light.ambient[i] = 0.2f * strength;
            light.diffuse[i] = 0.45f * strength;
            light.specular[i] = 0.1f * strength;
        }
    }

    if (!needs_floor_ || !with_floor || scn.ngeom >= scn.maxgeom)
        return;
    // It follows the camera, by pairs of tiles so that these seem fixed
    const double pair = 2 * tile_;
    const mjtNum half_size = pair * std::ceil(FLOOR_SIZE * extent / pair);
    const mjtNum size[3] = {half_size, half_size, 1};
    mjtNum position[3];
    for (int k = 0; k < 2; k++)
        position[k] = pair * std::round((scn.camera[0].pos[k] + scn.camera[1].pos[k]) / 2 / pair);
    position[2] = floor_height_ - 1e-3 * extent;  // slightly below, not to blink with the faces at that height
    const float rgba[4] = {1, 1, 1, 1};
    const float plain[4] = {0.37f, 0.40f, 0.44f, 1};
    const bool tiled = textured && floor_texture_ >= 0;
    mjvGeom& floor = scn.geoms[scn.ngeom];
    floor = mjvGeom{};
    mjv_initGeom(&floor, mjGEOM_PLANE, size, position, nullptr, tiled ? rgba : plain);
    floor.objtype = mjOBJ_UNKNOWN;
    floor.objid = -1;
    floor.category = mjCAT_DECOR;
    floor.segid = scn.ngeom++;
    floor.specular = 0;  // MuJoCo computes the lights only at a few points of a large plane
    if (tiled)
    {
        floor.matid = 0;  // for MuJoCo to use texid. The model may have no material.
        floor.texid = floor_texture_;
        floor.texuniform = 1;
        floor.texrepeat[0] = floor.texrepeat[1] = static_cast<float>(1 / tile_);
    }
}

}  // namespace DQ_robotics_extensions

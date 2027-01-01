/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#include "Preview.h"
#include "VerticalRange.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>

namespace mujoco_stage
{

namespace
{
constexpr double FLOOR_SIZE = 40;  // half of its side, in extents of the model (MuJoCo draws up to 50)
constexpr double MAX_DEPTH = 0.1;  // of a model below z = 0, as a fraction of its height, to keep the floor there

/**
 * @brief environment_textures returns a model with the background (0), the tiles (1) and the grid (2).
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

        mjsTexture* grid = mjs_addTexture(spec, nullptr);
        mjs_setName(grid->element, "grid");
        grid->type = mjTEXTURE_2D;
        grid->builtin = mjBUILTIN_FLAT;
        grid->width = grid->height = 400;

        mjModel* result = mj_compile(spec, nullptr);
        mj_deleteSpec(spec);
        // Two meters per repeat. Lines every meter and finer ones every 10 cm. The mipmaps fade them in the distance.
        if (result)
        {
            mjtByte* pixel = result->tex_data + result->tex_adr[2];
            auto line = [](int i) {
                if (i % 200 == 0 || i % 200 == 199)
                    return 146;
                return i % 20 == 0 || i % 20 == 19 ? 101 : 75;
            };
            for (int y = 0; y < 400; y++)
                for (int x = 0; x < 400; x++, pixel += 3)
                {
                    const int shade = std::max(line(x), line(y));
                    pixel[0] = shade;
                    pixel[1] = shade + 3;
                    pixel[2] = shade + 7;
                }
        }
        return std::unique_ptr<mjModel, decltype(&mj_deleteModel)>(result, mj_deleteModel);
    }();
    return model.get();
}

/// The closest of 1, 2 and 5 times a power of 10 that is not larger than x
double round_length(const double& x)
{
    const double power = std::pow(10.0, std::floor(std::log10(x)));
    return (x >= 5 * power ? 5 : x >= 2 * power ? 2 : 1) * power;
}
}  // namespace

void PreviewEnvironment::update(const mjModel* m, mjSpec* spec)
{
    default_floor_ = -1;
    if (spec)
    {
        const int g = mj_name2id(m, mjOBJ_GEOM, "floor");
        const int mat = mj_name2id(m, mjOBJ_MATERIAL, "floor_material");
        const int tex = mj_name2id(m, mjOBJ_TEXTURE, "floor_texture");
        if (g >= 0 && mat >= 0 && tex >= 0 && m->geom_type[g] == mjGEOM_PLANE && m->geom_bodyid[g] == 0
            && m->geom_matid[g] == mat && m->mat_texid[mjNTEXROLE * mat + mjTEXROLE_RGB] == tex)
        {
            mjsElement* element = mjs_findElement(spec, mjOBJ_TEXTURE, "floor_texture");
            const mjsTexture* texture = element ? mjs_asTexture(element) : nullptr;
            // A user can keep the default names but change the checker or the material.
            const std::array<double, 3> dark = {0.1, 0.2, 0.3};
            const std::array<double, 3> light = {0.2, 0.3, 0.4};
            if (texture && texture->builtin == mjBUILTIN_CHECKER && texture->mark == mjMARK_EDGE
                && texture->width == 300 && texture->height == 300
                && std::equal(light.begin(), light.end(), texture->rgb1)
                && std::equal(dark.begin(), dark.end(), texture->rgb2)
                && std::all_of(texture->markrgb, texture->markrgb + 3, [](double x) { return x == 0.8; })
                && m->geom_size[3 * g] == 0 && m->geom_size[3 * g + 1] == 0
                && m->mat_texuniform[mat] && m->mat_texrepeat[2 * mat] == 5 && m->mat_texrepeat[2 * mat + 1] == 5
                && m->mat_reflectance[mat] == 0.2f)
                default_floor_ = g;
        }
    }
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

void PreviewEnvironment::make_textures(mjrContext& con, const bool& with_grid)
{
    sky_texture_ = floor_texture_ = grid_texture_ = -1;
    const mjModel* textures = environment_textures();
    if (!textures || con.ntexture + 2 > mjMAXTEXTURE)
        return;
    // MuJoCo uploads the textures of a model to those with the same index in a context
    const auto uploaded = std::make_unique<mjrContext>();
    mjr_defaultContext(uploaded.get());
    const int count = with_grid && con.ntexture + 3 <= mjMAXTEXTURE ? 3 : 2;
    uploaded->ntexture = count;
    glGenTextures(count, uploaded->texture);
    for (int i = 0; i < count; i++)
    {
        uploaded->textureType[i] = textures->tex_type[i];
        mjr_uploadTexture(textures, uploaded.get(), i);
        con.texture[con.ntexture + i] = uploaded->texture[i];
        con.textureType[con.ntexture + i] = textures->tex_type[i];
    }
    sky_texture_ = con.ntexture;
    floor_texture_ = con.ntexture + 1;
    if (count == 3)
        grid_texture_ = con.ntexture + 2;
    con.ntexture += count;
}

void PreviewEnvironment::draw(const mjModel* m, mjvScene& scn, mjrContext& con, const bool& visible,
                              const bool& with_floor, const bool& textured, const bool& grid) const
{
    const bool metric = grid && textured && grid_texture_ >= 0;
    if (metric && default_floor_ >= 0)
    {
        for (int i = 0; i < scn.ngeom; i++)
        {
            mjvGeom& floor = scn.geoms[i];
            if (floor.objtype != mjOBJ_GEOM || floor.objid != default_floor_)
                continue;
            floor.texid = grid_texture_;
            floor.texrepeat[0] = floor.texrepeat[1] = 1;
            floor.specular = floor.reflectance = 0;
            break;
        }
    }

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
        // Only tilted along x: see SceneBuilder::add_light() about the black dots of the shadows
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
    const double tile = metric ? 1 : tile_;
    const double pair = 2 * tile;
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
        floor.texid = metric ? grid_texture_ : floor_texture_;
        floor.texuniform = 1;
        floor.texrepeat[0] = floor.texrepeat[1] = static_cast<float>(1 / tile);
    }
}

}  // namespace mujoco_stage

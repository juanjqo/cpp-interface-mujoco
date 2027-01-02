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

/// The closest of 1, 2 and 5 times a power of 10 that is not larger than x
double round_length(const double& x)
{
    const double power = std::pow(10.0, std::floor(std::log10(x)));
    return (x >= 5 * power ? 5 : x >= 2 * power ? 2 : 1) * power;
}
}  // namespace

bool has_floor(const mjModel* m)
{
    return std::any_of(m->geom_type, m->geom_type + m->ngeom,
                       [](const int& type) { return type == mjGEOM_PLANE || type == mjGEOM_HFIELD; });
}

void draw_floor_grid(const mjvScene& scn, const mjrRect& rect, float scale)
{
    if (rect.height <= 0 || rect.width <= 0)
        return;
    glPushAttrib(GL_ENABLE_BIT | GL_LINE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT
                 | GL_POLYGON_BIT | GL_TRANSFORM_BIT | GL_LIGHTING_BIT);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_CULL_FACE);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);

    // MuJoCo clears depth to zero (reversed Z). Fill only the empty pixels, leaving the depth for the overlays.
    glDepthFunc(GL_EQUAL);
    glDepthRange(0, 0);
    // Transparent objects leave the depth clear. Keep their contribution to the color.
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE_MINUS_DST_ALPHA, GL_ONE);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glColor3ub(63, 63, 63);
    glRectf(-1, -1, 1, 1);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glDepthRange(0, 1);
    glDepthFunc(GL_GEQUAL);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glShadeModel(GL_SMOOTH);
    glLineWidth(std::max(1.0f, 0.65f*scale));

    // Keep the lines on whole metric divisions. As the view recedes the minor lines fade
    // and every tenth line becomes a minor one of the next scale.
    const mjvGLCamera eye = mjv_averageCamera(scn.camera, scn.camera + 1);
    const double height = eye.frustum_top - eye.frustum_bottom;
    const double pitch = std::abs(eye.forward[2]);
    const double distance = std::abs(eye.pos[2])/std::max(0.2, pitch);
    const double span = std::max(1e-6, height*(eye.orthographic ? 1.0 : distance/eye.frustum_near));
    const double level = std::log10(span/6);
    const double step = std::pow(10.0, std::floor(level));
    const double fade = std::min(1.0, 2.5*(1 - (level - std::floor(level))));
    const double radius = span*std::max(4.0, 0.75*rect.width/rect.height);
    const double visibility = eye.orthographic ? std::min(1.0, pitch*10) : 1.0;
    const int count = std::min(400, static_cast<int>(std::ceil(radius/step)));
    const double x = eye.pos[0] + distance*eye.forward[0];
    const double y = eye.pos[1] + distance*eye.forward[1];
    glBegin(GL_LINES);
    for (int axis = 0; axis < 2; axis++)
    {
        const double center = std::round((axis ? x : y)/step);
        for (int i = -count; i <= count; i++)
        {
            const double index = center + i;
            const double across = index*step;
            const bool major = std::fmod(index, 10) == 0;
            const double opacity = std::fmod(index, 100) == 0 ? 0.22 : major ? 0.11 + 0.11*fade : 0.11*fade;
            const double offset = (across - (axis ? x : y))/radius;
            auto vertex = [&](double t) {
                const double r2 = t*t + offset*offset;
                const double alpha = opacity*visibility*std::clamp(1.1 - 1.1*r2, 0.0, 1.0);
                glColor4d(1, 1, 1, alpha);
                const double along = (axis ? y : x) + t*radius;
                glVertex3d(axis ? across : along, axis ? along : across, 0);
            };
            for (int j = -8; j < 8; j++)
            {
                vertex(j/8.0);
                vertex((j + 1)/8.0);
            }
        }
    }
    glEnd();
    glPopAttrib();
}

void PreviewEnvironment::update(const mjModel* m)
{
    needs_floor_ = !has_floor(m);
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
    if (!visible && !with_floor)
        return;

    const double extent = m->stat.extent;
    // Many robots only have a spotlight for a part of them, and expect the lights of a scene: a weaker light fills the rest
    if (visible && (m->nlight == 0 || needs_floor_) && scn.nlight < mjMAXLIGHT)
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

}  // namespace mujoco_stage

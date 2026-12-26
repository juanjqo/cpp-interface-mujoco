/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


#include "DQ_MujocoViewMode.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <cmath>
#include <vector>

namespace DQ_robotics_extensions
{

namespace
{
using VIEW_MODE = DQ_MujocoInterface::VIEW_MODE;

const float DYNAMIC_COLOR[4] = {0.30f, 0.72f, 0.42f, 1};
const float KINEMATIC_COLOR[4] = {0.66f, 0.45f, 0.88f, 1};
const float FIXED_COLOR[4] = {0.60f, 0.60f, 0.62f, 0.35f};
const float COLLISION_COLOR[4] = {0.20f, 0.72f, 0.72f, 1};

/**
 * @brief can_collide tells which geometries can have contacts: those with collision bits, or in a contact pair
 *        of the model, which does not need them.
 */
std::vector<bool> can_collide(const mjModel* m)
{
    std::vector<bool> collides(m->ngeom);
    for (int g = 0; g < m->ngeom; g++)
        collides[g] = m->geom_contype[g] || m->geom_conaffinity[g];
    for (int i = 0; i < m->npair; i++)
        collides[m->pair_geom1[i]] = collides[m->pair_geom2[i]] = true;
    return collides;
}

bool is_ground(const mjModel* m, const int& g)
{
    return m->geom_type[g] == mjGEOM_PLANE || m->geom_type[g] == mjGEOM_HFIELD;
}

void paint(mjvGeom& geom, const float rgba[4])
{
    std::copy(rgba, rgba + 4, geom.rgba);
    geom.matid = -1;
    geom.texid = -1;
    geom.texcoord = 0;
    geom.emission = 0;
    geom.specular = 0.3f;
    geom.shininess = 0.3f;
    geom.reflectance = 0;
}

/**
 * @brief add_invisible_geoms adds the geometries that can collide and that mjv_updateScene() left out because they
 *        are transparent: some models hide their collision geometries in this way.
 */
void add_invisible_geoms(const mjModel* m, const mjData* d, const mjvOption& options,
                         const std::vector<bool>& collides, const std::vector<bool>& drawn, mjvScene& scn)
{
    int planes = 0;
    for (int g = 0; g < m->ngeom; g++)
    {
        const bool is_plane = m->geom_type[g] == mjGEOM_PLANE;
        const int plane = is_plane ? planes++ : -1;
        const bool is_static = m->body_weldid[m->geom_bodyid[g]] == 0;
        if (!collides[g] || drawn[g] || (is_static && !options.flags[mjVIS_STATIC]))
            continue;
        if (scn.ngeom >= scn.maxgeom)
            return;
        mjvGeom& geom = scn.geoms[scn.ngeom++];
        mjv_initGeom(&geom, m->geom_type[g], m->geom_size + 3 * g, d->geom_xpos + 3 * g, d->geom_xmat + 9 * g,
                     COLLISION_COLOR);
        geom.objtype = mjOBJ_GEOM;
        geom.objid = g;
        geom.category = is_static ? mjCAT_STATIC : mjCAT_DYNAMIC;
        geom.segid = scn.ngeom - 1;
        geom.modelrbound = static_cast<float>(m->geom_rbound[g]);
        geom.dataid = m->geom_dataid[g];
        if (is_plane)
            geom.dataid = plane;
        else if (m->geom_type[g] == mjGEOM_MESH || m->geom_type[g] == mjGEOM_SDF)
            geom.dataid = 2 * geom.dataid + (m->mesh_graphadr[geom.dataid] >= 0 ? 1 : 0);  // its convex hull
    }
}
}  // namespace

ViewFlag view_flag(const DQ_MujocoInterface::VIEW_OPTION& option)
{
    using VIEW_OPTION = DQ_MujocoInterface::VIEW_OPTION;
    switch (option)
    {
    case VIEW_OPTION::SHADOWS:             return {true, mjRND_SHADOW};
    case VIEW_OPTION::REFLECTIONS:         return {true, mjRND_REFLECTION};
    case VIEW_OPTION::SKYBOX:              return {true, mjRND_SKYBOX};
    case VIEW_OPTION::HAZE:                return {true, mjRND_HAZE};
    case VIEW_OPTION::FOG:                 return {true, mjRND_FOG};
    case VIEW_OPTION::JOINTS:              return {false, mjVIS_JOINT};
    case VIEW_OPTION::ACTUATORS:           return {false, mjVIS_ACTUATOR};
    case VIEW_OPTION::INERTIAS:            return {false, mjVIS_INERTIA};
    case VIEW_OPTION::CONTACT_POINTS:      return {false, mjVIS_CONTACTPOINT};
    case VIEW_OPTION::CONTACT_FORCES:      return {false, mjVIS_CONTACTFORCE};
    case VIEW_OPTION::TRANSPARENT:         return {false, mjVIS_TRANSPARENT};
    case VIEW_OPTION::CONVEX_HULLS:        return {false, mjVIS_CONVEXHULL};
    case VIEW_OPTION::CAMERAS:             return {false, mjVIS_CAMERA};
    case VIEW_OPTION::LIGHTS:              return {false, mjVIS_LIGHT};
    case VIEW_OPTION::TENDONS:             return {false, mjVIS_TENDON};
    case VIEW_OPTION::RANGEFINDERS:        return {false, mjVIS_RANGEFINDER};
    case VIEW_OPTION::CONSTRAINTS:         return {false, mjVIS_CONSTRAINT};
    case VIEW_OPTION::STATIC_BODIES:       return {false, mjVIS_STATIC};
    case VIEW_OPTION::TEXTURES:            return {false, mjVIS_TEXTURE};
    case VIEW_OPTION::PERTURBED_BODY:      return {false, mjVIS_PERTOBJ};
    case VIEW_OPTION::PERTURBATION_FORCES: return {false, mjVIS_PERTFORCE};
    case VIEW_OPTION::CENTERS_OF_MASS:     return {false, mjVIS_COM};
    case VIEW_OPTION::GROUND_PROJECTIONS:
    case VIEW_OPTION::SUPPORT_POLYGONS:
    case VIEW_OPTION::PREVIEW_ENVIRONMENT: break;
    }
    return {};
}

// VIEW_FRAMES and VIEW_LABELS are mjtFrame and mjtLabel, in the same order
static_assert(static_cast<int>(DQ_MujocoInterface::VIEW_FRAMES::WORLD) == mjFRAME_WORLD && mjFRAME_WORLD + 1 == mjNFRAME);
static_assert(static_cast<int>(DQ_MujocoInterface::VIEW_LABELS::ISLANDS) == mjLABEL_ISLAND && mjLABEL_ISLAND + 1 == mjNLABEL);
static_assert(static_cast<int>(DQ_MujocoInterface::VIEW_LABELS::SELECTION) == mjLABEL_SELECTION);

mjvOption view_mode_options(const VIEW_MODE& mode, const mjvOption& options)
{
    mjvOption result = options;
    if (mode == VIEW_MODE::COLLISION)
    {
        std::fill(result.geomgroup, result.geomgroup + mjNGROUP, 1);
        result.flags[mjVIS_CONVEXHULL] = 1;
        result.flags[mjVIS_SKIN] = 0;
    }
    return result;
}

void apply_view_mode(const VIEW_MODE& mode, const mjModel* m, const mjData* d, const mjvOption& options, mjvScene& scn)
{
    auto is_model_geom = [m](const mjvGeom& geom) {
        return geom.objtype == mjOBJ_GEOM && geom.category != mjCAT_DECOR && geom.objid >= 0 && geom.objid < m->ngeom;
    };

    if (mode == VIEW_MODE::DYNAMIC)
    {
        for (int i = 0; i < scn.ngeom; i++)
        {
            mjvGeom& geom = scn.geoms[i];
            if (!is_model_geom(geom))
                continue;
            // The bodies without joints move with the one that they are welded to
            const int body = m->body_weldid[m->geom_bodyid[geom.objid]];
            if (body == 0 && is_ground(m, geom.objid))
                std::for_each(geom.rgba, geom.rgba + 3, [](float& c) { c *= 0.5f; });  // with its texture, darker
            else
                paint(geom, body == 0 ? FIXED_COLOR : m->body_mocapid[body] >= 0 ? KINEMATIC_COLOR : DYNAMIC_COLOR);
        }
    }
    else if (mode == VIEW_MODE::COLLISION)
    {
        const std::vector<bool> collides = can_collide(m);
        std::vector<bool> drawn(m->ngeom, false);
        mjvGeom* end = std::remove_if(scn.geoms, scn.geoms + scn.ngeom, [&](const mjvGeom& geom) {
            return is_model_geom(geom) && !collides[geom.objid];
        });
        scn.ngeom = static_cast<int>(end - scn.geoms);
        for (int i = 0; i < scn.ngeom; i++)
        {
            mjvGeom& geom = scn.geoms[i];
            if (!is_model_geom(geom))
                continue;
            drawn[geom.objid] = true;
            if (!is_ground(m, geom.objid))
                paint(geom, COLLISION_COLOR);
        }
        add_invisible_geoms(m, d, options, collides, drawn, scn);
    }
}

void draw_image(const mjrRect& rect, const int& width, const int& height, const unsigned char* rgb)
{
    if (rect.width <= 0 || rect.height <= 0 || width <= 0 || height <= 0)
        return;
    glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_PIXEL_MODE_BIT
                 | GL_VIEWPORT_BIT | GL_TRANSFORM_BIT);
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_FALSE);
    glViewport(rect.left, rect.bottom, rect.width, rect.height);
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glRasterPos2f(-1, -1);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glPixelStorei(GL_UNPACK_SKIP_ROWS, 0);
    glPixelStorei(GL_UNPACK_SKIP_PIXELS, 0);
    // It has another size while the window is being resized
    glPixelZoom(static_cast<float>(rect.width) / static_cast<float>(width),
                static_cast<float>(rect.height) / static_cast<float>(height));
    glDrawPixels(width, height, GL_RGB, GL_UNSIGNED_BYTE, rgb);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glPopClientAttrib();
    glPopAttrib();
}

void draw_labels(const mjrRect& rect, const mjvScene& scn, const mjrContext& con)
{
    float view[16], projection[16];
    glGetFloatv(GL_MODELVIEW_MATRIX, view);
    glGetFloatv(GL_PROJECTION_MATRIX, projection);
    auto transform = [](const float m[16], const float (&p)[4], float (&result)[4]) {
        for (int i = 0; i < 4; i++)
            result[i] = m[i]*p[0] + m[4 + i]*p[1] + m[8 + i]*p[2] + m[12 + i]*p[3];
    };
    glPushAttrib(GL_ALL_ATTRIB_BITS);  // mjr_text() changes them, and the matrices
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glViewport(rect.left, rect.bottom, rect.width, rect.height);
    for (int i = 0; i < scn.ngeom; i++)
    {
        const mjvGeom& geom = scn.geoms[i];
        if (!geom.label[0])
            continue;
        float in_camera[4], p[4];
        transform(view, {geom.pos[0], geom.pos[1], geom.pos[2], 1}, in_camera);
        transform(projection, in_camera, p);
        const float x = p[0]/p[3], y = p[1]/p[3];
        if (p[3] > 0 && std::abs(x) < 1 && std::abs(y) < 1)
            mjr_text(mjFONT_SHADOW, geom.label, &con, 0.5f*(x + 1), 0.5f*(y + 1), 1, 1, 1);
    }
    glMatrixMode(GL_MODELVIEW);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glPopAttrib();
}

}  // namespace DQ_robotics_extensions

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoCenterOfMass.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace DQ_robotics_extensions
{

namespace
{
using std::numbers::pi;

/**
 * @brief The unit sphere, as triangles, with the color of the square of each one: 8 squares around and
 *        4 from top to bottom.
 */
struct ChessSphere
{
    std::vector<std::array<float, 3>> vertices;  // they are also the normals
    std::vector<char> is_white;

    ChessSphere()
    {
        constexpr int SQUARES_AROUND = 8, SQUARES_DOWN = 4, DIVISIONS = 6;  // triangles per side of a square
        constexpr int SLICES = SQUARES_AROUND * DIVISIONS, STACKS = SQUARES_DOWN * DIVISIONS;
        auto vertex = [](const int& stack, const int& slice) -> std::array<float, 3> {
            const double latitude = pi * stack / STACKS - pi / 2, longitude = 2 * pi * slice / SLICES;
            return {static_cast<float>(std::cos(latitude) * std::cos(longitude)),
                    static_cast<float>(std::cos(latitude) * std::sin(longitude)),
                    static_cast<float>(std::sin(latitude))};
        };
        for (int i = 0; i < STACKS; i++)
            for (int j = 0; j < SLICES; j++)
            {
                const auto a = vertex(i, j), b = vertex(i, j + 1), c = vertex(i + 1, j + 1), d = vertex(i + 1, j);
                vertices.insert(vertices.end(), {a, b, c, a, c, d});  // counterclockwise, seen from outside
                is_white.insert(is_white.end(), 6, (i / DIVISIONS + j / DIVISIONS) % 2);
            }
    }
};

void draw_sphere(const CenterOfMassMarker& marker, const float eye[3], const double& alpha)
{
    static const ChessSphere sphere;
    const float p[3] = {static_cast<float>(marker.position[0]), static_cast<float>(marker.position[1]),
                        static_cast<float>(marker.position[2])};
    const float r = static_cast<float>(marker.radius);
    glEnable(GL_CULL_FACE);  // only the front half, so that the pattern of the back is not mixed with it
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glBegin(GL_TRIANGLES);
    for (std::size_t i = 0; i < sphere.vertices.size(); i++)
    {
        const auto& n = sphere.vertices[i];
        const float v[3] = {p[0] + r * n[0], p[1] + r * n[1], p[2] + r * n[2]};
        // Darker towards the edge, as with a light at the camera
        const float to_eye[3] = {eye[0] - v[0], eye[1] - v[1], eye[2] - v[2]};
        const float distance = std::sqrt(to_eye[0]*to_eye[0] + to_eye[1]*to_eye[1] + to_eye[2]*to_eye[2]);
        const float cosine = (n[0]*to_eye[0] + n[1]*to_eye[1] + n[2]*to_eye[2]) / std::max(distance, 1e-6f);
        const float light = 0.5f + 0.5f * std::max(cosine, 0.0f);
        const float gray = sphere.is_white[i] ? light : 0.08f * light;
        glColor4f(gray, gray, gray, static_cast<float>(alpha));
        glVertex3fv(v);
    }
    glEnd();
    glDisable(GL_CULL_FACE);
}

void draw_projection(const CenterOfMassMarker& marker, const double& alpha)
{
    auto yellow = [&alpha]() { glColor4d(1.0, 0.85, 0.1, alpha); };
    // The line, from the bottom of the sphere
    const double bottom = marker.position[2] - marker.radius;
    if (bottom > marker.ground[2])
    {
        glLineWidth(2.0f);
        yellow();
        glBegin(GL_LINES);
        glVertex3d(marker.position[0], marker.position[1], bottom);
        glVertex3d(marker.ground[0], marker.ground[1], marker.ground[2]);
        glEnd();
    }

    // The disc, on the surface, with four black and white quarters and a yellow outline, to be seen on any
    // floor and in the shadow of the robot
    mjtNum u[3], v[3];
    const mjtNum x[3] = {1, 0, 0}, y[3] = {0, 1, 0};
    mju_cross(v, marker.normal, std::abs(marker.normal[0]) < 0.9 ? x : y);
    mju_normalize3(v);
    mju_cross(u, v, marker.normal);
    constexpr int SEGMENTS = 32;
    const double radius = marker.projection_radius, inner_radius = 0.85 * radius;
    auto vertex = [&](const double& distance, const double& angle) {
        mjtNum p[3];
        for (int k = 0; k < 3; k++)
            p[k] = marker.ground[k] + 0.001 * marker.normal[k]
                   + distance * (std::cos(angle) * u[k] + std::sin(angle) * v[k]);
        glVertex3d(p[0], p[1], p[2]);
    };
    glBegin(GL_TRIANGLES);
    for (int i = 0; i < SEGMENTS; i++)
    {
        const double angle = 2 * pi * i / SEGMENTS, next_angle = 2 * pi * (i + 1) / SEGMENTS;
        const double gray = (4 * i / SEGMENTS) % 2 ? 1.0 : 0.05;
        glColor4d(gray, gray, gray, alpha);
        vertex(0, 0);
        vertex(inner_radius, angle);
        vertex(inner_radius, next_angle);
        yellow();
        vertex(inner_radius, angle);
        vertex(radius, angle);
        vertex(radius, next_angle);
        vertex(inner_radius, angle);
        vertex(radius, next_angle);
        vertex(inner_radius, next_angle);
    }
    glEnd();
    // From far away the outline is thinner than a pixel: this line keeps it continuous
    glLineWidth(2.0f);
    yellow();
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < SEGMENTS; i++)
        vertex(radius, 2 * pi * i / SEGMENTS);
    glEnd();
}
}  // namespace

void project_on_ground(const mjModel* m, const mjData* d, const int& root, const mjtNum point[3],
                       mjtNum ground[3], mjtNum normal[3])
{
    const mjtNum down[3] = {0, 0, -1};
    mjtNum nearest = -1;
    for (int g = 0; g < m->ngeom; g++)
    {
        if (m->body_rootid[m->geom_bodyid[g]] == root || (m->geom_contype[g] == 0 && m->geom_conaffinity[g] == 0))
            continue;
        mjtNum distance = -1, n[3] = {0, 0, 1};
        switch (m->geom_type[g])
        {
        case mjGEOM_PLANE:
        case mjGEOM_SPHERE:
        case mjGEOM_CAPSULE:
        case mjGEOM_ELLIPSOID:
        case mjGEOM_CYLINDER:
        case mjGEOM_BOX:
            distance = mju_rayGeom(d->geom_xpos + 3 * g, d->geom_xmat + 9 * g, m->geom_size + 3 * g, point, down,
                                   m->geom_type[g], n);
            break;
        case mjGEOM_MESH:
            distance = mj_rayMesh(m, d, g, point, down, n);
            break;
        case mjGEOM_HFIELD:
            distance = mj_rayHfield(m, d, g, point, down, n);
            break;
        default:
            break;
        }
        if (distance >= 0 && (nearest < 0 || distance < nearest))
        {
            nearest = distance;
            mju_copy3(normal, n);
        }
    }
    mju_copy3(ground, point);
    ground[2] = nearest >= 0 ? point[2] - nearest : 0;
    if (nearest < 0 || mju_normalize3(normal) == 0)
    {
        normal[0] = normal[1] = 0;
        normal[2] = 1;
    }
    if (normal[2] < 0)
        mju_scl3(normal, normal, -1);
}

void draw_over_scene(const mjvScene& scn, const std::function<void(const double& factor)>& draw)
{
    // Those views replace the colors of the scene
    if (scn.flags[mjRND_DEPTH] || scn.flags[mjRND_SEGMENT])
        return;
    glPushAttrib(GL_ENABLE_BIT | GL_LINE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT
                 | GL_POLYGON_BIT | GL_LIGHTING_BIT | GL_POINT_BIT);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE);
    glShadeModel(GL_SMOOTH);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);  // also in the wireframe view
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    // The depth of MuJoCo is reversed (the nearest has the greatest value). First the hidden parts of the
    // markers, fainter, and then the visible ones.
    for (const bool visible : {false, true})
    {
        glDepthFunc(visible ? GL_GEQUAL : GL_LESS);
        draw(visible ? 1.0 : 0.5);
    }
    glPopAttrib();
}

void draw_centers_of_mass(const mjvScene& scn, const std::vector<CenterOfMassMarker>& markers)
{
    if (markers.empty())
        return;
    float eye[3];
    for (int k = 0; k < 3; k++)
        eye[k] = 0.5f * (scn.camera[0].pos[k] + scn.camera[1].pos[k]);
    draw_over_scene(scn, [&](const double& factor) {
        for (const CenterOfMassMarker& marker : markers)
        {
            if (marker.projected)
                draw_projection(marker, factor);
            draw_sphere(marker, eye, factor * marker.opacity);
        }
    });
}

}  // namespace DQ_robotics_extensions

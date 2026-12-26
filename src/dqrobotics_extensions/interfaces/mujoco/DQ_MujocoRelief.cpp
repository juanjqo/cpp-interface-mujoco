/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoRelief.h"
#include <math/mat3.h>
#include <math/quat.h>
#include <math/vec2.h>
#include <math/vec3.h>
#include <algorithm>
#include <cmath>
#include <functional>

namespace DQ_robotics_extensions
{

namespace
{

using filament::math::float2;
using filament::math::float3;
using filament::math::mat3f;
using filament::math::quatf;

constexpr float pi = 3.14159265f;
constexpr float sharp_edge = 0.8f;  // cosine between the normals of a face and a vertex, as in MuJoCo's renderer

struct Vertex
{
    float3 position, normal;
    float2 uv;
};

/**
 * @brief add_triangle adds a triangle. The sides of the image are the directions in which u and v change on it.
 */
void add_triangle(ReliefMesh& mesh, Vertex a, Vertex b, Vertex c)
{
    if (dot(cross(b.position - a.position, c.position - a.position), a.normal + b.normal + c.normal) < 0)
        std::swap(b, c);  // it is seen from outside
    const float3 side1 = b.position - a.position, side2 = c.position - a.position;
    const float2 uv1 = b.uv - a.uv, uv2 = c.uv - a.uv;
    const float det = uv1.x*uv2.y - uv2.x*uv1.y;
    float3 right{0}, up{0};
    if (std::abs(det) > 1e-12f)
    {
        right = (side1*uv2.y - side2*uv1.y) / det;
        up = (side1*uv2.x - side2*uv1.x) / det;  // v goes down in the image
    }
    for (const Vertex& vertex : {a, b, c})
    {
        const float3& n = vertex.normal;
        float3 tangent = right - n*dot(n, right);
        if (!(length(tangent) > 1e-9f))  // the image is stretched here: any direction
            tangent = cross(std::abs(n.z) < 0.9f ? float3{0, 0, 1} : float3{1, 0, 0}, n);
        tangent = normalize(tangent);
        float3 bitangent = cross(n, tangent);
        if (dot(bitangent, up) < 0)  // the image is seen as in a mirror
            bitangent = -bitangent;
        const quatf q = mat3f::packTangentFrame({tangent, -bitangent, n});  // the shaders of Filament change its sign
        mesh.positions.push_back({vertex.position.x, vertex.position.y, vertex.position.z});
        mesh.tangents.push_back({q.x, q.y, q.z, q.w});
        mesh.uvs.push_back({vertex.uv.x, vertex.uv.y});
    }
}

/**
 * @brief add_surface adds a surface given by its points, with two parameters from 0 to 1.
 */
void add_surface(ReliefMesh& mesh, const int& columns, const int& rows, const std::function<Vertex(float, float)>& point)
{
    for (int i = 0; i < columns; i++)
        for (int j = 0; j < rows; j++)
        {
            const float s0 = static_cast<float>(i)/columns, s1 = static_cast<float>(i + 1)/columns;
            const float t0 = static_cast<float>(j)/rows, t1 = static_cast<float>(j + 1)/rows;
            const Vertex a = point(s0, t0), b = point(s1, t0), c = point(s1, t1), d = point(s0, t1);
            // At the pole of a sphere, a side is only a point
            if (length(b.position - a.position) > 1e-9f)
                add_triangle(mesh, a, b, c);
            if (length(d.position - c.position) > 1e-9f)
                add_triangle(mesh, a, c, d);
        }
}

float3 read3(const float* values, const int& i) { return {values[3*i], values[3*i + 1], values[3*i + 2]}; }

void add_mesh(ReliefMesh& mesh, const mjModel* m, const int& id)
{
    const float* positions = m->mesh_vert + 3*m->mesh_vertadr[id];
    const float* normals = m->mesh_normal + 3*m->mesh_normaladr[id];
    const float* uvs = m->mesh_texcoordadr[id] >= 0 ? m->mesh_texcoord + 2*m->mesh_texcoordadr[id] : nullptr;
    for (int face = m->mesh_faceadr[id]; face < m->mesh_faceadr[id] + m->mesh_facenum[id]; face++)
    {
        Vertex v[3];
        for (int k = 0; k < 3; k++)
        {
            v[k].position = read3(positions, m->mesh_face[3*face + k]);
            v[k].normal = read3(normals, m->mesh_facenormal[3*face + k]);
            const int i = uvs ? m->mesh_facetexcoord[3*face + k] : 0;
            v[k].uv = uvs ? float2{uvs[2*i], uvs[2*i + 1]} : float2{0.5f*v[k].position.x, -0.5f*v[k].position.y};
        }
        const float3 normal = cross(v[1].position - v[0].position, v[2].position - v[0].position);
        if (!(length(normal) > 0))
            continue;
        for (Vertex& vertex : v)
            if (!uvs && dot(normalize(normal), vertex.normal) < sharp_edge)
                vertex.normal = normalize(normal);
        add_triangle(mesh, v[0], v[1], v[2]);
    }
}
}  // namespace

bool has_relief_mesh(const mjtGeom& type)
{
    return type == mjGEOM_PLANE || type == mjGEOM_BOX || type == mjGEOM_SPHERE || type == mjGEOM_ELLIPSOID || type == mjGEOM_CYLINDER
           || type == mjGEOM_CAPSULE || type == mjGEOM_MESH;
}

ReliefMesh make_relief_mesh(const mjModel* m, const mjtGeom& type, const mjtNum size[3], const int& mesh)
{
    ReliefMesh relief;
    const float x = static_cast<float>(size[0]);
    const float y = static_cast<float>(size[1]);
    const float z = static_cast<float>(size[2]);
    // Finer than the shapes without relief: the directions of the image change along the round ones
    const int slices = std::max(48, m->vis.quality.numslices), stacks = std::max(24, m->vis.quality.numstacks);
    auto around = [](const float& u) { return float3{std::cos(2*pi*u), std::sin(2*pi*u), 0}; };
    switch (type)
    {
    case mjGEOM_PLANE:
        if (x > 0 && y > 0)
            add_surface(relief, 1, 1, [&](float s, float t) {
                return Vertex{{(2*s - 1)*x, (2*t - 1)*y, 0}, {0, 0, 1}, {s, 1 - t}};
            });
        else
            add_surface(relief, 2*slices, 1, [&](float s, float t) {
                const float3 p = t*around(s);
                return Vertex{p, {0, 0, 1}, {0.5f + 0.5f*p.x, 0.5f - 0.5f*p.y}};
            });
        break;
    case mjGEOM_BOX:
        for (const float side : {1.0f, -1.0f})
        {
            auto add_face = [&](const float3& normal, const std::function<float3(float, float)>& point) {
                add_surface(relief, 1, 1, [&](float s, float t) {
                    return Vertex{point(2*s - 1, 2*t - 1)*float3{x, y, z}, normal, {s, 1 - t}};
                });
            };
            add_face({side, 0, 0}, [&](float a, float b) { return float3{side, a, b}; });
            add_face({0, side, 0}, [&](float a, float b) { return float3{a, side, b}; });
            add_face({0, 0, side}, [&](float a, float b) { return float3{a, b, side}; });
        }
        break;
    case mjGEOM_SPHERE:
    case mjGEOM_ELLIPSOID:
    {
        const float3 radii = type == mjGEOM_SPHERE ? float3{x, x, x} : float3{x, y, z};
        add_surface(relief, slices, stacks, [&](float s, float t) {
            const float3 p = std::sin(pi*t)*around(s) + float3{0, 0, std::cos(pi*t)};
            return Vertex{p*radii, normalize(p/radii), {s, t}};
        });
        break;
    }
    case mjGEOM_CYLINDER:
    case mjGEOM_CAPSULE:
        add_surface(relief, slices, 1, [&](float s, float t) {
            return Vertex{x*around(s) + float3{0, 0, (2*t - 1)*y}, around(s), {s, 1 - t}};
        });
        for (const float side : {1.0f, -1.0f})
            if (type == mjGEOM_CYLINDER)
                add_surface(relief, slices, 1, [&](float s, float t) {  // the bottom one is the top one, turned around x
                    const float3 p = t*around(s);
                    return Vertex{{x*p.x, side*x*p.y, side*y}, {0, 0, side}, {0.5f + 0.5f*p.x, 0.5f + 0.5f*p.y}};
                });
            else
                add_surface(relief, slices, stacks/2, [&](float s, float t) {
                    const float3 p = std::sin(0.5f*pi*t)*around(s) + float3{0, 0, side*std::cos(0.5f*pi*t)};
                    return Vertex{x*p + float3{0, 0, side*y}, p, {s, side > 0 ? 1 - t : t}};
                });
        break;
    case mjGEOM_MESH:
        if (mesh >= 0)
            add_mesh(relief, m, mesh);
        break;
    default:
        break;
    }
    return relief;
}

void turn_normal_map(unsigned char* pixels, const std::size_t& count, const int& channels)
{
    for (std::size_t i = 0; i < count; i++)
    {
        unsigned char* pixel = pixels + i*channels;
        const unsigned char x = pixel[0], y = pixel[1];
        pixel[0] = static_cast<unsigned char>(255 - y);
        pixel[1] = static_cast<unsigned char>(255 - x);
    }
}

}  // namespace DQ_robotics_extensions

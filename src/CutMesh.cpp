/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "CutMesh.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace mujoco_stage
{

using Eigen::Vector2d;
using Eigen::Vector3d;
using Corner = CutMesh::Corner;

std::pair<double, double> CutMesh::range(const Vector3d& normal, const double& distance) const
{
    double least = std::numeric_limits<double>::infinity(), greatest = -least;
    for (const Face& face : faces)
        for (const Corner& corner : face)
        {
            const double d = normal.dot(vertices[corner.vertex]) - distance;
            least = std::min(least, d);
            greatest = std::max(greatest, d);
        }
    return {least, greatest};
}

std::pair<double, Vector3d> CutMesh::volume(const Vector3d& point) const
{
    double total = 0;
    Vector3d center = Vector3d::Zero();
    for (const Face& face : faces)
    {
        const Vector3d a = vertices[face[0].vertex] - point, b = vertices[face[1].vertex] - point, c = vertices[face[2].vertex] - point;
        const double part = a.dot(b.cross(c))/6;
        total += part;
        center += 0.25*part*(a + b + c);
    }
    return {total, std::abs(total) > 0 ? Vector3d(point + center/total) : point};
}

double CutMesh::least_inertia(const Vector3d& point) const
{
    const auto [total, center] = volume(point);
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
    for (const Face& face : faces)
    {
        const Vector3d a = vertices[face[0].vertex] - point, b = vertices[face[1].vertex] - point, c = vertices[face[2].vertex] - point;
        const Vector3d sum = a + b + c;
        second += a.dot(b.cross(c))/120*(a*a.transpose() + b*b.transpose() + c*c.transpose() + sum*sum.transpose());
    }
    second -= total*(center - point)*(center - point).transpose();
    const Vector3d along = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(second, Eigen::EigenvaluesOnly).eigenvalues().cwiseAbs();
    return along.sum() - along.maxCoeff();
}

void CutMesh::move(const Vector3d& translation)
{
    for (Vector3d& vertex : vertices)
        vertex += translation;
}

//--------------------------------------------------------------------------------------------------
// The shapes
//--------------------------------------------------------------------------------------------------

namespace
{
constexpr int SLICES = 48, STACKS = 24;  // of the round shapes

void add_quad(CutMesh& mesh, const Corner& a, const Corner& b, const Corner& c, const Corner& d)
{
    // The poles have two corners in the same vertex
    if (a.vertex != b.vertex && b.vertex != c.vertex && c.vertex != a.vertex)
        mesh.faces.push_back({a, b, c});
    if (a.vertex != c.vertex && c.vertex != d.vertex && d.vertex != a.vertex)
        mesh.faces.push_back({a, c, d});
}

CutMesh box(const Vector3d& size)
{
    CutMesh mesh;
    for (int i = 0; i < 8; i++)
        mesh.vertices.push_back({i & 1 ? size[0] : -size[0], i & 2 ? size[1] : -size[1], i & 4 ? size[2] : -size[2]});
    for (int axis = 0; axis < 3; axis++)
        for (const int side : {-1, 1})
        {
            // As MuJoCo puts the image: along the two other axes, in their order
            const int u = axis == 0 ? 1 : 0, v = axis == 2 ? 1 : 2;
            auto corner = [&](const int& at_u, const int& at_v) {
                Corner c;
                c.vertex = (side > 0) << axis | at_u << u | at_v << v;
                c.normal = side*Vector3d::Unit(axis);
                c.texcoord = {at_u, 1 - at_v};
                return c;
            };
            const bool same_way = (axis == 1) != (side > 0);  // whether u, v and the normal are a right-handed frame
            if (same_way)
                add_quad(mesh, corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1));
            else
                add_quad(mesh, corner(0, 1), corner(1, 1), corner(1, 0), corner(0, 0));
        }
    return mesh;
}

/// A shape that turns around the z axis, by the points of its profile, from below: the radius, the height, the normal and the
/// vertical place in the image. Two points at the same place are an edge
struct ProfilePoint
{
    double radius, height;
    Vector2d normal;
    double v;
    bool is_disk = false;  // the image is seen from above
};
CutMesh turned(const std::vector<ProfilePoint>& profile, const Vector2d& scale)
{
    CutMesh mesh;
    std::vector<int> first;  // vertex of each ring
    for (std::size_t i = 0; i < profile.size(); i++)
    {
        const ProfilePoint& p = profile[i];
        if (i > 0 && p.radius == profile[i - 1].radius && p.height == profile[i - 1].height)
        {
            first.push_back(first.back());
            continue;
        }
        first.push_back(static_cast<int>(mesh.vertices.size()));
        for (int k = 0; k < (p.radius > 0 ? SLICES : 1); k++)
        {
            const double angle = 2*mjPI*k/SLICES;
            mesh.vertices.push_back({scale[0]*p.radius*std::cos(angle), scale[1]*p.radius*std::sin(angle), p.height});
        }
    }
    auto corner = [&](const std::size_t& i, const int& k) {
        const ProfilePoint& p = profile[i];
        const double angle = 2*mjPI*k/SLICES;
        Corner c;
        c.vertex = first[i] + (p.radius > 0 ? k % SLICES : 0);
        c.normal = Vector3d(p.normal[0]*std::cos(angle)/scale[0], p.normal[0]*std::sin(angle)/scale[1], p.normal[1]).normalized();
        c.texcoord = {static_cast<double>(k)/SLICES, p.v};
        if (p.is_disk)
            c.texcoord = {0.5 + 0.5*p.radius*std::cos(angle), 0.5 + 0.5*p.radius*std::sin(angle)};
        return c;
    };
    for (std::size_t i = 0; i + 1 < profile.size(); i++)
        for (int k = 0; first[i] != first[i + 1] && k < SLICES; k++)
            add_quad(mesh, corner(i, k), corner(i, k + 1), corner(i + 1, k + 1), corner(i + 1, k));
    return mesh;
}

CutMesh ellipsoid(const Vector3d& size)
{
    std::vector<ProfilePoint> profile;
    for (int i = 0; i <= STACKS; i++)
    {
        const double angle = -mjPI/2 + mjPI*i/STACKS;
        const bool pole = i == 0 || i == STACKS;
        profile.push_back({pole ? 0 : std::cos(angle), size[2]*std::sin(angle), {std::cos(angle), std::sin(angle)/size[2]},
                           1.0 - static_cast<double>(i)/STACKS});
    }
    return turned(profile, {size[0], size[1]});
}

CutMesh cylinder(const double& radius, const double& half_length)
{
    return turned({{0, -half_length, {0, -1}, 0, true}, {1, -half_length, {0, -1}, 0, true},
                   {1, -half_length, {1, 0}, 1}, {1, half_length, {1, 0}, 0},
                   {1, half_length, {0, 1}, 0, true}, {0, half_length, {0, 1}, 0, true}}, {radius, radius});
}

CutMesh capsule(const double& radius, const double& half_length)
{
    std::vector<ProfilePoint> profile;
    for (const int side : {-1, 1})
        for (int i = 0; i <= STACKS/2; i++)
        {
            const double angle = (side < 0 ? -mjPI/2 : 0) + mjPI*i/STACKS;
            const bool pole = i == (side < 0 ? 0 : STACKS/2);
            profile.push_back({pole ? 0 : std::cos(angle), side*half_length + radius*std::sin(angle), {std::cos(angle), std::sin(angle)/radius},
                               1.0 - (0.5*(side > 0) + static_cast<double>(i)/STACKS)});
        }
    return turned(profile, {radius, radius});
}

CutMesh loaded_mesh(const mjModel* m, const int& geom)
{
    const int id = m->geom_dataid[geom];
    CutMesh mesh;
    // The files repeat the vertices where the normals or the image change
    std::map<std::array<float, 3>, int> welded;
    std::vector<int> vertex_of;
    for (int i = 0; i < m->mesh_vertnum[id]; i++)
    {
        const float* v = m->mesh_vert + 3*(m->mesh_vertadr[id] + i);
        const auto [it, is_new] = welded.try_emplace({v[0], v[1], v[2]}, static_cast<int>(mesh.vertices.size()));
        if (is_new)
            mesh.vertices.push_back({v[0], v[1], v[2]});
        vertex_of.push_back(it->second);
    }
    const bool has_texcoords = m->mesh_texcoordadr[id] >= 0;
    // Without them, the image is seen from above, as large as the mesh
    const mjtNum* size = m->geom_size + 3*geom;
    const Vector2d half(std::max(1e-9, size[0]), std::max(1e-9, size[1]));
    for (int f = 0; f < m->mesh_facenum[id]; f++)
    {
        const int face = 3*(m->mesh_faceadr[id] + f);
        CutMesh::Face corners;
        for (int k = 0; k < 3; k++)
        {
            Corner& c = corners[k];
            c.vertex = vertex_of[m->mesh_face[face + k]];
            const float* n = m->mesh_normal + 3*(m->mesh_normaladr[id] + m->mesh_facenormal[face + k]);
            c.normal = {n[0], n[1], n[2]};
            const Vector3d& p = mesh.vertices[c.vertex];
            if (!has_texcoords)
                c.texcoord = {0.5*p[0]/half[0] - 0.5, -0.5*p[1]/half[1] - 0.5};
            else
            {
                const float* t = m->mesh_texcoord + 2*(m->mesh_texcoordadr[id] + m->mesh_facetexcoord[face + k]);
                c.texcoord = {t[0], t[1]};
            }
        }
        if (corners[0].vertex != corners[1].vertex && corners[1].vertex != corners[2].vertex && corners[2].vertex != corners[0].vertex)
            mesh.faces.push_back(corners);
    }
    return mesh;
}
}

CutMesh mesh_of_geom(const mjModel* m, const int& geom)
{
    const mjtNum* size = m->geom_size + 3*geom;
    CutMesh mesh;
    switch (m->geom_type[geom])
    {
    case mjGEOM_BOX:       mesh = box({size[0], size[1], size[2]}); break;
    case mjGEOM_SPHERE:    mesh = ellipsoid({size[0], size[0], size[0]}); break;
    case mjGEOM_ELLIPSOID: mesh = ellipsoid({size[0], size[1], size[2]}); break;
    case mjGEOM_CYLINDER:  mesh = cylinder(size[0], size[1]); break;
    case mjGEOM_CAPSULE:   mesh = capsule(size[0], size[1]); break;
    case mjGEOM_MESH:      mesh = loaded_mesh(m, geom); break;
    default:               return mesh;
    }
    const mjtNum* q = m->geom_quat + 4*geom;
    const mjtNum* p = m->geom_pos + 3*geom;
    const Eigen::Matrix3d r = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();
    for (Vector3d& vertex : mesh.vertices)
        vertex = r*vertex + Vector3d(p[0], p[1], p[2]);
    for (CutMesh::Face& face : mesh.faces)
        for (Corner& corner : face)
            corner.normal = r*corner.normal;
    return mesh;
}

//--------------------------------------------------------------------------------------------------
// The cut
//--------------------------------------------------------------------------------------------------

namespace
{
double cross(const Vector2d& a, const Vector2d& b, const Vector2d& c)
{
    return (b[0] - a[0])*(c[1] - a[1]) - (b[1] - a[1])*(c[0] - a[0]);
}

double area_of(const std::vector<int>& loop, const std::vector<Vector2d>& points)
{
    double area = 0;
    for (std::size_t i = 0; i < loop.size(); i++)
        area += cross(points[loop[0]], points[loop[i]], points[loop[(i + 1) % loop.size()]]);
    return 0.5*area;
}

bool is_inside(const Vector2d& p, const std::vector<int>& loop, const std::vector<Vector2d>& points)
{
    bool inside = false;
    for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
    {
        const Vector2d &a = points[loop[i]], &b = points[loop[j]];
        if ((a[1] > p[1]) != (b[1] > p[1]) && p[0] < (b[0] - a[0])*(p[1] - a[1])/(b[1] - a[1]) + a[0])
            inside = !inside;
    }
    return inside;
}

/// Joins the segments of a section, each one from a point to another, in closed loops
std::vector<std::vector<int>> loops_of(const std::vector<std::array<int, 2>>& segments, const std::vector<Vector3d>& points,
                                       const double& tolerance)
{
    std::multimap<int, std::size_t> starts;
    for (std::size_t i = 0; i < segments.size(); i++)
        starts.emplace(segments[i][0], i);
    std::vector<char> has_previous(points.size(), 0), used(segments.size(), 0);
    for (const auto& segment : segments)
        has_previous[segment[1]] = 1;
    std::vector<std::vector<int>> loops, open;
    auto follow = [&](std::size_t i) {
        std::vector<int> chain = {segments[i][0]};
        while (true)
        {
            used[i] = 1;
            if (segments[i][1] == chain.front())
            {
                loops.push_back(std::move(chain));
                return;
            }
            chain.push_back(segments[i][1]);
            const auto [begin, end] = starts.equal_range(chain.back());
            const auto next = std::find_if(begin, end, [&](const auto& x) { return !used[x.second]; });
            if (next == end)
                break;
            i = next->second;
        }
        open.push_back(std::move(chain));
    };
    for (std::size_t i = 0; i < segments.size(); i++)  // first those that are not closed, from their beginning
        if (!used[i] && !has_previous[segments[i][0]])
            follow(i);
    for (std::size_t i = 0; i < segments.size(); i++)
        if (!used[i])
            follow(i);
    // The face of a previous cut does not have the points that are in the middle of a side, so the ends only are at the same place
    while (!open.empty())
    {
        double least = std::numeric_limits<double>::infinity();
        std::size_t from = 0, to = 0;
        for (std::size_t i = 0; i < open.size(); i++)
            for (std::size_t j = 0; j < open.size(); j++)
                if (const double d = (points[open[i].back()] - points[open[j].front()]).norm(); d < least)
                {
                    least = d;
                    from = i;
                    to = j;
                }
        if (least > tolerance)
            break;  // the surface is open there
        if (from == to)
            loops.push_back(open[from]);
        else
            open[from].insert(open[from].end(), open[to].begin(), open[to].end());
        open.erase(open.begin() + static_cast<std::ptrdiff_t>(to));
    }
    return loops;
}

/// Joins a hole to the polygon that has it, with a line that goes and comes back
void join_hole(std::vector<int>& polygon, const std::vector<int>& hole, const std::vector<Vector2d>& points)
{
    std::size_t rightmost = 0;
    for (std::size_t i = 1; i < hole.size(); i++)
        if (points[hole[i]][0] > points[hole[rightmost]][0])
            rightmost = i;
    const Vector2d m = points[hole[rightmost]];
    // What a ray to the right finds first
    double nearest = std::numeric_limits<double>::infinity();
    std::size_t bridge = polygon.size();
    for (std::size_t i = 0; i < polygon.size(); i++)
    {
        const Vector2d &a = points[polygon[i]], &b = points[polygon[(i + 1) % polygon.size()]];
        if (!(a[1] <= m[1] && b[1] >= m[1]) || a[1] == b[1])
            continue;  // the inside is at the left of the sides that go up
        const double x = a[0] + (m[1] - a[1])*(b[0] - a[0])/(b[1] - a[1]);
        if (x >= m[0] && x < nearest)
        {
            nearest = x;
            bridge = a[0] > b[0] ? i : (i + 1) % polygon.size();
        }
    }
    if (bridge == polygon.size())
        return;
    // Unless another corner is in the way
    const Vector2d hit(nearest, m[1]), end = points[polygon[bridge]];
    const bool above = end[1] > m[1];
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < polygon.size(); i++)
    {
        const Vector2d& p = points[polygon[i]];
        const Vector2d &a = above ? hit : end, &b = above ? end : hit;
        if (p == end || p[0] < m[0] || cross(m, a, p) < 0 || cross(a, b, p) < 0 || cross(b, m, p) < 0)
            continue;
        const double slope = std::abs(p[1] - m[1])/std::max(p[0] - m[0], 1e-300);
        if (slope < best)
        {
            best = slope;
            bridge = i;
        }
    }
    std::vector<int> path;
    for (std::size_t i = 0; i <= hole.size(); i++)
        path.push_back(hole[(rightmost + i) % hole.size()]);
    path.push_back(polygon[bridge]);
    polygon.insert(polygon.begin() + static_cast<std::ptrdiff_t>(bridge) + 1, path.begin(), path.end());
}

/// The triangles of a polygon, counterclockwise: it cuts its ears, one by one
void fill_polygon(std::vector<int> polygon, const std::vector<Vector2d>& points, std::vector<std::array<int, 3>>& triangles)
{
    const double flat = 1e-10*std::abs(area_of(polygon, points));
    while (polygon.size() >= 3)
    {
        const std::size_t n = polygon.size();
        std::size_t ear = n, least = 0;
        double best = -std::numeric_limits<double>::infinity();
        double least_area = std::numeric_limits<double>::infinity();
        bool is_flat = false;
        for (std::size_t i = 0; i < n; i++)
        {
            const Vector2d &a = points[polygon[(i + n - 1) % n]], &b = points[polygon[i]], &c = points[polygon[(i + 1) % n]];
            const double area = cross(a, b, c);
            if (std::abs(area) <= flat)
            {
                ear = i;
                is_flat = true;
                break;
            }
            if (std::abs(area) < least_area)
            {
                least_area = std::abs(area);
                least = i;
            }
            if (area < 0)
                continue;
            // The one with the best shape, of those without another corner
            const double shape = area/std::max({(b - a).squaredNorm(), (c - b).squaredNorm(), (a - c).squaredNorm()});
            if (shape <= best)
                continue;
            const bool is_free = std::none_of(polygon.begin(), polygon.end(), [&](const int& k) {
                const Vector2d& p = points[k];
                return p != a && p != b && p != c && cross(a, b, p) >= 0 && cross(b, c, p) >= 0 && cross(c, a, p) >= 0;
            });
            if (is_free)
            {
                best = shape;
                ear = i;
            }
        }
        if (ear == n)
            ear = least;  // two points that are almost at the same place can be in the other order: any small one
        if (!is_flat)
            triangles.push_back({polygon[(ear + n - 1) % n], polygon[ear], polygon[(ear + 1) % n]});
        polygon.erase(polygon.begin() + static_cast<std::ptrdiff_t>(ear));
    }
}

/// Without the vertices that it does not use
void remove_unused_vertices(CutMesh& mesh)
{
    std::vector<int> new_index(mesh.vertices.size(), -1);
    std::vector<Vector3d> vertices;
    for (CutMesh::Face& face : mesh.faces)
        for (Corner& corner : face)
        {
            int& index = new_index[corner.vertex];
            if (index < 0)
            {
                index = static_cast<int>(vertices.size());
                vertices.push_back(mesh.vertices[corner.vertex]);
            }
            corner.vertex = index;
        }
    mesh.vertices = std::move(vertices);
}
}

CutPieces cut_mesh(const CutMesh& mesh, const Vector3d& normal, const double& distance)
{
    CutPieces pieces;
    std::vector<Vector3d> vertices = mesh.vertices;
    std::vector<double> d;
    for (const Vector3d& vertex : vertices)
        d.push_back(normal.dot(vertex) - distance);
    // The point where an edge crosses the plane, the same one for the triangles that share it
    std::map<std::pair<int, int>, int> crossings;
    auto cross_edge = [&](const Corner& a, const Corner& b) {
        const auto key = std::minmax(a.vertex, b.vertex);
        const auto [it, is_new] = crossings.try_emplace({key.first, key.second}, static_cast<int>(vertices.size()));
        if (is_new)
        {
            const double t = d[key.first]/(d[key.first] - d[key.second]);
            const Vector3d p = vertices[key.first] + t*(vertices[key.second] - vertices[key.first]);
            vertices.push_back(p);
        }
        const double t = d[a.vertex]/(d[a.vertex] - d[b.vertex]);
        Corner c;
        c.vertex = it->second;
        c.normal = (1 - t)*a.normal + t*b.normal;
        c.normal = c.normal.norm() > 1e-6 ? c.normal.normalized() : a.normal;
        c.texcoord = (1 - t)*a.texcoord + t*b.texcoord;
        return c;
    };
    std::vector<std::array<int, 2>> segments;  // around the section, counterclockwise seen from the front
    for (const CutMesh::Face& face : mesh.faces)
    {
        const bool front[3] = {d[face[0].vertex] >= 0, d[face[1].vertex] >= 0, d[face[2].vertex] >= 0};
        if (front[0] == front[1] && front[1] == front[2])
        {
            (front[0] ? pieces.front : pieces.back).faces.push_back(face);
            continue;
        }
        const int alone = front[1] == front[2] ? 0 : front[0] == front[2] ? 1 : 2;
        const Corner &a = face[alone], &b = face[(alone + 1) % 3], &c = face[(alone + 2) % 3];
        const Corner ab = cross_edge(a, b), ac = cross_edge(a, c);
        (front[alone] ? pieces.front : pieces.back).faces.push_back({a, ab, ac});
        CutMesh& other = front[alone] ? pieces.back : pieces.front;
        other.faces.push_back({ab, b, c});
        other.faces.push_back({ab, c, ac});
        if (front[alone])
            segments.push_back({ab.vertex, ac.vertex});
        else
            segments.push_back({ac.vertex, ab.vertex});
    }

    // The section, in its plane
    const Vector3d x = normal.unitOrthogonal(), y = normal.cross(x);
    std::vector<Vector2d> points;
    Eigen::AlignedBox3d bounds;
    for (const Vector3d& p : vertices)
    {
        points.push_back({x.dot(p), y.dot(p)});
        bounds.extend(p);
    }
    const double size = bounds.isEmpty() ? 0 : bounds.diagonal().norm();
    std::vector<std::vector<int>> outlines, holes;
    for (std::vector<int>& loop : loops_of(segments, vertices, 1e-5*size))
        if (loop.size() >= 3)
            (area_of(loop, points) > 0 ? outlines : holes).push_back(std::move(loop));
    std::vector<std::vector<std::vector<int>>> holes_of(outlines.size());
    for (std::vector<int>& hole : holes)
    {
        // Of the smallest one that has it
        std::size_t owner = outlines.size();
        for (std::size_t i = 0; i < outlines.size(); i++)
            if (is_inside(points[hole[0]], outlines[i], points)
                && (owner == outlines.size() || area_of(outlines[i], points) < area_of(outlines[owner], points)))
                owner = i;
        if (owner < outlines.size())
            holes_of[owner].push_back(std::move(hole));
    }
    std::vector<std::array<int, 3>> triangles;
    for (std::size_t i = 0; i < outlines.size(); i++)
    {
        auto right_end = [&points](const std::vector<int>& hole) {
            double greatest = -std::numeric_limits<double>::infinity();
            for (const int& k : hole)
                greatest = std::max(greatest, points[k][0]);
            return greatest;
        };
        std::sort(holes_of[i].begin(), holes_of[i].end(),
                  [&](const auto& a, const auto& b) { return right_end(a) > right_end(b); });
        for (const std::vector<int>& hole : holes_of[i])
            join_hole(outlines[i], hole, points);
        fill_polygon(outlines[i], points, triangles);
    }
    Eigen::AlignedBox2d section;
    for (const auto& triangle : triangles)
        for (const int& k : triangle)
            section.extend(points[k]);
    const double side = section.isEmpty() ? 1 : std::max(1e-9, section.sizes().maxCoeff());
    for (const auto& triangle : triangles)
    {
        CutMesh::Face face;
        for (int k = 0; k < 3; k++)
        {
            const Vector2d t = (points[triangle[k]] - section.min())/side;
            face[k] = {triangle[k], normal, {t[0], 1 - t[1]}};
        }
        pieces.section.faces.push_back(face);
        pieces.back.faces.push_back(face);
        std::swap(face[1], face[2]);
        for (Corner& corner : face)
            corner.normal = -normal;
        pieces.front.faces.push_back(face);
    }
    for (CutMesh* piece : {&pieces.front, &pieces.back, &pieces.section})
    {
        piece->vertices = vertices;
        remove_unused_vertices(*piece);
    }
    return pieces;
}

void write_mesh(const CutMesh& mesh, mjsMesh* to)
{
    // An XML only has one normal and one place in the image for each vertex
    std::map<std::array<float, 8>, int> index_of;
    std::vector<float> vertices, normals, texcoords;
    std::vector<int> faces;
    auto add = [&](const std::array<float, 8>& v) {
        vertices.insert(vertices.end(), v.begin(), v.begin() + 3);
        normals.insert(normals.end(), v.begin() + 3, v.begin() + 6);
        texcoords.insert(texcoords.end(), v.begin() + 6, v.end());
    };
    std::array<float, 8> last{};
    for (const CutMesh::Face& face : mesh.faces)
        for (const Corner& corner : face)
        {
            const Eigen::Vector3f p = mesh.vertices[corner.vertex].cast<float>(), n = corner.normal.cast<float>();
            last = {p[0], p[1], p[2], n[0], n[1], n[2], static_cast<float>(corner.texcoord[0]), static_cast<float>(corner.texcoord[1])};
            const auto [it, is_new] = index_of.try_emplace(last, static_cast<int>(index_of.size()));
            if (is_new)
                add(last);
            faces.push_back(it->second);
        }
    while (!vertices.empty() && vertices.size() < 12)  // MuJoCo asks for four of them, and a section can be a triangle
        add(last);
    mjs_setFloat(to->uservert, vertices.data(), static_cast<int>(vertices.size()));
    mjs_setFloat(to->usernormal, normals.data(), static_cast<int>(normals.size()));
    mjs_setFloat(to->usertexcoord, texcoords.data(), static_cast<int>(texcoords.size()));
    mjs_setInt(to->userface, faces.data(), static_cast<int>(faces.size()));
}

}

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Particles.h"
#include "TextFont.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <utility>

#ifndef GL_TEXTURE_CUBE_MAP  // of OpenGL 1.3: gl.h of Windows only has 1.1
#define GL_TEXTURE_CUBE_MAP 0x8513
#endif
#ifndef GL_CLAMP_TO_EDGE  // of OpenGL 1.2
#define GL_CLAMP_TO_EDGE 0x812F
#endif

namespace mujoco_stage
{

std::array<float, 4> Particles::Caption::line_color() const
{
    const bool is_white = style == Simulator::CALLOUT_STYLE::CARD || style == Simulator::CALLOUT_STYLE::LABEL;
    return line_rgba.value_or(is_white ? std::array<float, 4>{1, 1, 1, rgba[3]} : rgba);
}

std::array<float, 4> Particles::Caption::text_color() const
{
    return text_rgba.value_or(style == Simulator::CALLOUT_STYLE::FRAME ? rgba : std::array<float, 4>{1, 1, 1, rgba[3]});
}

namespace
{

using Vector = ParticleSnapshot::Vector;

constexpr std::size_t MAX_PUFFS = 4000;
constexpr std::size_t MAX_SPARKS = 5000;
constexpr float MIN_PUFFS_PER_SECOND = 15;    // faint smoke has fewer puffs, but not so few that they are seen one by one
constexpr float MAX_PUFFS_PER_SECOND = 55;
constexpr float MAX_OPACITY = 0.65f;          // of a puff
constexpr float MAX_SPARKS_PER_BURST = 100;
constexpr float SPARK_STEP = 0.01f;           // seconds between the points of the path of a spark
constexpr int MAX_BOUNCES = 4;
constexpr std::size_t MAX_PAPERS = 3000;
constexpr float MAX_PAPERS_PER_BURST = 300;
constexpr float PAPER_STEP = 0.03f;           // seconds between the points of the path of a piece of confetti
constexpr float PAPER_WIDTH = 0.65f;          // for each meter of length
constexpr float MIN_FLATNESS = 0.5f;          // cosine of the slope from which it slips
constexpr float PAPER_HEIGHT = 0.1f;          // over what it lies on, for each meter of length
constexpr double KEPT = 0.5;                  // seconds that what vanished is kept, for a replay that goes backwards
constexpr float FLASH_DURATION = 0.04f;
constexpr float PI = 3.14159265f;
constexpr float MIN_TEXT_SIZE = 0.013f;       // of the capital letters, for each meter to the camera, so that they can be read
constexpr float BEAM_PIXEL = 0.0012f;           // about the size of a pixel of the window, at 1 m
constexpr float MEASUREMENT_TEXT_SIZE = 0.018f;  // the same, always
constexpr int BEAM_PARTS = 24;                // a laser is as thin as a pixel at least, so its width changes along it

Vector operator+(const Vector& a, const Vector& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vector operator-(const Vector& a, const Vector& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vector operator*(const float& s, const Vector& a) { return {s*a[0], s*a[1], s*a[2]}; }
float dot(const Vector& a, const Vector& b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
float norm(const Vector& a) { return std::sqrt(dot(a, a)); }
Vector cross(const Vector& a, const Vector& b)
{
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

std::string measurement_text(const double& distance)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.3f m", std::abs(distance) < 0.0005 ? 0 : distance);
    return text;
}

// The eye of the view. In an orthographic view, it is seen in the same direction from all the points, and MuJoCo puts it far away,
// behind the model. The widths in pixels need the distance that would see the same in perspective.
struct Eye
{
    Vector position;            // if it is orthographic, from any point
    bool orthographic = false;
};
Vector operator-(const Eye& eye, const Vector& p) { return eye.orthographic ? eye.position : eye.position - p; }

// Any unit vector that is perpendicular to a unit vector
Vector perpendicular(const Vector& z)
{
    const Vector x = cross(z, std::abs(z[2]) < 0.9f ? Vector{0, 0, 1} : Vector{1, 0, 0});
    return (1/norm(x))*x;
}

// A vector in the world, from the frame with that rotation, and the other way
Vector to_world(const mjtNum* R, const Vector& v)
{
    Vector result;
    for (int k = 0; k < 3; k++)
        result[k] = static_cast<float>(R[3*k]*v[0] + R[3*k + 1]*v[1] + R[3*k + 2]*v[2]);
    return result;
}
Vector to_body(const mjtNum* R, const Vector& v)
{
    Vector result;
    for (int k = 0; k < 3; k++)
        result[k] = static_cast<float>(R[k]*v[0] + R[3 + k]*v[1] + R[6 + k]*v[2]);
    return result;
}
// A point of a body, in the world
Vector at_body(const mjData* d, const int& body, const Vector& point)
{
    Vector result = to_world(d->xmat + 9*body, point);
    for (int k = 0; k < 3; k++)
        result[k] += static_cast<float>(d->xpos[3*body + k]);
    return result;
}

// A corner of an image that faces the camera, as OpenGL reads it
struct Vertex
{
    float position[3];
    float uv[2];
    GLubyte rgba[4];
};

GLubyte byte(const float& value) { return static_cast<GLubyte>(255*std::clamp(value, 0.0f, 1.0f) + 0.5f); }

void add_quad(std::vector<Vertex>& vertices, const Vector& center, const Vector& x, const Vector& y,
              const std::array<float, 4>& rgba)
{
    static constexpr float CORNERS[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (const auto& c : CORNERS)
    {
        const Vector p = center + c[0]*x + c[1]*y;
        vertices.push_back({{p[0], p[1], p[2]}, {0.5f + 0.5f*c[0], 0.5f + 0.5f*c[1]},
                            {byte(rgba[0]), byte(rgba[1]), byte(rgba[2]), byte(rgba[3])}});
    }
}

// A line that faces the camera, brighter in its middle, with round ends (the last one, only if it is open). It is not thinner
// than about a pixel
void add_beam(std::vector<Vertex>& vertices, const Vector& start, const Vector& end, const Eye& eye, const Vector& right,
              const float& width, const float& pixels, const bool& open, const std::array<float, 4>& rgba)
{
    const Vector along = end - start;
    Vector side = cross(along, eye - start);  // the same in all the line
    side = norm(side) > 1e-6f*norm(along) ? (1/norm(side))*side : right;
    const std::array<GLubyte, 4> color = {byte(rgba[0]), byte(rgba[1]), byte(rgba[2]), byte(rgba[3])};
    auto add = [&](const Vector& a, const float& v_a, const Vector& b, const float& v_b, const Vector& half_a, const Vector& half_b) {
        const Vector corners[4] = {a - half_a, a + half_a, b + half_b, b - half_b};
        const float uv[4][2] = {{0, v_a}, {1, v_a}, {1, v_b}, {0, v_b}};
        for (int i = 0; i < 4; i++)
            vertices.push_back({{corners[i][0], corners[i][1], corners[i][2]}, {uv[i][0], uv[i][1]},
                                {color[0], color[1], color[2], color[3]}});
    };
    // The parts are shorter near the point of the line that is nearest to the camera
    const float length = norm(along);
    const float nearest = std::clamp(dot(eye - start, along)/(length*length), 0.0f, 1.0f);
    auto point = [&](const int& i) {
        const float t = 2.0f*i/BEAM_PARTS - 1;
        return t < 0 ? nearest*(1 - t*t) : nearest + (1 - nearest)*t*t;
    };
    auto width_at = [&](const Vector& p) { return std::max(width, pixels*BEAM_PIXEL*norm(eye - p)); };
    for (int i = 0; i < BEAM_PARTS; i++)
    {
        const Vector a = start + point(i)*along, b = start + point(i + 1)*along;
        add(a, 0.5f, b, 0.5f, width_at(a)*side, width_at(b)*side);
    }
    // The ends are the halves of the round glow
    const float first = width_at(start), last = width_at(end);
    add(start - (first/length)*along, 0, start, 0.5f, first*side, first*side);
    if (open)
        add(end, 0.5f, end + (last/length)*along, 1, last*side, last*side);
}

/**
 * @brief add_arrow makes a cylinder and a cone, with the light of the camera. The arrows that are shorter than their head are smaller.
 */
void add_arrow(std::vector<Vertex>& vertices, const ParticleSnapshot::Arrow& arrow, const Eye& eye, const Vector& light)
{
    constexpr int SIDES = 24;
    const float length = norm(arrow.end - arrow.start);
    if (length < 1e-6f)
        return;
    const Vector z = (1/length)*(arrow.end - arrow.start);
    Vector x = cross(z, std::abs(z[2]) < 0.9f ? Vector{0, 0, 1} : Vector{1, 0, 0});
    x = (1/norm(x))*x;
    const Vector y = cross(z, x);
    const float width = std::min(std::max(arrow.width, 0.0025f*norm(eye - arrow.end)), length/4.5f);
    const float radius = 0.5f*width, head_radius = 1.1f*width;
    const Vector neck = arrow.end - 3*width*z;

    auto add = [&](const Vector& p, const Vector& normal) {
        const float shade = 0.45f + 0.6f*std::max(0.0f, dot(normal, light));
        vertices.push_back({{p[0], p[1], p[2]}, {0, 0}, {byte(shade*arrow.rgba[0]), byte(shade*arrow.rgba[1]),
                                                         byte(shade*arrow.rgba[2]), byte(arrow.rgba[3])}});
    };
    const float slope = head_radius/std::hypot(head_radius, 3*width), side = std::sqrt(1 - slope*slope);  // of the cone
    for (int i = 0; i < SIDES; i++)
    {
        const float a = 2*PI*i/SIDES, b = 2*PI*(i + 1)/SIDES;
        const Vector u = std::cos(a)*x + std::sin(a)*y, v = std::cos(b)*x + std::sin(b)*y;
        const Vector back = -1.0f*z, cone_u = side*u + slope*z, cone_v = side*v + slope*z;
        // The cylinder and its base, and the cone and its base
        add(arrow.start + radius*u, u);
        add(arrow.start + radius*v, v);
        add(neck + radius*v, v);
        add(neck + radius*u, u);
        add(arrow.start, back);
        add(arrow.start, back);
        add(arrow.start + radius*v, back);
        add(arrow.start + radius*u, back);
        add(neck + head_radius*u, cone_u);
        add(neck + head_radius*v, cone_v);
        add(arrow.end, cone_v);
        add(arrow.end, cone_u);
        add(neck + radius*u, back);
        add(neck + radius*v, back);
        add(neck + head_radius*v, back);
        add(neck + head_radius*u, back);
    }
}

bool is_opaque(const ParticleSnapshot::Zone& zone) { return zone.rgba[3] >= 1; }

/**
 * @brief add_zone makes the faces of a zone, and its edges, which are lines that face the camera. The curved faces are more opaque
 *        where they are seen from the side, so that their shape is understood.
 */
void add_zone(std::vector<Vertex>& faces, std::vector<Vertex>& edges, const ParticleSnapshot::Zone& zone, const Eye& eye)
{
    using ZONE = Simulator::ZONE;
    const Vector &x = zone.axes[0], &y = zone.axes[1], &z = zone.axes[2];
    const std::array<float, 4>& c = zone.rgba;
    const float a = zone.size[0], b = zone.size[1], h = zone.size[2];
    // Fewer sides if it looks small: there can be hundreds of such ones
    const float apparent = a/std::max(norm(eye - zone.position), 1e-6f);
    const int RINGS = std::clamp(static_cast<int>(100*std::sqrt(apparent)), 8, 32), SIDES = 2*RINGS;
    const std::array<GLubyte, 3> color = {byte(c[0]), byte(c[1]), byte(c[2])};
    auto at = [&](const float& u, const float& v, const float& w) { return zone.position + u*x + v*y + w*z; };
    auto face = [&](const std::array<Vector, 4>& corners, const std::array<Vector, 4>* normals = nullptr) {
        for (int i = 0; i < 4; i++)
        {
            const Vector& p = corners[i];
            float alpha = c[3], light = 1;
            if (normals)
            {
                const Vector to_eye = eye - p;
                const float side = 1 - std::abs(dot((*normals)[i], to_eye))/std::max(norm(to_eye), 1e-6f);
                if (is_opaque(zone))
                    light = 1 - 0.5f*side;
                else
                    alpha *= 0.6f + 1.6f*side*side*side;
            }
            faces.push_back({{p[0], p[1], p[2]}, {0, 0}, {byte(light*c[0]), byte(light*c[1]), byte(light*c[2]),
                                                          byte(std::min(alpha, std::max(c[3], 0.9f)))}});
        }
    };
    auto edge = [&](const Vector& from, const Vector& to) {
        Vector side = cross(to - from, eye - 0.5f*(from + to));
        if (norm(side) < 1e-9f)
            return;
        side = (1/norm(side))*side;
        const float w_from = 0.0011f*norm(eye - from), w_to = 0.0011f*norm(eye - to);  // about two pixels
        const GLubyte alpha = byte(std::min(1.0f, 3*c[3]));
        for (const Vector& p : {from - w_from*side, from + w_from*side, to + w_to*side, to - w_to*side})
            edges.push_back({{p[0], p[1], p[2]}, {0, 0}, {color[0], color[1], color[2], alpha}});
    };
    auto angle = [&SIDES](const int& i) { return 2*PI*i/SIDES; };

    if (zone.shape == ZONE::SPHERE)
    {
        auto direction = [&](const int& ring, const int& side) {
            const float polar = PI*ring/RINGS;
            return std::sin(polar)*std::cos(angle(side))*x + std::sin(polar)*std::sin(angle(side))*y + std::cos(polar)*z;
        };
        for (int ring = 0; ring < RINGS; ring++)
            for (int i = 0; i < SIDES; i++)
            {
                const std::array<Vector, 4> n = {direction(ring, i), direction(ring + 1, i), direction(ring + 1, i + 1),
                                                 direction(ring, i + 1)};
                face({zone.position + a*n[0], zone.position + a*n[1], zone.position + a*n[2], zone.position + a*n[3]}, &n);
            }
    }
    else if (zone.shape == ZONE::BOX)
    {
        const float sizes[3] = {a, b, h};
        for (int k = 0; k < 3; k++)
        {
            const Vector n = sizes[k]*zone.axes[k], u = sizes[(k + 1) % 3]*zone.axes[(k + 1) % 3],
                         v = sizes[(k + 2) % 3]*zone.axes[(k + 2) % 3], &p = zone.position;
            face({p + n - u - v, p + n + u - v, p + n + u + v, p + n - u + v});
            face({p - n - u - v, p - n - u + v, p - n + u + v, p - n + u - v});
            for (const Vector& corner : {p + u + v, p + u - v, p - u + v, p - u - v})
                edge(corner - n, corner + n);
        }
    }
    else if (zone.shape == ZONE::CYLINDER)
    {
        for (int i = 0; i < SIDES; i++)
        {
            const float c0 = std::cos(angle(i)), s0 = std::sin(angle(i)), c1 = std::cos(angle(i + 1)), s1 = std::sin(angle(i + 1));
            const Vector n0 = c0*x + s0*y, n1 = c1*x + s1*y;
            const std::array<Vector, 4> normals = {n0, n1, n1, n0};
            face({at(a*c0, a*s0, -b), at(a*c1, a*s1, -b), at(a*c1, a*s1, b), at(a*c0, a*s0, b)}, &normals);
            face({at(0, 0, b), at(0, 0, b), at(a*c0, a*s0, b), at(a*c1, a*s1, b)});
            face({at(0, 0, -b), at(0, 0, -b), at(a*c1, a*s1, -b), at(a*c0, a*s0, -b)});
            edge(at(a*c0, a*s0, b), at(a*c1, a*s1, b));
            edge(at(a*c0, a*s0, -b), at(a*c1, a*s1, -b));
        }
    }
    else
    {
        const std::array<Vector, 4> p = {at(-a, -b, 0), at(a, -b, 0), at(a, b, 0), at(-a, b, 0)};
        face(p);
        for (int i = 0; i < 4; i++)
            edge(p[i], p[(i + 1) % 4]);
    }
}

/**
 * @brief draw_round draws a surface around the z axis, with its normals: at(t) gives its radius and its height, from the top (0) to
 *        the bottom (1).
 */
template<typename F>
void draw_round(const int& rings, const float& scale_y, F&& at)
{
    constexpr int SIDES = 32;
    glBegin(GL_QUADS);
    for (int i = 0; i < rings; i++)
    {
        const std::array<float, 4> top = at(i), bottom = at(i + 1);  // radius, height, and the normal: outwards and up
        for (int k = 0; k < SIDES; k++)
        {
            const float a = 2*PI*k/SIDES, b = 2*PI*(k + 1)/SIDES;
            for (const auto& [p, angle] : {std::pair(&top, a), std::pair(&bottom, a), std::pair(&bottom, b), std::pair(&top, b)})
            {
                glNormal3f((*p)[2]*std::cos(angle), (*p)[2]*std::sin(angle)/scale_y, (*p)[3]);
                glVertex3f((*p)[0]*std::cos(angle), scale_y*(*p)[0]*std::sin(angle), (*p)[1]);
            }
        }
    }
    glEnd();
}

/**
 * @brief draw_part draws a geometry of a ghost, with its normals. The meshes are those that MuJoCo has in the context.
 */
void draw_part(const ParticleSnapshot::Ghost::Part& part, const mjrContext& con)
{
    using Point = std::array<float, 4>;
    const auto& [a, b, c] = part.size;
    const float radius = a, half_length = b, height = c, width = a, depth = b;
    glPushMatrix();
    glMultMatrixf(part.pose.data());
    switch (part.type)
    {
    case mjGEOM_MESH:
        if (part.mesh >= 0 && 2*part.mesh < con.rangeMesh)
            glCallList(con.baseMesh + 2*part.mesh);
        break;
    case mjGEOM_SPHERE:
    case mjGEOM_ELLIPSOID:
    {
        const bool round = part.type == mjGEOM_SPHERE;
        const float z = round ? radius : height;
        draw_round(16, round ? 1 : depth/width, [&](const int& i) {
            const float s = std::sin(PI*i/16), k = std::cos(PI*i/16);
            return Point{radius*s, z*k, s/radius, k/z};
        });
        break;
    }
    case mjGEOM_CAPSULE:
        draw_round(17, 1, [&](const int& i) {
            const int ring = i <= 8 ? i : i - 1;
            const float s = std::sin(PI*ring/16), k = std::cos(PI*ring/16);
            return Point{radius*s, radius*k + (i <= 8 ? half_length : -half_length), s, k};
        });
        break;
    case mjGEOM_CYLINDER:
        draw_round(5, 1, [&](const int& i) {
            static constexpr float SHAPE[6][4] = {{0, 1, 0, 1}, {1, 1, 0, 1}, {1, 1, 1, 0}, {1, -1, 1, 0}, {1, -1, 0, -1}, {0, -1, 0, -1}};
            return Point{radius*SHAPE[i][0], half_length*SHAPE[i][1], SHAPE[i][2], SHAPE[i][3]};
        });
        break;
    case mjGEOM_BOX:
        glBegin(GL_QUADS);
        for (int k = 0; k < 3; k++)
            for (const float side : {1.0f, -1.0f})
            {
                Vector normal{};
                normal[k] = side;
                glNormal3fv(normal.data());
                for (const auto& [u, v] : {std::pair(-1.0f, -1.0f), std::pair(1.0f, -1.0f), std::pair(1.0f, 1.0f), std::pair(-1.0f, 1.0f)})
                {
                    Vector p = normal;
                    p[(k + 1) % 3] = side*u;
                    p[(k + 2) % 3] = v;
                    glVertex3f(width*p[0], depth*p[1], height*p[2]);
                }
            }
        glEnd();
        break;
    default:
        break;
    }
    glPopMatrix();
}

/**
 * @brief draw_ghost draws only the surface of a ghost that is nearest to the camera, so that its parts are not seen one inside the
 *        other. What is at the same place hides it: a ghost is not seen where it coincides with its body.
 */
void draw_ghost(const ParticleSnapshot::Ghost& ghost, const mjrContext& con)
{
    glDepthMask(GL_TRUE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    for (const auto& part : ghost.parts)
        draw_part(part, con);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_FALSE);
    glColor4fv(ghost.rgba.data());
    for (const auto& part : ghost.parts)
        draw_part(part, con);
}

void draw_quads(const std::vector<Vertex>& vertices)
{
    if (vertices.empty())
        return;
    glVertexPointer(3, GL_FLOAT, sizeof(Vertex), vertices.data()->position);
    glTexCoordPointer(2, GL_FLOAT, sizeof(Vertex), vertices.data()->uv);
    glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(Vertex), vertices.data()->rgba);
    glDrawArrays(GL_QUADS, 0, static_cast<GLsizei>(vertices.size()));
}

/**
 * @brief draw_cloud draws each point as a square that faces the camera. A point on a surface, as those that a camera sees, would be cut by
 *        it: it is drawn nearer to the camera, by its size, and smaller, so that it looks the same.
 */
void draw_cloud(const ParticleSnapshot::Cloud& cloud, const Eye& eye, const Vector& forward, const Vector& right, const Vector& up)
{
    struct CloudVertex
    {
        float position[3];
        GLubyte rgba[4];
    };
    const std::vector<float>& positions = cloud.points->positions;
    const std::vector<std::uint8_t>& colors = cloud.points->colors;
    const std::unique_ptr<CloudVertex[]> vertices(new CloudVertex[4*cloud.points->size()]);  // without a value: they are many
    CloudVertex* v = vertices.get();
    GLubyte rgba[4];
    for (int k = 0; k < 4; k++)
        rgba[k] = byte(cloud.rgba[k]);
    const auto& [x, y, z] = cloud.axes;
    for (std::size_t i = 0; i < positions.size(); i += 3)
    {
        const float* p = &positions[i];
        Vector center, to_eye;
        for (int k = 0; k < 3; k++)
        {
            center[k] = cloud.position[k] + p[0]*x[k] + p[1]*y[k] + p[2]*z[k];
            to_eye[k] = eye.position[k] - (eye.orthographic ? 0 : center[k]);
        }
        if (dot(forward, to_eye) >= 0)
            continue;  // behind the camera
        const float distance = std::sqrt(dot(to_eye, to_eye));
        const float half = std::max(0.5f*cloud.size, 0.0006f*distance);  // not smaller than about a pixel
        const float moved = std::min(2*half, 0.5f*distance)/distance;
        const float h = eye.orthographic ? half : (1 - moved)*half;
        if (!colors.empty())
            std::copy_n(&colors[i], 3, rgba);
        for (const auto& [a, b] : {std::pair(-h, -h), std::pair(h, -h), std::pair(h, h), std::pair(-h, h)})
        {
            for (int k = 0; k < 3; k++)
                v->position[k] = center[k] + moved*to_eye[k] + a*right[k] + b*up[k];
            std::copy_n(rgba, 4, v->rgba);
            v++;
        }
    }
    if (v == vertices.get())
        return;
    glVertexPointer(3, GL_FLOAT, sizeof(CloudVertex), vertices[0].position);
    glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(CloudVertex), vertices[0].rgba);
    glDrawArrays(GL_QUADS, 0, static_cast<GLsizei>(v - vertices.get()));
}

constexpr int TEXTURE_SIZE = 128;

/**
 * @brief The surface of a wake: a tube with rings, around the path. Each vertex shows what is behind it, which the air bends, and shines a bit.
 */
struct WakeMesh
{
    struct Vertex
    {
        float position[3];
        float uv[4];  // in the copy of the image, times the last one: OpenGL divides them at each pixel
        GLubyte behind[4], shine[4];
    };
    std::vector<Vertex> vertices;
    std::vector<GLuint> quads;
};

constexpr int WAKE_SIDES = 22, WAKE_RING_PARTS = 7;
constexpr std::size_t MAX_WAKE_SECTIONS = 1200;  // of a wake: the rest, behind, is not seen
constexpr float WAKE_RING = 2.6f;                // the distance between two rings, for each meter of radius

/// @param to_image From a point of the world to the image: the matrices of OpenGL together
void add_wake(WakeMesh& mesh, const ParticleSnapshot::Wake& wake, const Eye& eye, const Vector& right, const Vector& up,
              const Vector& light, const std::array<float, 16>& to_image)
{
    struct Section
    {
        Vector center, x, y, z;
        float behind, age, radius, slope;  // behind: the distance to where the wake starts
    };
    // The distance along the path. A double: after a long way, a float would move the rings
    std::vector<double> travelled{wake.travelled};
    for (std::size_t n = 1; n < wake.points.size(); n++)
        travelled.push_back(travelled.back() + norm(wake.points[n] - wake.points[n - 1]));
    const double end = travelled.back(), ring = WAKE_RING*wake.radius, part = ring/WAKE_RING_PARTS;
    if (end - travelled.front() < 0.5*wake.radius)
        return;

    // The sections are always at the same places of the path, so that the rings do not move
    std::vector<Section> sections;
    std::size_t segment = wake.points.size() - 1;
    for (double s = end; s > travelled.front() && sections.size() < MAX_WAKE_SECTIONS; s = (std::ceil(s/part - 1e-6) - 1)*part)
    {
        while (segment > 1 && travelled[segment - 1] >= s)
            segment--;
        const double length = travelled[segment] - travelled[segment - 1];
        const float t = length > 0 ? static_cast<float>((s - travelled[segment - 1])/length) : 0;
        Section section;
        section.center = wake.points[segment - 1] + t*(wake.points[segment] - wake.points[segment - 1]);
        section.age = wake.ages[segment - 1] + t*(wake.ages[segment] - wake.ages[segment - 1]);
        section.behind = static_cast<float>(end - s);
        // The air opens behind, with a sharp ring at each step
        const float open = 0.95f + 1.0f*(1 - std::exp(-section.behind/(16*wake.radius)));
        const float wave = 0.5f + 0.5f*std::cos(2*PI*static_cast<float>(s/ring - std::floor(s/ring)));
        section.radius = wake.radius*open*(0.88f + 0.26f*wave*wave*wave*wave);
        sections.push_back(section);
        if (section.age >= 1)
            break;
    }
    if (sections.size() < 3)
        return;

    // Their frames turn as little as possible from one to the next one
    Vector x{};
    for (std::size_t i = 0; i < sections.size(); i++)
    {
        const std::size_t a = i > 0 ? i - 1 : 0, b = std::min(i + 1, sections.size() - 1);
        const Vector along = sections[a].center - sections[b].center;
        const float length = norm(along);
        Section& section = sections[i];
        section.z = length > 1e-9f ? (1/length)*along : (i > 0 ? sections[i - 1].z : Vector{1, 0, 0});
        x = i == 0 ? perpendicular(section.z) : x - dot(x, section.z)*section.z;
        x = norm(x) > 1e-4f ? (1/norm(x))*x : perpendicular(section.z);
        section.x = x;
        section.y = cross(section.z, x);
        section.slope = length > 1e-9f ? (sections[a].radius - sections[b].radius)/length : 0;
    }

    static const std::array<std::array<float, 2>, WAKE_SIDES> CIRCLE = [] {
        std::array<std::array<float, 2>, WAKE_SIDES> circle{};
        for (int k = 0; k < WAKE_SIDES; k++)
            circle[k] = {std::cos(2*PI*k/WAKE_SIDES), std::sin(2*PI*k/WAKE_SIDES)};
        return circle;
    }();
    const float total = sections.back().behind;
    const auto first = static_cast<GLuint>(mesh.vertices.size());
    for (const Section& section : sections)
    {
        const float start = std::min(1.0f, section.behind/(1.5f*wake.radius)), tail = std::min(1.0f, (total - section.behind)/(0.2f*total));
        const float seen = wake.rgba[3]*start*tail*std::pow(1 - std::clamp(section.age, 0.0f, 1.0f), 1.3f);
        // Far away the rings are together on the screen: they would be a white line
        const float apart = std::min(1.0f, static_cast<float>(ring)/(0.03f*norm(eye - section.center)));
        const float steep = 1/std::sqrt(1 + section.slope*section.slope);
        for (const auto& [c, s] : CIRCLE)
        {
            const Vector radial = c*section.x + s*section.y;
            const Vector p = section.center + section.radius*radial;
            const Vector normal = steep*(radial - section.slope*section.z);
            Vector view = eye - p;
            view = (1/norm(view))*view;
            const float facing = std::clamp(dot(normal, view), 0.0f, 1.0f);
            // As a lens: what is seen comes from another point of the image, farther where the surface is more inclined
            const float bend = -0.4f*section.radius;
            const Vector from = p + (bend*dot(normal, right))*right + (bend*dot(normal, up))*up;
            std::array<float, 4> clip{};
            for (int row = 0; row < 4; row++)
                clip[row] = to_image[row]*from[0] + to_image[4 + row]*from[1] + to_image[8 + row]*from[2] + to_image[12 + row];

            const Vector half = view + light;
            const float mirror = std::max(0.0f, dot(normal, half)/norm(half)), mirror_4 = mirror*mirror*mirror*mirror;
            const float shine = mirror_4*mirror_4*mirror_4*mirror_4*mirror_4*mirror_4;
            const float rim = (1 - facing)*(1 - facing)*(1 - facing), lit = dot(normal, light);
            WakeMesh::Vertex v;
            std::copy(p.begin(), p.end(), v.position);
            v.uv[0] = 0.5f*(clip[0] + clip[3]);
            v.uv[1] = 0.5f*(clip[1] + clip[3]);
            v.uv[2] = 0;
            v.uv[3] = clip[3];
            const float dark = 1 - 0.22f*std::max(0.0f, -lit) - 0.12f*rim;
            for (int k = 0; k < 3; k++)
            {
                v.behind[k] = byte(dark*(0.86f + 0.14f*wake.rgba[k]));
                v.shine[k] = byte(0.5f + 0.5f*wake.rgba[k]);
            }
            v.behind[3] = byte(std::min(1.0f, 1.6f*seen));
            v.shine[3] = byte(apart*seen*(0.55f*shine + 0.30f*rim + 0.06f*std::max(0.0f, lit)));
            mesh.vertices.push_back(v);
        }
    }
    for (GLuint i = 0; i + 1 < sections.size(); i++)
        for (GLuint k = 0; k < WAKE_SIDES; k++)
        {
            const GLuint next = (k + 1) % WAKE_SIDES, a = first + i*WAKE_SIDES, b = a + WAKE_SIDES;
            mesh.quads.insert(mesh.quads.end(), {a + k, b + k, b + next, a + next});
        }
}

/**
 * @brief make_texture makes the image of the particles, only with opacity. Its left half is a puff of smoke: noise that vanishes
 *        towards the border. Its right half is a round glow.
 */
GLuint make_texture()
{
    std::mt19937 generator(7);
    std::uniform_real_distribution<float> random(0, 1);
    constexpr int N = 32;
    std::vector<float> grid(N*N);
    for (float& value : grid)
        value = random(generator);
    auto noise = [&grid](const float& x, const float& y) {
        const int i = static_cast<int>(x), j = static_cast<int>(y);
        auto smooth = [](const float& t) { return t*t*(3 - 2*t); };
        const float u = smooth(x - i), v = smooth(y - j);
        auto at = [&grid](const int& a, const int& b) { return grid[(b % N)*N + a % N]; };
        return (1 - v)*((1 - u)*at(i, j) + u*at(i + 1, j)) + v*((1 - u)*at(i, j + 1) + u*at(i + 1, j + 1));
    };

    std::vector<GLubyte> pixels(2*TEXTURE_SIZE*TEXTURE_SIZE);
    for (int row = 0; row < TEXTURE_SIZE; row++)
        for (int column = 0; column < TEXTURE_SIZE; column++)
        {
            const float x = (column + 0.5f)/TEXTURE_SIZE, y = (row + 0.5f)/TEXTURE_SIZE;
            const float r = std::hypot(2*x - 1, 2*y - 1);
            const float inside = std::max(0.0f, 1 - r);
            const float clouds = 0.55f*noise(4*x, 4*y) + 0.3f*noise(8*x + 9, 8*y + 5) + 0.15f*noise(16*x + 3, 16*y + 11);
            const float body = std::clamp(1.6f*inside, 0.0f, 1.0f);
            const float puff = body*body*(3 - 2*body)*std::clamp(3.2f*(clouds - 0.32f), 0.0f, 1.0f);
            pixels[row*2*TEXTURE_SIZE + column] = byte(puff);
            pixels[row*2*TEXTURE_SIZE + TEXTURE_SIZE + column] = byte(inside*inside*inside);
        }

    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_ALPHA, 2*TEXTURE_SIZE, TEXTURE_SIZE, 0, GL_ALPHA, GL_UNSIGNED_BYTE, pixels.data());
    glPopClientAttrib();
    return texture;
}

/**
 * @brief make_text_texture puts the letters in a texture, with its smaller versions, for the texts that are far away.
 */
GLuint make_text_texture()
{
    TextImage image = text_image();
    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    for (int level = 0;; level++)
    {
        glTexImage2D(GL_TEXTURE_2D, level, GL_LUMINANCE_ALPHA, image.size, image.size, 0, GL_LUMINANCE_ALPHA, GL_UNSIGNED_BYTE,
                     image.pixels.data());
        if (image.size == 1)
            break;
        const int size = image.size/2;
        std::vector<GLubyte> smaller(2*size*size);
        for (int row = 0; row < size; row++)
            for (int column = 0; column < size; column++)
                for (int c = 0; c < 2; c++)
                {
                    const GLubyte* p = &image.pixels[2*(2*row*image.size + 2*column) + c];
                    smaller[2*(row*size + column) + c] = static_cast<GLubyte>((p[0] + p[2] + p[2*image.size] + p[2*image.size + 2] + 2)/4);
                }
        image = {size, std::move(smaller)};
    }
    glPopClientAttrib();
    return texture;
}

/**
 * @brief draw_inks draws the strokes of the pens on the surfaces of the bodies. They are moved towards the camera, as the zones, and
 *        only what faces it is drawn: the other side of a thin object would show them.
 */
void draw_inks(const std::vector<ParticleSnapshot::Ink>& inks, const Eye& eye)
{
    constexpr float NEARER = 0.0005f;
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    if (eye.orthographic)
        glTranslatef(NEARER*eye.position[0], NEARER*eye.position[1], NEARER*eye.position[2]);
    else
    {
        glTranslatef(eye.position[0], eye.position[1], eye.position[2]);
        glScalef(1 - NEARER, 1 - NEARER, 1 - NEARER);
        glTranslatef(-eye.position[0], -eye.position[1], -eye.position[2]);
    }
    glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    glDisable(GL_TEXTURE_2D);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    for (const ParticleSnapshot::Ink& ink : inks)
    {
        if (ink.triangles->empty())
            continue;
        glPushMatrix();
        glMultMatrixf(ink.pose.data());
        glVertexPointer(3, GL_FLOAT, sizeof(InkVertex), ink.triangles->data()->position);
        glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(InkVertex), ink.triangles->data()->rgba);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(ink.triangles->size()));
        glPopMatrix();
    }
    glDisable(GL_CULL_FACE);
    glEnable(GL_TEXTURE_2D);
    glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    glPopMatrix();
    glMatrixMode(GL_TEXTURE);
}

// The halves of the texture, without the pixels of the other one
void use_half(std::vector<Vertex>& vertices, const std::size_t& first, const bool& glow)
{
    constexpr float MARGIN = 1.0f/TEXTURE_SIZE;
    for (std::size_t i = first; i < vertices.size(); i++)
        vertices[i].uv[0] = 0.5f*(MARGIN + (1 - 2*MARGIN)*vertices[i].uv[0]) + (glow ? 0.5f : 0.0f);
}

// A spark cools down: almost white, yellow, orange and dark red
std::array<float, 3> spark_color(const float& age)
{
    static constexpr float COLORS[4][3] = {{1.0f, 0.95f, 0.75f}, {1.0f, 0.78f, 0.25f}, {1.0f, 0.45f, 0.08f}, {0.7f, 0.12f, 0.03f}};
    const float t = 3*std::clamp(age, 0.0f, 0.999f);
    const int i = static_cast<int>(t);
    std::array<float, 3> color;
    for (int k = 0; k < 3; k++)
        color[k] = COLORS[i][k] + (t - i)*(COLORS[i + 1][k] - COLORS[i][k]);
    return color;
}

}  // namespace

//--------------------------------------------------------------------------------------------------
// Particles
//--------------------------------------------------------------------------------------------------

bool Particles::add_smoke(const std::string& name, const Smoke& smoke)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return smokes_.try_emplace(name, smoke).second;
}

bool Particles::set_smoke_intensity(const std::string& name, const float& intensity)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = smokes_.find(name);
    if (it == smokes_.end())
        return false;
    if (it->second.intensity != intensity)
        version_++;
    it->second.intensity = intensity;
    return true;
}

bool Particles::set_smoke_enabled(const std::string& name, const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = smokes_.find(name);
    if (it == smokes_.end())
        return false;
    if (it->second.enabled != flag)
        version_++;
    it->second.enabled = flag;
    return true;
}

bool Particles::remove_smoke(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return smokes_.erase(name) > 0;
}

std::map<std::string, Particles::Smoke> Particles::smokes()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return smokes_;
}

void Particles::update_sources(const std::function<bool(Source&)>& update)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    std::erase_if(smokes_, [&update](auto& s) { return !update(s.second); });
    std::erase_if(lasers_, [&update](auto& l) { return !update(l.second); });
    std::erase_if(arrows_, [&update](auto& a) { return !update(a.second); });
    std::erase_if(texts_, [&update](auto& t) { return !update(t.second); });
    std::erase_if(zones_, [&update](auto& z) { return !update(z.second); });
    std::erase_if(ghosts_, [&update](auto& g) { return !update(g.second); });
    std::erase_if(clouds_, [&update](auto& c) { return !update(c.second); });
    std::erase_if(flames_, [&update](auto& f) { return !update(f.second); });
    std::erase_if(pens_, [&](auto& p) {
        if (update(p.second))
            return false;
        drawings_.erase(p.first);
        return true;
    });
    std::erase_if(callouts_, [&update](auto& c) { return !update(c.second); });
    std::erase_if(measurements_, [&update](auto& item) {
        Measurement& measurement = item.second;
        Source other = measurement;
        other.source_name = measurement.other_name;
        if (!update(measurement) || !update(other))
            return true;
        measurement.other_name = other.source_name;
        return false;
    });
}

bool Particles::add_laser(const std::string& name, const Laser& laser)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return lasers_.try_emplace(name, laser).second;
}

bool Particles::change_laser(const std::string& name, const std::function<void(Laser&)>& change)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = lasers_.find(name);
    if (it == lasers_.end())
        return false;
    const auto [intensity, enabled] = std::pair(it->second.intensity, it->second.enabled);
    change(it->second);
    if (it->second.intensity != intensity || it->second.enabled != enabled)
        version_++;
    return true;
}

bool Particles::remove_laser(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return lasers_.erase(name) > 0;
}

std::map<std::string, Particles::Laser> Particles::lasers()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lasers_;
}

void Particles::replace_lasers(const std::set<std::string>& removed, const std::map<std::string, Laser>& lasers)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        lasers_.erase(name);
    for (const auto& [name, laser] : lasers)
        lasers_[name] = laser;
}

bool Particles::add_pen(const std::string& name, const Pen& pen)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    if (!pens_.try_emplace(name, pen).second)
        return false;
    drawings_.try_emplace(name, pen.width).first->second.follow(drawings_followed_);
    return true;
}

bool Particles::change_pen(const std::string& name, const std::function<void(Pen&)>& change)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = pens_.find(name);
    if (it == pens_.end())
        return false;
    const auto [rgba, enabled] = std::pair(it->second.rgba, it->second.enabled);
    change(it->second);
    if (it->second.rgba != rgba || it->second.enabled != enabled)
        version_++;
    return true;
}

bool Particles::remove_pen(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    drawings_.erase(name);
    return pens_.erase(name) > 0;
}

std::map<std::string, Particles::Pen> Particles::pens()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return pens_;
}

void Particles::replace_pens(const std::set<std::string>& removed, const std::map<std::string, Pen>& pens)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        if (!pens.count(name))
        {
            pens_.erase(name);
            drawings_.erase(name);
        }
    for (const auto& [name, pen] : pens)
    {
        const auto it = pens_.find(name);
        if (it == pens_.end() || it->second.width != pen.width || !it->second.replayed)
            drawings_.insert_or_assign(name, InkDrawing(pen.width));
        pens_[name] = pen;
        pens_[name].replayed = true;
    }
}

void Particles::end_replay_of_pens()
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [name, pen] : pens_)
        pen.replayed = false;
}

bool Particles::use_drawing(const std::string& name, const std::function<void(InkDrawing&)>& use)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = drawings_.find(name);
    if (it == drawings_.end())
        return false;
    use(it->second);
    return true;
}

void Particles::follow_drawings(const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    drawings_followed_ = flag;
    for (auto& [name, drawing] : drawings_)
        drawing.follow(flag);
}

std::map<std::string, InkDrawing::News> Particles::take_drawing_news()
{
    std::map<std::string, InkDrawing::News> all;
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [name, drawing] : drawings_)
        if (InkDrawing::News news = drawing.take_news(); news.restarts || !news.touches.empty())
            all.emplace(name, std::move(news));
    return all;
}

void Particles::cut_drawn_body(const std::string& name, const std::string& piece, const std::array<double, 3>& normal,
                               const double& distance, const std::array<double, 3>& position)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [pen, drawing] : drawings_)
        drawing.cut_body(name, piece, normal, distance, position);
}

void Particles::update_drawn_bodies(const std::function<int(const std::string&)>& id_of)
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& [name, drawing] : drawings_)
        drawing.update_bodies(id_of);
}

bool Particles::add_arrow(const std::string& name, const Arrow& arrow)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return arrows_.try_emplace(name, arrow).second;
}

bool Particles::set_arrow(const std::string& name, const std::array<double, 3>& vector)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = arrows_.find(name);
    if (it == arrows_.end())
        return false;
    if (it->second.vector != vector)
        vectors_version_++;
    it->second.vector = vector;
    return true;
}

bool Particles::set_arrow_visible(const std::string& name, const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = arrows_.find(name);
    if (it == arrows_.end())
        return false;
    if (it->second.enabled != flag)
        version_++;
    it->second.enabled = flag;
    return true;
}

bool Particles::remove_arrow(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return arrows_.erase(name) > 0;
}

std::map<std::string, Particles::Arrow> Particles::arrows()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return arrows_;
}

void Particles::replace_arrows(const std::set<std::string>& removed, const std::map<std::string, Arrow>& arrows)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        arrows_.erase(name);
    for (const auto& [name, arrow] : arrows)
        arrows_[name] = arrow;
}

bool Particles::add_text(const std::string& name, const Text& text)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return texts_.try_emplace(name, text).second;
}

bool Particles::set_text(const std::string& name, const std::string& text)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = texts_.find(name);
    if (it == texts_.end())
        return false;
    if (it->second.text != text)
        words_version_++;
    it->second.text = text;
    return true;
}

bool Particles::set_text_visible(const std::string& name, const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = texts_.find(name);
    if (it == texts_.end())
        return false;
    if (it->second.enabled != flag)
        version_++;
    it->second.enabled = flag;
    return true;
}

bool Particles::remove_text(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return texts_.erase(name) > 0;
}

std::map<std::string, Particles::Text> Particles::texts()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return texts_;
}

void Particles::replace_texts(const std::set<std::string>& removed, const std::map<std::string, Text>& texts)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        texts_.erase(name);
    for (const auto& [name, text] : texts)
        texts_[name] = text;
}

bool Particles::add_zone(const std::string& name, const Zone& zone)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return zones_.try_emplace(name, zone).second;
}

bool Particles::set_zone_size(const std::string& name, const std::array<double, 3>& size)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = zones_.find(name);
    if (it == zones_.end())
        return false;
    if (it->second.size != size)
        looks_version_++;
    it->second.size = size;
    return true;
}

bool Particles::set_zone_color(const std::string& name, const std::array<float, 4>& rgba)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = zones_.find(name);
    if (it == zones_.end())
        return false;
    if (it->second.rgba != rgba)
        looks_version_++;
    it->second.rgba = rgba;
    return true;
}

bool Particles::set_zone_visible(const std::string& name, const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = zones_.find(name);
    if (it == zones_.end())
        return false;
    if (it->second.enabled != flag)
        version_++;
    it->second.enabled = flag;
    return true;
}

bool Particles::set_zone_listed(const std::string& name, const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = zones_.find(name);
    if (it == zones_.end())
        return false;
    if (it->second.listed != flag)
        version_++;
    it->second.listed = flag;
    return true;
}

bool Particles::remove_zone(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return zones_.erase(name) > 0;
}

std::map<std::string, Particles::Zone> Particles::zones()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return zones_;
}

void Particles::replace_zones(const std::set<std::string>& removed, const std::map<std::string, Zone>& zones)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        zones_.erase(name);
    for (const auto& [name, zone] : zones)
        zones_[name] = zone;
}

bool Particles::add_ghost(const std::string& name, const Ghost& ghost)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return ghosts_.try_emplace(name, ghost).second;
}

bool Particles::change_ghost(const std::string& name, const std::function<bool(Ghost&)>& change)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = ghosts_.find(name);
    if (it == ghosts_.end())
        return false;
    Ghost& ghost = it->second;
    const bool enabled = ghost.enabled, has_base = ghost.has_base;
    const std::size_t joints = ghost.joints.size();
    if (change(ghost))
    {
        // The recordings have what changes at every step apart
        const bool same_kind = ghost.enabled == enabled && ghost.has_base == has_base && ghost.joints.size() == joints;
        (same_kind ? postures_version_ : version_)++;
    }
    return true;
}

bool Particles::remove_ghost(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return ghosts_.erase(name) > 0;
}

std::map<std::string, Particles::Ghost> Particles::ghosts()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return ghosts_;
}

void Particles::replace_ghosts(const std::set<std::string>& removed, const std::map<std::string, Ghost>& ghosts)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        ghosts_.erase(name);
    for (const auto& [name, ghost] : ghosts)
        ghosts_[name] = ghost;
}

bool Particles::add_cloud(const std::string& name, const Cloud& cloud)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return clouds_.try_emplace(name, cloud).second;
}

bool Particles::set_cloud_points(const std::string& name, const PointDataPtr& points)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = clouds_.find(name);
    if (it == clouds_.end())
        return false;
    points_version_++;
    it->second.points = points;
    return true;
}

bool Particles::set_cloud_visible(const std::string& name, const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = clouds_.find(name);
    if (it == clouds_.end())
        return false;
    if (it->second.enabled != flag)
        version_++;
    it->second.enabled = flag;
    return true;
}

bool Particles::remove_cloud(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return clouds_.erase(name) > 0;
}

std::map<std::string, Particles::Cloud> Particles::clouds()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return clouds_;
}

void Particles::replace_clouds(const std::set<std::string>& removed, const std::map<std::string, Cloud>& clouds)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        clouds_.erase(name);
    for (const auto& [name, cloud] : clouds)
        clouds_[name] = cloud;
}

bool Particles::add_flame(const std::string& name, const Flame& flame)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return flames_.try_emplace(name, flame).second;
}

bool Particles::change_flame(const std::string& name, const std::function<void(Flame&)>& change)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = flames_.find(name);
    if (it == flames_.end())
        return false;
    const float intensity = it->second.intensity;
    const bool enabled = it->second.enabled;
    change(it->second);
    if (it->second.intensity != intensity || it->second.enabled != enabled)
        version_++;
    return true;
}

bool Particles::remove_flame(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return flames_.erase(name) > 0;
}

std::map<std::string, Particles::Flame> Particles::flames()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return flames_;
}

void Particles::replace_flames(const std::set<std::string>& removed, const std::map<std::string, Flame>& flames)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        flames_.erase(name);
    for (const auto& [name, flame] : flames)
        flames_[name] = flame;
}

namespace
{
template <typename T>
bool add_or_replace(std::map<std::string, T>& elements, const std::string& name, const T& element)
{
    const auto [it, is_new] = elements.try_emplace(name, element);
    if (is_new || !it->second.from_file || element.from_file)
        return is_new;
    it->second = element;
    return true;
}
}  // namespace

bool Particles::add_measurement(const std::string& name, const Measurement& measurement)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return add_or_replace(measurements_, name, measurement);
}

bool Particles::change_measurement(const std::string& name, const std::function<void(Measurement&)>& change)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = measurements_.find(name);
    if (it == measurements_.end())
        return false;
    version_++;
    change(it->second);
    return true;
}

bool Particles::remove_measurement(const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return measurements_.erase(name) > 0;
}

std::map<std::string, Particles::Measurement> Particles::measurements()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return measurements_;
}

void Particles::replace_measurements(const std::set<std::string>& removed, const std::map<std::string, Measurement>& measurements)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        measurements_.erase(name);
    for (const auto& [name, measurement] : measurements)
        measurements_[name] = measurement;
}

bool Particles::add_caption(const CAPTION& type, const std::string& name, const Caption& caption)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return add_or_replace(_captions(type), name, caption);
}

bool Particles::change_caption(const CAPTION& type, const std::string& name, const std::function<void(Caption&)>& change)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto& captions = _captions(type);
    const auto it = captions.find(name);
    if (it == captions.end())
        return false;
    version_++;
    change(it->second);
    return true;
}

bool Particles::set_caption_text(const CAPTION& type, const std::string& name, const std::string& text)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto& captions = _captions(type);
    const auto it = captions.find(name);
    if (it == captions.end())
        return false;
    if (it->second.text != text)
        words_version_++;
    it->second.text = text;
    return true;
}

bool Particles::remove_caption(const CAPTION& type, const std::string& name)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    return _captions(type).erase(name) > 0;
}

std::map<std::string, Particles::Caption> Particles::captions(const CAPTION& type)
{
    std::lock_guard<std::mutex> lock(mutex_);
    return _captions(type);
}

void Particles::replace_captions(const CAPTION& type, const std::set<std::string>& removed, const std::map<std::string, Caption>& captions)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        _captions(type).erase(name);
    for (const auto& [name, caption] : captions)
        _captions(type)[name] = caption;
}

Particles::Source* Particles::_find(const Simulator::LAYER_ELEMENT& type, const std::string& name)
{
    auto find = [&name](auto& elements) -> Source* {
        const auto it = elements.find(name);
        return it == elements.end() ? nullptr : &it->second;
    };
    switch (type)
    {
    case Simulator::LAYER_ELEMENT::ARROW:           return find(arrows_);
    case Simulator::LAYER_ELEMENT::TEXT:            return find(texts_);
    case Simulator::LAYER_ELEMENT::ZONE:            return find(zones_);
    case Simulator::LAYER_ELEMENT::GHOST:           return find(ghosts_);
    case Simulator::LAYER_ELEMENT::POINT_CLOUD:     return find(clouds_);
    case Simulator::LAYER_ELEMENT::MEASUREMENT:     return find(measurements_);
    case Simulator::LAYER_ELEMENT::SCREEN_TEXT:     return find(screen_texts_);
    case Simulator::LAYER_ELEMENT::CALLOUT:         return find(callouts_);
    case Simulator::LAYER_ELEMENT::REFERENCE_FRAME:  // the simulator has them
    case Simulator::LAYER_ELEMENT::TRAJECTORY:
    case Simulator::LAYER_ELEMENT::BODY:
    case Simulator::LAYER_ELEMENT::CAMERA:
    case Simulator::LAYER_ELEMENT::LIGHT:
    case Simulator::LAYER_ELEMENT::SENSOR:          break;
    }
    return nullptr;
}

bool Particles::set_layer(const Simulator::LAYER_ELEMENT& type, const std::string& name, const std::string& layer)
{
    std::lock_guard<std::mutex> lock(mutex_);
    Source* source = _find(type, name);
    if (source)
        source->layer = layer;
    return source != nullptr;
}

bool Particles::get_layer(const Simulator::LAYER_ELEMENT& type, const std::string& name, std::string& layer)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const Source* source = _find(type, name);
    if (source)
        layer = source->layer;
    return source != nullptr;
}

void Particles::empty_layer(const std::string& layer)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto empty = [&layer](auto& elements) {
        for (auto& [name, element] : elements)
            if (element.layer == layer)
                element.layer = Layers::DEFAULT;
    };
    empty(arrows_);
    empty(texts_);
    empty(zones_);
    empty(ghosts_);
    empty(clouds_);
    empty(measurements_);
    empty(screen_texts_);
    empty(callouts_);
}

void Particles::for_each_in_layers(const std::function<void(const Simulator::LAYER_ELEMENT&, const std::string&, const std::string&, bool, bool)>& function)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto all = [&function](const Simulator::LAYER_ELEMENT& type, const auto& elements) {
        for (const auto& [name, element] : elements)
        {
            bool listed = true;
            if constexpr (requires { element.listed; })  // only the zones have it
                listed = element.listed;
            function(type, name, element.layer, element.enabled, listed);
        }
    };
    all(Simulator::LAYER_ELEMENT::ARROW, arrows_);
    all(Simulator::LAYER_ELEMENT::TEXT, texts_);
    all(Simulator::LAYER_ELEMENT::ZONE, zones_);
    all(Simulator::LAYER_ELEMENT::GHOST, ghosts_);
    all(Simulator::LAYER_ELEMENT::POINT_CLOUD, clouds_);
    all(Simulator::LAYER_ELEMENT::MEASUREMENT, measurements_);
    all(Simulator::LAYER_ELEMENT::SCREEN_TEXT, screen_texts_);
    all(Simulator::LAYER_ELEMENT::CALLOUT, callouts_);
}

/**
 * @brief add_tongues makes the tongues of a flame at a time. They come out one after another, always the same ones, rise and vanish.
 * @param velocity That of its source: the flame is left behind.
 */
static void add_tongues(std::vector<ParticleSnapshot::Tongue>& tongues, const std::string& name, const Particles::Flame& flame,
                        const Vector& base, const Vector& velocity, const double& time)
{
    constexpr int ALIVE = 70;  // at once
    std::uint64_t seed = 1469598103934665603ULL;
    for (const char c : name)
        seed = (seed ^ static_cast<unsigned char>(c))*1099511628211ULL;
    const float size = flame.size, intensity = flame.intensity;
    // It does not depend on the intensity, so that the tongues are the same ones when it changes
    const double lasts = std::clamp(0.6*std::sqrt(size/0.1), 0.25, 1.4);
    const float height = size*(0.8f + 3.2f*intensity), width = size*(0.35f + 0.65f*std::sqrt(intensity));
    const double phase = static_cast<double>(seed % 1000) + time/lasts;
    // How far the top is left behind, at most: farther, its tongues would be apart
    const float behind = 0.7f*static_cast<float>(lasts)*norm(velocity);
    const float lean = behind > 0 ? 0.7f*static_cast<float>(lasts)*std::min(1.0f, 1.2f*height/behind) : 0;

    // The flame of a candle is a drop, and a fire has several thin tongues
    const float fire = std::clamp(0.5f*std::log2(size/0.04f), 0.0f, 1.0f);
    const float thin = 1 - 0.45f*fire, apart = 0.32f + 0.2f*fire, waves = 0.22f + 0.12f*fire;

    // The young ones have more light, and the old ones, less: a flame is yellow, orange and red, or cyan and blue
    std::array<float, 3> young, old;
    for (int k = 0; k < 3; k++)
    {
        young[k] = std::min(1.0f, 1.45f*flame.rgb[k] + 0.06f);
        old[k] = std::pow(flame.rgb[k], 1.8f);
    }

    const long last = static_cast<long>(std::floor(time*ALIVE/lasts));
    for (long n = last - ALIVE + 1; n <= last; n++)
    {
        std::minstd_rand generator(static_cast<std::minstd_rand::result_type>(seed ^ (seed >> 32)) + 7919u*static_cast<std::uint32_t>(n));
        generator.discard(3);
        auto random = [&generator](const float& from, const float& to) {
            return from + (to - from)*static_cast<float>(generator() % 10000)/10000;
        };
        const float a = static_cast<float>((time*ALIVE/lasts - n)/ALIVE)/random(0.55f, 1.0f);  // its age, from 0 to 1
        if (a < 0 || a >= 1)
            continue;
        const float angle = random(0, 2*PI), radius = apart*width*std::sqrt(random(0, 1))*(1 - 0.75f*a);
        const float own = fire*random(-1.0f, 1.0f);
        const float sway = waves*width*a*static_cast<float>(std::sin(5.1*phase - 3*a + own) + 0.6*std::sin(8.3*phase + 1 - 4*a));
        const float sway_y = waves*width*a*static_cast<float>(std::sin(4.3*phase + 2 - 3*a + own) + 0.6*std::sin(7.9*phase - 4*a));
        ParticleSnapshot::Tongue t;
        t.position = {base[0] + radius*std::cos(angle) + sway - a*lean*velocity[0],
                      base[1] + radius*std::sin(angle) + sway_y - a*lean*velocity[1],
                      base[2] + 0.3f*width + (height - 0.3f*width)*a*(0.55f + 0.45f*a)*random(0.8f, 1.1f) - a*lean*velocity[2]};
        t.size = thin*width*random(0.45f, 0.6f)*(0.8f + 0.5f*std::sin(PI*std::min(1.0f, 1.5f*a)))*std::pow(1 - a, 0.6f);
        t.angle = random(-0.5f, 0.5f);
        const float fade = std::min(1.0f, 9*a)*std::pow(1 - a, 0.8f)*(0.4f + 0.6f*intensity);
        const float u = std::min(1.0f, 1.25f*a);
        for (int k = 0; k < 3; k++)
        {
            t.rgba[k] = young[k] + u*(flame.rgb[k] - young[k]);
            t.glow[k] = young[k] + u*(old[k] - young[k]);
        }
        t.rgba[3] = (0.4f + 0.15f*fire)*fade;
        t.glow[3] = (0.22f + 0.1f*fire)*fade;
        tongues.push_back(t);
    }
    // The light around it
    ParticleSnapshot::Tongue halo;
    halo.position = {base[0], base[1], base[2] + 0.45f*height};
    halo.size = 0.9f*height + width;
    halo.angle = 0;
    halo.rgba = {0, 0, 0, 0};
    halo.glow = {flame.rgb[0], flame.rgb[1], flame.rgb[2],
                 (0.15f + 0.03f*static_cast<float>(std::sin(11*phase) + std::sin(17.3*phase)))*std::sqrt(intensity)};
    tongues.push_back(halo);
}

std::vector<Particles::BodyPose> Particles::ghost_poses(const Ghost& ghost, const mjModel* m, const mjData* d, const int& root)
{
    std::vector<std::pair<int, double>> joints;
    for (const auto& [name, position] : ghost.joints)
        if (const int id = mj_name2id(m, mjOBJ_JOINT, name.c_str()); id >= 0)
            joints.push_back({id, position});
    auto position_of = [&](const int& joint) {
        for (const auto& [id, position] : joints)
            if (id == joint)
                return static_cast<mjtNum>(position);
        return d->qpos[m->jnt_qposadr[joint]];
    };

    // As mj_kinematics(). What was not moved is exactly where the body is: after a step, the poses of the bodies are those of the
    // joints before it
    std::vector<BodyPose> poses;
    std::vector<bool> moved;
    for (int body = root; body < m->nbody && (body == root || m->body_parentid[body] >= root); body++)
    {
        BodyPose pose;
        mjtNum* p = pose.position.data();
        mjtNum* q = pose.rotation.data();
        const int first = m->body_jntadr[body], count = m->body_jntnum[body];
        const bool is_free = count == 1 && m->jnt_type[first] == mjJNT_FREE;
        moved.push_back((body == root ? ghost.has_base : moved[m->body_parentid[body] - root])
                        || std::any_of(joints.begin(), joints.end(), [&](const auto& joint) {
                               return joint.first >= first && joint.first < first + count;
                           }));
        if (!moved.back())
        {
            mju_copy3(p, d->xpos + 3*body);
            mju_copy4(q, d->xquat + 4*body);
            poses.push_back(pose);
            continue;
        }
        if (body == root && ghost.has_base)
        {
            std::copy_n(ghost.base.data(), 3, p);
            std::copy_n(ghost.base.data() + 3, 4, q);
        }
        else
        {
            const int parent = m->body_parentid[body], mocap = m->body_mocapid[body];
            const mjtNum* parent_position = body == root ? d->xpos + 3*parent : poses[parent - root].position.data();
            const mjtNum* parent_rotation = body == root ? d->xquat + 4*parent : poses[parent - root].rotation.data();
            mju_rotVecQuat(p, mocap >= 0 ? d->mocap_pos + 3*mocap : m->body_pos + 3*body, parent_rotation);
            mju_addTo3(p, parent_position);
            mju_mulQuat(q, parent_rotation, mocap >= 0 ? d->mocap_quat + 4*mocap : m->body_quat + 4*body);
        }
        mju_normalize4(q);
        for (int j = first; j < first + count && !is_free; j++)
        {
            const mjtNum* at = m->jnt_pos + 3*j;
            const mjtNum moved = m->jnt_type[j] == mjJNT_BALL ? 0 : position_of(j) - m->qpos0[m->jnt_qposadr[j]];
            if (m->jnt_type[j] == mjJNT_SLIDE)
            {
                mjtNum axis[3];
                mju_rotVecQuat(axis, m->jnt_axis + 3*j, q);
                mju_addToScl3(p, axis, moved);
                continue;
            }
            mjtNum turn[4], anchor[3], back[3];
            if (m->jnt_type[j] == mjJNT_BALL)
            {
                mju_copy4(turn, d->qpos + m->jnt_qposadr[j]);
                mju_normalize4(turn);
            }
            else
                mju_axisAngle2Quat(turn, m->jnt_axis + 3*j, moved);
            mju_rotVecQuat(anchor, at, q);
            mju_addTo3(anchor, p);
            mju_mulQuat(q, q, turn);
            mju_rotVecQuat(back, at, q);
            mju_sub3(p, anchor, back);
        }
        mju_normalize4(q);
        poses.push_back(pose);
    }
    return poses;
}

bool Particles::beam(const Laser& laser, const mjModel* m, const mjData* d, ParticleSnapshot::Beam& beam) const
{
    Place place;
    if (!place_of_(laser, d, place))
        return false;
    // The groups that are seen by default. Its body does not stop it, nor the object in which it starts
    static constexpr mjtByte GROUPS[mjNGROUP] = {1, 1, 1, 0, 0, 0};
    double range = laser.range, start = 0;
    beam.hits = false;
    for (int i = 0; i < 8 && !beam.hits; i++)
    {
        mjtNum from[3], normal[3] = {0, 0, 0};
        mju_addScl3(from, place.position.data(), place.z.data(), start);
        const mjtNum distance = mj_ray(m, d, from, place.z.data(), GROUPS, 1, place.body > 0 ? place.body : -1, nullptr, normal);
        if (distance < 0 || start + distance > range)
            break;
        beam.hits = mju_dot3(normal, place.z.data()) <= 0;
        start += distance + (beam.hits ? 0 : 1e-5);
    }
    if (beam.hits)
        range = start;
    for (int k = 0; k < 3; k++)
    {
        beam.start[k] = static_cast<float>(place.position[k]);
        beam.end[k] = static_cast<float>(place.position[k] + range*place.z[k]);
    }
    beam.width = laser.width;
    beam.intensity = laser.intensity;
    beam.rgb = laser.rgb;
    return true;
}

InkTouch Particles::touch(const Pen& pen, const mjModel* m, const mjData* d) const
{
    static constexpr double PRESSED = 0.005;  // how much the tip can be inside of the object, since the contacts are not rigid
    static constexpr mjtByte GROUPS[mjNGROUP] = {1, 1, 1, 0, 0, 0};  // those that are seen by default
    InkTouch result;
    Place place;
    if (!place_of_(pen, d, place))
        return result;
    const double behind = std::min<double>(PRESSED, pen.range);
    double start = -behind;
    for (int i = 0; i < 16; i++)
    {
        mjtNum from[3], normal[3] = {0, 0, 0};
        int geom = -1;
        mju_addScl3(from, place.position.data(), place.z.data(), start);
        const mjtNum distance = mj_ray(m, d, from, place.z.data(), GROUPS, 1, place.body > 0 ? place.body : -1, &geom, normal);
        if (distance < 0 || geom < 0 || start + distance > pen.range)
            return result;
        const int body = m->geom_bodyid[geom];
        // What it leaves behind, or what holds it, does not stop it
        const bool is_its_own = place.body > 0 && m->body_weldid[place.body] > 0 && m->body_weldid[body] == m->body_weldid[place.body];
        if (mju_dot3(normal, place.z.data()) >= 0 || is_its_own)
        {
            start += distance + 1e-5;
            continue;
        }
        mjtNum point[3], local[3];
        mju_addScl3(point, from, place.z.data(), distance);
        mju_subFrom3(point, d->xpos + 3*body);
        const mjtNum* R = d->xmat + 9*body;
        mju_mulMatTVec3(local, R, point);
        for (int k = 0; k < 3; k++)
            result.position[k] = static_cast<float>(local[k]);
        result.normal = to_body(R, {static_cast<float>(normal[0]), static_cast<float>(normal[1]), static_cast<float>(normal[2])});
        result.body = body;
        result.rgba = pen.rgba;
        return result;
    }
    return result;
}

void Particles::replace_smokes(const std::set<std::string>& removed, const std::map<std::string, Smoke>& smokes)
{
    std::lock_guard<std::mutex> lock(mutex_);
    version_++;
    for (const std::string& name : removed)
        if (!smokes.count(name))
            smokes_.erase(name);
    for (const auto& [name, smoke] : smokes)
    {
        Smoke& s = smokes_[name];
        const Smoke before = s;
        s = smoke;
        if (before.source == s.source && before.source_name == s.source_name)
        {
            s.placed = before.placed;
            s.position = before.position;
            s.pending = before.pending;
        }
    }
}

void Particles::emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _emit_sparks(position, direction, intensity, speed, time_);
}

void Particles::emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                            const double& time)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _emit_sparks(position, direction, intensity, speed, time);
}

void Particles::_emit_sparks(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                             const double& time)
{
    if (intensity <= 0)
        return;
    const Vector z = (1/norm(direction))*direction;
    const Vector x = perpendicular(z), y = cross(z, x);
    const int count = std::max(1, static_cast<int>(std::lround(MAX_SPARKS_PER_BURST*intensity)));
    for (int i = 0; i < count && sparks_.size() < MAX_SPARKS; i++)
    {
        const float angle = _random(0, 2*PI), tilt = 1.1f*std::sqrt(_random(0, 1));
        const Vector d = std::cos(tilt)*z + std::sin(tilt)*(std::cos(angle)*x + std::sin(angle)*y);
        Spark spark;
        spark.birth = time;
        spark.duration = spark.end = _random(0.25f, static_cast<float>(SPARKS_LAST));
        spark.width = 0.8f + 0.7f*intensity;
        spark.bounces = 0;
        spark.velocity = speed*_random(0.3f, 1.0f)*d;
        spark.path.push_back(position);
        sparks_.push_back(std::move(spark));
    }
    if (flashes_.size() < MAX_SPARKS)
        flashes_.push_back({time, position, (0.035f + 0.06f*intensity)*std::sqrt(speed)*_random(0.7f, 1.3f)});
}

void Particles::clear(const double& time)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _clear(time);
    for (auto& [name, drawing] : drawings_)
        if (!pens_.at(name).replayed)
            drawing.clear();
}

void Particles::_clear(const double& time)
{
    time_ = time;
    puffs_.clear();
    sparks_.clear();
    flashes_.clear();
    papers_.clear();
    for (auto& [name, smoke] : smokes_)
        smoke.placed = false;
}

void Particles::step(const mjModel* m, const mjData* d, const double& max_elapsed)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const double time = d->time;
    for (const auto& [name, pen] : pens_)
        if (!pen.replayed)
        {
            const InkTouch place = pen.enabled ? touch(pen, m, d) : InkTouch();
            drawings_.at(name).touch(place, place.body >= 0 ? mj_id2name(m, mjOBJ_BODY, place.body) : nullptr);
        }
    if (smokes_.empty() && puffs_.empty() && sparks_.empty() && flashes_.empty() && papers_.empty())
    {
        time_ = time;
        return;
    }
    if (std::abs(time - time_) > max_elapsed)
        _clear(time);
    if (time < time_)  // a replay went backwards: what was not born yet
    {
        std::erase_if(puffs_, [&time](const Puff& p) { return p.birth > time; });
        std::erase_if(sparks_, [&time](const Spark& s) { return s.birth > time; });
        std::erase_if(flashes_, [&time](const Flash& f) { return f.birth > time; });
        std::erase_if(papers_, [&time](const Paper& p) { return p.birth > time; });
        time_ = time;
    }

    for (auto& [name, smoke] : smokes_)
    {
        Place place{};
        const bool exists = place_of_(smoke, d, place);
        Vector position;
        std::copy(place.position.begin(), place.position.end(), position.begin());
        _emit_smoke(smoke, exists, position, time);
    }
    time_ = time;

    const Vector gravity = {static_cast<float>(m->opt.gravity[0]), static_cast<float>(m->opt.gravity[1]),
                            static_cast<float>(m->opt.gravity[2])};
    for (Spark& s : sparks_)
        while (SPARK_STEP*(s.path.size() - 1) < time - s.birth && SPARK_STEP*(s.path.size() - 1) < s.end)
            _advance(s, m, d, gravity);
    const Vector down = norm(gravity) > 0 ? (1/norm(gravity))*gravity : Vector{0, 0, 0};
    for (Paper& p : papers_)
    {
        auto end = [&p]() { return p.start + PAPER_STEP*static_cast<double>(p.path.size() - 1); };
        while (p.body < 0 && end() < time + PAPER_STEP + p.ahead)
            _advance(p, m, d, gravity);
        if (p.body < 0 || end() > time)
            continue;
        // It slips if what it lies on turned
        const mjtNum* R = d->xmat + 9*p.body;
        p.position = at_body(d, p.body, p.place);
        if (dot(to_world(R, p.normal), down) > -MIN_FLATNESS)
            _fall_again(p, p.position + 0.01f*to_world(R, p.normal), time);
    }

    std::erase_if(puffs_, [&time](const Puff& p) { return time - p.birth > p.duration + KEPT; });
    std::erase_if(sparks_, [&time](const Spark& s) { return time - s.birth > s.end + KEPT; });
    std::erase_if(flashes_, [&time](const Flash& f) { return time - f.birth > FLASH_DURATION + KEPT; });
    std::erase_if(papers_, [&time](const Paper& p) { return time - p.birth > p.duration + KEPT; });
}

void Particles::_emit_smoke(Smoke& smoke, const bool& exists, const Vector& position, const double& time)
{
    const Vector before = smoke.placed ? smoke.position : position;
    smoke.position = position;
    smoke.placed = exists;
    if (!exists || !smoke.enabled || smoke.intensity <= 0)
    {
        smoke.pending = 0;
        return;
    }
    const double elapsed = time - time_;
    const double added = (MIN_PUFFS_PER_SECOND + smoke.intensity*(MAX_PUFFS_PER_SECOND - MIN_PUFFS_PER_SECOND))*elapsed;
    const double first = 1 - smoke.pending;  // what is missing for the next one
    smoke.pending += added;
    for (int i = 0; smoke.pending >= 1; i++, smoke.pending -= 1)
    {
        if (puffs_.size() >= MAX_PUFFS)
            continue;
        const double when = std::clamp((first + i)/added, 0.0, 1.0);  // from the last step to this one
        Puff puff;
        puff.birth = time_ + when*elapsed;
        puff.position = before + static_cast<float>(when)*(position - before);
        puff.velocity = {_random(-0.03f, 0.03f), _random(-0.03f, 0.03f), _random(0.2f, 0.35f)};
        const float shade = _random(0.85f, 1.1f);
        for (int k = 0; k < 3; k++)
            puff.rgba[k] = shade*smoke.rgb[k];
        puff.rgba[3] = MAX_OPACITY*smoke.intensity;
        puff.size = smoke.size*_random(0.8f, 1.2f);
        puff.duration = smoke.duration*_random(0.7f, 1.3f);
        puff.angle = _random(0, 2*PI);
        puff.spin = _random(-0.6f, 0.6f);
        // The waves of the air depend on the place and on the time, so the puffs that come out together move together
        puff.phase = static_cast<float>(std::fmod(5*puff.position[2] + 1.3*puff.birth, 2*static_cast<double>(PI)))
                     + _random(0, 0.6f);
        puffs_.push_back(puff);
    }
}

void Particles::_advance(Spark& s, const mjModel* m, const mjData* d, const Vector& gravity)
{
    const Vector from = s.path.back();
    s.velocity = s.velocity + SPARK_STEP*gravity;
    s.velocity = (1 - 0.8f*SPARK_STEP)*s.velocity;  // the air
    const Vector step = SPARK_STEP*s.velocity;
    // It bounces on what it finds in its way, as it is now
    const mjtNum start[3] = {from[0], from[1], from[2]};
    const mjtNum way[3] = {step[0], step[1], step[2]};
    mjtNum normal[3] = {0, 0, 0};
    const mjtNum distance = norm(step) > 1e-6f ? mj_ray(m, d, start, way, nullptr, 1, -1, nullptr, normal) : -1;
    const Vector n = {static_cast<float>(normal[0]), static_cast<float>(normal[1]), static_cast<float>(normal[2])};
    // A spark that starts inside an object (e.g., the tool that makes it) leaves it
    if (distance < 0 || distance > 1 || dot(n, step) >= 0)
    {
        s.path.push_back(from + step);
        return;
    }
    s.path.push_back(from + static_cast<float>(distance)*step + 0.001f*n);
    s.velocity = s.velocity - (1 + _random(0.2f, 0.5f))*dot(s.velocity, n)*n;
    s.velocity = _random(0.4f, 0.8f)*s.velocity;
    if (++s.bounces > MAX_BOUNCES)
        s.end = std::min(s.end, SPARK_STEP*static_cast<float>(s.path.size() - 1));
}

void Particles::emit_confetti(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                              const float& size)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _emit_confetti(position, direction, intensity, speed, size, time_);
}

void Particles::emit_confetti(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                              const float& size, const double& time)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _emit_confetti(position, direction, intensity, speed, size, time);
}

void Particles::_emit_confetti(const Vector& position, const Vector& direction, const float& intensity, const float& speed,
                               const float& size, const double& time)
{
    static constexpr std::array<std::array<float, 3>, 7> COLORS = {{{0.95f, 0.18f, 0.22f}, {1.0f, 0.80f, 0.10f},
        {0.15f, 0.75f, 0.35f}, {0.15f, 0.50f, 0.98f}, {0.95f, 0.30f, 0.70f}, {1.0f, 0.50f, 0.10f}, {0.20f, 0.82f, 0.88f}}};
    if (intensity <= 0)
        return;
    const Vector z = (1/norm(direction))*direction;
    const Vector x = perpendicular(z), y = cross(z, x);
    const int count = std::max(1, static_cast<int>(std::lround(MAX_PAPERS_PER_BURST*intensity)));
    for (int i = 0; i < count && papers_.size() < MAX_PAPERS; i++)
    {
        const float angle = _random(0, 2*PI), tilt = 0.55f*std::sqrt(_random(0, 1));
        Paper p;
        p.birth = p.start = time;
        p.duration = _random(0.6f, 1.0f)*static_cast<float>(CONFETTI_LASTS);
        p.velocity = speed*_random(0.3f, 1.0f)*(std::cos(tilt)*z + std::sin(tilt)*(std::cos(angle)*x + std::sin(angle)*y));
        p.path.push_back(position);
        p.size = size;
        p.rgb = COLORS[static_cast<std::size_t>(generator_() % COLORS.size())];
        const float around = _random(0, 2*PI), height = _random(-0.4f, 0.4f), across = std::sqrt(1 - height*height);
        p.axis = {across*std::cos(around), across*std::sin(around), height};
        p.phase = _random(0, 2*PI);
        p.spin = _random(6, 15)*(_random(0, 1) < 0.5f ? -1.0f : 1.0f);
        p.turn = _random(-2, 2);
        p.drag = _random(1.8f, 2.8f);
        p.ahead = _random(0, PAPER_STEP);
        papers_.push_back(std::move(p));
    }
}

void Particles::release_confetti()
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (Paper& p : papers_)
        if (p.body >= 0)
            _fall_again(p, p.position, time_);
}

void Particles::_fall_again(Paper& p, const Vector& position, const double& time)
{
    p.body = -1;
    p.start = time;
    p.velocity = {0, 0, 0};
    p.path = {position};
}

void Particles::_advance(Paper& p, const mjModel* m, const mjData* d, const Vector& gravity)
{
    // The air stops a paper much more than a spark, holds most of its weight, and sways it while it falls
    const Vector from = p.path.back();
    p.velocity = p.velocity + PAPER_STEP*(0.2f*gravity - p.drag*p.velocity);
    const float t = PAPER_STEP*static_cast<float>(p.path.size());
    const float sway = 0.45f*std::min(1.0f, norm(p.velocity));
    const Vector step = PAPER_STEP*(p.velocity + Vector{sway*std::cos(0.45f*p.spin*t + p.phase), sway*std::sin(0.4f*p.spin*t + 2*p.phase), 0});
    const mjtNum start[3] = {from[0], from[1], from[2]};
    const mjtNum way[3] = {step[0], step[1], step[2]};
    mjtNum normal[3] = {0, 0, 0};
    int geom = -1;
    const mjtNum distance = norm(step) > 1e-6f ? mj_ray(m, d, start, way, nullptr, 1, -1, &geom, normal) : -1;
    const Vector n = {static_cast<float>(normal[0]), static_cast<float>(normal[1]), static_cast<float>(normal[2])};
    if (distance < 0 || distance > 1 || geom < 0 || dot(n, step) >= 0)
    {
        p.path.push_back(from + step);
        return;
    }
    p.position = from + static_cast<float>(distance)*step + PAPER_HEIGHT*p.size*n;
    p.path.push_back(p.position);
    if (dot(n, gravity) >= -MIN_FLATNESS*norm(gravity) || norm(gravity) <= 0)  // a wall, or a ceiling
    {
        p.velocity = p.velocity - 1.1f*dot(p.velocity, n)*n;
        return;
    }
    // It lies there, also if it moves
    p.body = m->geom_bodyid[geom];
    const mjtNum* R = d->xmat + 9*p.body;
    const mjtNum* o = d->xpos + 3*p.body;
    const Vector origin = {static_cast<float>(o[0]), static_cast<float>(o[1]), static_cast<float>(o[2])};
    p.place = to_body(R, p.position - origin);
    p.normal = to_body(R, n);
}

// The pose of a zone or a cloud in the world: that of its source and its own one
template<typename Item, typename Drawn>
static void pose_in_world(const Particles::Place& place, const Item& item, Drawn& drawn)
{
    mjtNum position[3], own[9], rotation[9];
    mju_mulMatVec3(position, place.rotation.data(), item.position.data());
    mju_quat2Mat(own, item.rotation.data());
    mju_mulMatMat(rotation, place.rotation.data(), own, 3, 3, 3);
    for (int k = 0; k < 3; k++)
    {
        drawn.position[k] = static_cast<float>(place.position[k] + position[k]);
        for (int axis = 0; axis < 3; axis++)
            drawn.axes[axis][k] = static_cast<float>(rotation[3*k + axis]);
    }
}

ParticleSnapshot Particles::snapshot(const mjModel* m, const mjData* d, const bool& with_particles, const bool& with_annotations,
                                     const bool& with_captions)
{
    const double time = d->time;
    ParticleSnapshot snapshot;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& [name, arrow] : arrows_)
    {
        Place place;
        if (!with_annotations || !arrow.enabled || !layers_.is_visible(arrow.layer) || !place_of_(arrow, d, place))
            continue;
        ParticleSnapshot::Arrow a;
        for (int k = 0; k < 3; k++)
        {
            a.start[k] = static_cast<float>(place.position[k]);
            a.end[k] = static_cast<float>(place.position[k] + arrow.scale*arrow.vector[k]);
        }
        a.width = arrow.width;
        a.rgba = arrow.rgba;
        snapshot.arrows.push_back(a);
    }
    for (const auto& [name, text] : texts_)
    {
        Place place;
        if (!with_annotations || !text.enabled || !layers_.is_visible(text.layer) || text.text.empty() || !place_of_(text, d, place))
            continue;
        ParticleSnapshot::Text t;
        for (int k = 0; k < 3; k++)
            t.position[k] = static_cast<float>(place.position[k] + text.offset[k]);
        t.text = text.text;
        t.size = text.size;
        t.rgba = text.rgba;
        snapshot.texts.push_back(std::move(t));
    }
    for (const auto& [name, measurement] : measurements_)
    {
        ParticleSnapshot::Measurement s;
        if (!with_annotations || !measurement.enabled || !layers_.is_visible(measurement.layer) || !measure_(measurement, d, s))
            continue;
        s.name = name;
        s.rgba = measurement.rgba;
        snapshot.measurements.push_back(std::move(s));
    }
    for (const auto& [name, zone] : zones_)
    {
        Place place;
        if (!with_annotations || !zone.enabled || !layers_.is_visible(zone.layer) || !place_of_(zone, d, place))
            continue;
        ParticleSnapshot::Zone z;
        z.shape = zone.shape;
        pose_in_world(place, zone, z);
        for (int k = 0; k < 3; k++)
            z.size[k] = static_cast<float>(zone.size[k]);
        z.rgba = zone.rgba;
        snapshot.zones.push_back(z);
    }
    for (const auto& [name, cloud] : clouds_)
    {
        Place place;
        if (!with_annotations || !cloud.enabled || !layers_.is_visible(cloud.layer) || cloud.points->size() == 0 || !place_of_(cloud, d, place))
            continue;
        ParticleSnapshot::Cloud c;
        c.points = cloud.points;
        pose_in_world(place, cloud, c);
        c.size = cloud.size;
        c.rgba = cloud.rgba;
        snapshot.clouds.push_back(c);
    }
    for (const auto& [name, ghost] : ghosts_)
    {
        Place place;
        if (!with_annotations || !ghost.enabled || !layers_.is_visible(ghost.layer) || !place_of_(ghost, d, place))
            continue;
        const int root = place.body;
        ParticleSnapshot::Ghost g;
        g.rgba = ghost.rgba;
        const std::vector<BodyPose> poses = ghost_poses(ghost, m, d, root);
        for (int body = root; body < root + static_cast<int>(poses.size()); body++)
            for (int i = m->body_geomadr[body]; i < m->body_geomadr[body] + m->body_geomnum[body]; i++)
            {
                const float alpha = m->geom_matid[i] >= 0 ? m->mat_rgba[4*m->geom_matid[i] + 3] : m->geom_rgba[4*i + 3];
                // Those that are seen by default: the other groups have, e.g., the shapes of the collisions
                if (m->geom_group[i] > 2 || alpha == 0)
                    continue;
                mjtNum position[3], rotation[4], matrix[9];
                const BodyPose& pose = poses[body - root];
                mju_rotVecQuat(position, m->geom_pos + 3*i, pose.rotation.data());
                mju_addTo3(position, pose.position.data());
                mju_mulQuat(rotation, pose.rotation.data(), m->geom_quat + 4*i);
                mju_quat2Mat(matrix, rotation);
                ParticleSnapshot::Ghost::Part part{m->geom_type[i], m->geom_dataid[i], {}, {}};
                for (int k = 0; k < 3; k++)
                {
                    for (int axis = 0; axis < 3; axis++)
                        part.pose[4*axis + k] = static_cast<float>(matrix[3*k + axis]);
                    part.pose[12 + k] = static_cast<float>(position[k]);
                    part.size[k] = static_cast<float>(m->geom_size[3*i + k]);
                }
                part.pose[15] = 1;
                g.parts.push_back(part);
            }
        snapshot.ghosts.push_back(std::move(g));
    }
    // The callouts are below the texts on the screen, e.g., a title
    for (const CAPTION type : {CAPTION::CALLOUT, CAPTION::SCREEN_TEXT})
        for (const auto& [name, caption] : _captions(type))
        {
            if (!with_captions || !caption.enabled || !layers_.is_visible(caption.layer))
                continue;
            ScreenCaption c{name, caption.text, caption.position, caption.size, caption.rgba, caption.font, type == CAPTION::CALLOUT, caption.style,
                            caption.line_color(), caption.text_color(), caption.text_rgba.has_value(), -1, {}};
            if (c.is_callout)
            {
                Place place;
                if (!place_of_(caption, d, place))
                    continue;
                c.body = place.body;
                if (caption.source == Simulator::TRAIL_SOURCE::BODY)
                    // The middle of a whole robot can be in the air: what has no frame points at the body
                    c.target = target_points_.find(m, d, place.body, caption.with_children && caption.style == Simulator::CALLOUT_STYLE::FRAME);
                if (c.target.empty())  // a place
                    c.target.push_back({static_cast<float>(place.position[0]), static_cast<float>(place.position[1]), static_cast<float>(place.position[2])});
            }
            snapshot.captions.push_back(std::move(c));
        }
    if (!with_particles)
        return snapshot;
    for (const auto& [name, drawing] : drawings_)
        for (const InkDrawing::Stroke& stroke : drawing.strokes())
        {
            if (stroke.body >= m->nbody)
                continue;
            ParticleSnapshot::Ink ink{drawing.triangles(stroke), stroke.body, {}};
            for (int k = 0; k < 3; k++)
            {
                for (int axis = 0; axis < 3; axis++)
                    ink.pose[4*axis + k] = static_cast<float>(d->xmat[9*stroke.body + 3*k + axis]);
                ink.pose[12 + k] = static_cast<float>(d->xpos[3*stroke.body + k]);
            }
            ink.pose[15] = 1;
            snapshot.inks.push_back(std::move(ink));
        }
    for (const auto& [name, laser] : lasers_)
    {
        ParticleSnapshot::Beam b;
        if (laser.enabled && laser.intensity > 0 && beam(laser, m, d, b))
            snapshot.beams.push_back(b);
    }
    for (const auto& [name, flame] : flames_)
    {
        Place place;
        if (!flame.enabled || flame.intensity <= 0 || !place_of_(flame, d, place))
            continue;
        Vector base, velocity{};
        std::copy(place.position.begin(), place.position.end(), base.begin());
        if (flame.source != Simulator::TRAIL_SOURCE::REFERENCE_FRAME)
        {
            const bool is_body = flame.source == Simulator::TRAIL_SOURCE::BODY;
            const int id = mj_name2id(m, is_body ? mjOBJ_BODY : mjOBJ_SITE, flame.source_name.c_str());
            mjtNum v[6];  // angular and linear
            mj_objectVelocity(m, d, is_body ? mjOBJ_XBODY : mjOBJ_SITE, id, v, 0);
            const mjtNum speed = mju_norm3(v + 3);
            for (int k = 0; k < 3 && std::isfinite(speed); k++)
                velocity[k] = static_cast<float>(v[3 + k]);
        }
        add_tongues(snapshot.tongues, name, flame, base, velocity, time);
    }
    snapshot.puffs.reserve(puffs_.size());
    for (const Puff& p : puffs_)
    {
        const float age = static_cast<float>(time - p.birth);
        if (age < 0 || age >= p.duration)
            continue;
        // The air slows it down, the heat raises it, and the waves of the air bend it more and more
        const float slowed = (1 - std::exp(-1.5f*age))/1.5f;
        const float waves = 0.12f*age*age/(age*age + 0.8f);
        const Vector position = {p.position[0] + slowed*p.velocity[0] + waves*(std::cos(p.phase) - std::cos(p.phase + 2.8f*age)),
                                 p.position[1] + slowed*p.velocity[1]
                                     + waves*(std::cos(p.phase + 2) - std::cos(p.phase + 2 + 2.9f*age)),
                                 p.position[2] + 0.3f*age + slowed*(p.velocity[2] - 0.3f)};
        const float t = age/p.duration;
        std::array<float, 4> rgba = p.rgba;
        rgba[3] *= std::min(1.0f, 12*t)*std::pow(1 - t, 1.5f);
        snapshot.puffs.push_back({position, p.size*(1 + 6*std::sqrt(t)*t + 2*t), p.angle + age*p.spin, rgba});
    }
    snapshot.sparks.reserve(sparks_.size());
    for (const Spark& s : sparks_)
    {
        const float age = static_cast<float>(time - s.birth);
        if (age < 0 || age >= s.end)
            continue;
        const std::size_t i = std::min(static_cast<std::size_t>(age/SPARK_STEP), s.path.size() - 1);
        const float rest = age - SPARK_STEP*static_cast<float>(i);
        const Vector velocity = i + 1 < s.path.size() ? (1/SPARK_STEP)*(s.path[i + 1] - s.path[i]) : s.velocity;
        snapshot.sparks.push_back({s.path[i] + rest*velocity, velocity, age/s.duration, s.width});
    }
    for (const Flash& f : flashes_)
    {
        const float age = static_cast<float>(time - f.birth);
        if (age >= 0 && age < FLASH_DURATION)
            snapshot.flashes.push_back({f.position, f.size, age/FLASH_DURATION});
    }
    snapshot.papers.reserve(papers_.size());
    for (const Paper& p : papers_)
    {
        const float age = static_cast<float>(time - p.birth);
        if (age < 0 || age >= p.duration)
            continue;
        const float scale = std::min(1.0f, 2*(p.duration - age));  // it vanishes at the end
        const float t = std::max(0.0f, static_cast<float>(time - p.start));
        ParticleSnapshot::Paper paper;
        paper.rgb = p.rgb;
        Vector x, y;
        if (p.body >= 0 && t >= PAPER_STEP*static_cast<float>(p.path.size() - 1))
        {
            paper.position = at_body(d, p.body, p.place);
            // Almost flat, with any direction
            const Vector n = p.normal + 0.1f*p.axis;
            const Vector normal = to_world(d->xmat + 9*p.body, (1/norm(n))*n);
            const Vector a = perpendicular(normal), b = cross(normal, a);
            x = std::cos(p.phase)*a + std::sin(p.phase)*b;
            y = cross(normal, x);
        }
        else
        {
            // A smooth curve through the points of its path
            const std::size_t last = p.path.size() - 1;
            const std::size_t i = std::min(static_cast<std::size_t>(t/PAPER_STEP), last);
            const Vector &a = p.path[i > 0 ? i - 1 : 0], &b = p.path[i], &c = p.path[std::min(i + 1, last)], &e = p.path[std::min(i + 2, last)];
            const float u = std::min(1.0f, t/PAPER_STEP - static_cast<float>(i));
            paper.position = b + 0.5f*u*((c - a) + u*((2.0f*a - 5.0f*b) + (4.0f*c - e) + u*(3.0f*(b - c) + (e - a))));
            const float turned = p.turn*age, angle = p.phase + p.spin*age;
            x = {std::cos(turned)*p.axis[0] - std::sin(turned)*p.axis[1], std::sin(turned)*p.axis[0] + std::cos(turned)*p.axis[1], p.axis[2]};
            const Vector v = perpendicular(x);
            y = std::cos(angle)*v + std::sin(angle)*cross(x, v);
        }
        paper.x = 0.5f*scale*p.size*x;
        paper.y = 0.5f*scale*p.size*PAPER_WIDTH*y;
        snapshot.papers.push_back(paper);
    }
    return snapshot;
}

//--------------------------------------------------------------------------------------------------
// ParticlePainter
//--------------------------------------------------------------------------------------------------

void ParticlePainter::draw(const mjvScene& scn, const mjrContext& con, ParticleSnapshot& snapshot)
{
    auto& [puffs, sparks, flashes, beams, arrows, texts, zones, ghosts, clouds, tongues, papers, measurements, inks, wakes, captions] = snapshot;
    // The views of the depth and of the segmentation replace the colors of the scene
    if ((puffs.empty() && sparks.empty() && flashes.empty() && beams.empty() && arrows.empty() && texts.empty() && zones.empty()
         && ghosts.empty() && clouds.empty() && tongues.empty() && papers.empty() && measurements.empty() && inks.empty()
         && wakes.empty())
        || scn.flags[mjRND_DEPTH] || scn.flags[mjRND_SEGMENT])
        return;

    Eye eye;
    Vector forward, up;
    for (int k = 0; k < 3; k++)
    {
        eye.position[k] = 0.5f*(scn.camera[0].pos[k] + scn.camera[1].pos[k]);
        forward[k] = scn.camera[0].forward[k];
        up[k] = scn.camera[0].up[k];
    }
    const Vector right = cross(forward, up);
    if (scn.camera[0].orthographic)
    {
        constexpr float DISTANCE = 1.2071f;  // for each meter of height, with the field of view of MuJoCo, 45 degrees
        eye.position = -DISTANCE*static_cast<float>(mjv_frustumHeight(&scn))*forward;
        eye.orthographic = true;
    }

    glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_POLYGON_BIT | GL_LIGHTING_BIT
                 | GL_TEXTURE_BIT);
    glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
#ifdef __APPLE__
    // The GUI leaves its buffer of indices bound, since this context does not have the vertex array objects that hold it in the other
    // systems. The indices of glDrawElements() would be read from it, and not from the memory
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
#endif
    if (!texture_)
        texture_ = make_texture();
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glDisable(GL_CULL_FACE);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_TEXTURE_CUBE_MAP);
    for (const GLenum coordinate : {GL_TEXTURE_GEN_S, GL_TEXTURE_GEN_T, GL_TEXTURE_GEN_R, GL_TEXTURE_GEN_Q})
        glDisable(coordinate);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, texture_);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glShadeModel(GL_SMOOTH);
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);  // also in the wireframe view
    glEnable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_GEQUAL);  // the depth of MuJoCo is reversed: the nearest has the greatest value
    glDepthMask(GL_FALSE);
    glDisableClientState(GL_NORMAL_ARRAY);
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_COLOR_ARRAY);
    glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    glMatrixMode(GL_TEXTURE);
    glPushMatrix();
    glLoadIdentity();

    Vector light = 0.7f*up - forward + 0.3f*right;
    light = (1/norm(light))*light;

    // What the pens drew, which is on the surfaces
    if (!inks.empty())
        draw_inks(inks, eye);

    // The arrows, first, as they are solid: from the farthest one, for those that are not opaque
    if (!arrows.empty())
    {
        std::sort(arrows.begin(), arrows.end(), [&](const ParticleSnapshot::Arrow& a, const ParticleSnapshot::Arrow& b) {
            return dot(forward, a.start + a.end) > dot(forward, b.start + b.end);
        });
        std::vector<Vertex> solid;
        for (const ParticleSnapshot::Arrow& arrow : arrows)
            add_arrow(solid, arrow, eye, light);
        glDisable(GL_TEXTURE_2D);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_TRUE);
        draw_quads(solid);
        glDepthMask(GL_FALSE);
        glDisable(GL_CULL_FACE);
        glEnable(GL_TEXTURE_2D);
    }

    // The point clouds: solid too, unless they are transparent
    if (!clouds.empty())
    {
        glDisable(GL_TEXTURE_2D);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        for (const ParticleSnapshot::Cloud& cloud : clouds)
        {
            glDepthMask(cloud.rgba[3] >= 1 ? GL_TRUE : GL_FALSE);
            draw_cloud(cloud, eye, forward, right, up);
        }
        glDepthMask(GL_FALSE);
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glEnable(GL_TEXTURE_2D);
    }

    // The confetti: solid, and both sides are seen
    if (!papers.empty())
    {
        std::vector<Vertex> solid;
        solid.reserve(4*papers.size());
        for (const ParticleSnapshot::Paper& p : papers)
        {
            const Vector normal = cross(p.x, p.y);
            const float area = norm(normal);
            if (area <= 0)
                continue;
            const float facing = std::abs(dot(normal, light))/area;
            const float shade = 0.5f + 0.5f*facing, shine = 0.35f*std::pow(facing, 20.0f);
            const float scale = std::max(1.0f, 0.0019f*norm(eye - p.position)/norm(p.x));  // far away, not smaller than some pixels
            add_quad(solid, p.position, scale*p.x, scale*p.y,
                     {shade*p.rgb[0] + shine, shade*p.rgb[1] + shine, shade*p.rgb[2] + shine, 1});
        }
        glDisable(GL_TEXTURE_2D);
        glDepthMask(GL_TRUE);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1, 1);  // nearer to the camera than what it lies on
        draw_quads(solid);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDepthMask(GL_FALSE);
        glEnable(GL_TEXTURE_2D);
    }

    // The zones. First the opaque ones, which hide what is behind them. Then the others, from the farthest one: first the faces of its
    // other side, and then those that face the camera
    if (!zones.empty())
    {
        std::sort(zones.begin(), zones.end(), [&forward](const ParticleSnapshot::Zone& a, const ParticleSnapshot::Zone& b) {
            return std::pair(!is_opaque(a), -dot(forward, a.position)) < std::pair(!is_opaque(b), -dot(forward, b.position));
        });
        glDisable(GL_TEXTURE_2D);
        glFrontFace(GL_CCW);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        std::vector<Vertex> faces, edges;
        auto add = [&](const ParticleSnapshot::Zone& zone) {
            const std::size_t first_face = faces.size(), first_edge = edges.size();
            add_zone(faces, edges, zone, eye);
            // Nearer to the camera, for a zone on the floor. Not with glPolygonOffset(), which moves the faces that are seen from their
            // side so much that they appear through what hides them
            for (const auto& [vertices, first] : {std::pair(&faces, first_face), std::pair(&edges, first_edge)})
                for (std::size_t i = first; i < vertices->size(); i++)
                {
                    float* p = (*vertices)[i].position;
                    const Vector to_eye = eye - Vector{p[0], p[1], p[2]};
                    for (int k = 0; k < 3; k++)
                        p[k] += 0.0005f*to_eye[k];
                }
        };
        const auto first = std::find_if_not(zones.begin(), zones.end(), is_opaque);
        if (first != zones.begin())  // all at once
        {
            std::for_each(zones.begin(), first, add);
            glDepthMask(GL_TRUE);
            draw_quads(faces);
            draw_quads(edges);
            glDepthMask(GL_FALSE);
        }
        for (auto zone = first; zone != zones.end(); ++zone)
        {
            faces.clear();
            edges.clear();
            add(*zone);
            glEnable(GL_CULL_FACE);
            for (const GLenum hidden : {GL_FRONT, GL_BACK})
            {
                glCullFace(hidden);
                draw_quads(faces);
            }
            glDisable(GL_CULL_FACE);
            draw_quads(edges);
        }
        glEnable(GL_TEXTURE_2D);
    }

    // The wakes: from the farthest one, with a copy of the image so far, which is what is seen through them
    if (!wakes.empty())
    {
        GLint viewport[4];
        std::array<float, 16> model_view, projection, to_image{};
        glGetIntegerv(GL_VIEWPORT, viewport);
        glGetFloatv(GL_MODELVIEW_MATRIX, model_view.data());
        glGetFloatv(GL_PROJECTION_MATRIX, projection.data());
        for (int column = 0; column < 4; column++)
            for (int row = 0; row < 4; row++)
                for (int k = 0; k < 4; k++)
                    to_image[4*column + row] += projection[4*k + row]*model_view[4*column + k];

        std::sort(wakes.begin(), wakes.end(), [&forward](const ParticleSnapshot::Wake& a, const ParticleSnapshot::Wake& b) {
            return dot(forward, a.points.back()) > dot(forward, b.points.back());
        });
        WakeMesh mesh;
        for (const ParticleSnapshot::Wake& wake : wakes)
            add_wake(mesh, wake, eye, right, up, light, to_image);
        if (!mesh.quads.empty() && viewport[2] > 0 && viewport[3] > 0)
        {
            if (!air_texture_)
            {
                glGenTextures(1, &air_texture_);
                air_width_ = air_height_ = 0;
            }
            glBindTexture(GL_TEXTURE_2D, air_texture_);
            if (air_width_ != viewport[2] || air_height_ != viewport[3])
            {
                air_width_ = viewport[2];
                air_height_ = viewport[3];
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, viewport[0], viewport[1], air_width_, air_height_, 0);
            }
            else
                glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, viewport[0], viewport[1], air_width_, air_height_);

            glEnable(GL_CULL_FACE);
            glCullFace(GL_BACK);
            glFrontFace(GL_CCW);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            const WakeMesh::Vertex& v = mesh.vertices.front();
            const auto count = static_cast<GLsizei>(mesh.quads.size());
            glVertexPointer(3, GL_FLOAT, sizeof(v), v.position);
            glTexCoordPointer(4, GL_FLOAT, sizeof(v), v.uv);
            glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(v), v.behind);
            glDrawElements(GL_QUADS, count, GL_UNSIGNED_INT, mesh.quads.data());
            glDisable(GL_TEXTURE_2D);
            glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(v), v.shine);
            glDrawElements(GL_QUADS, count, GL_UNSIGNED_INT, mesh.quads.data());
            glEnable(GL_TEXTURE_2D);
            glDisable(GL_CULL_FACE);
            glBindTexture(GL_TEXTURE_2D, texture_);
        }
    }

    // An image that crosses an object would show the line where they meet. So it is drawn nearer to the camera, by what it
    // measures, and smaller, so that it looks the same
    auto towards_eye = [&eye](const Vector& position, const float& size, float& scale) {
        const Vector to_eye = eye - position;
        const float distance = norm(to_eye);
        const float moved = std::min(size, 0.5f*distance);
        scale = distance > 0 && !eye.orthographic ? 1 - moved/distance : 1;
        return position + (distance > 0 ? moved/distance : 0)*to_eye;
    };

    // The smoke, from the farthest puff to the nearest one
    using Puff = ParticleSnapshot::Puff;
    std::sort(puffs.begin(), puffs.end(), [&forward](const Puff& a, const Puff& b) {
        return dot(forward, a.position) > dot(forward, b.position);
    });
    std::vector<Vertex> vertices;
    vertices.reserve(4*std::max(puffs.size(), sparks.size()));
    for (const Puff& p : puffs)
    {
        float scale;
        const Vector center = towards_eye(p.position, p.size, scale);
        const float c = scale*p.size*std::cos(p.angle), s = scale*p.size*std::sin(p.angle);
        add_quad(vertices, center, c*right + s*up, c*up - s*right, p.rgba);
    }
    use_half(vertices, 0, false);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    draw_quads(vertices);

    // The flames: their color covers what is behind, so that they are also seen in front of something white, and then their glow
    // adds light
    if (!tongues.empty())
    {
        vertices.clear();
        std::vector<Vertex> light_around;
        for (const ParticleSnapshot::Tongue& t : tongues)
        {
            float scale;
            const Vector center = towards_eye(t.position, 2*t.size, scale);
            const float c = scale*t.size*std::cos(t.angle), s = scale*t.size*std::sin(t.angle);
            const float longer = t.rgba[3] > 0 ? 2.0f : 1.0f;  // they are longer than wide
            if (t.rgba[3] > 0)
                add_quad(vertices, center, c*right + s*up, longer*(c*up - s*right), t.rgba);
            add_quad(light_around, center, c*right + s*up, longer*(c*up - s*right), t.glow);
        }
        use_half(vertices, 0, true);
        use_half(light_around, 0, true);
        draw_quads(vertices);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        draw_quads(light_around);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }

    // The sparks: a line along what each one moves in a moment. They cover what is behind, so that they are also seen in front
    // of something white, and then their glow adds light
    vertices.clear();
    std::vector<Vertex> glow;
    glow.reserve(4*(sparks.size() + 2*flashes.size()));
    for (const ParticleSnapshot::Spark& spark : sparks)
    {
        const float t = spark.age;
        const std::array<float, 3> color = spark_color(t);
        const float alpha = std::min(1.0f, 3*(1 - t));
        const Vector to_eye = eye - spark.position;
        const float width = spark.width*std::max(0.0015f, 0.0012f*norm(to_eye));  // not thinner than about a pixel
        Vector along = 0.5f*0.02f*spark.velocity;
        Vector side = cross(along, to_eye);
        if (norm(side) < 1e-9f || norm(along) < width)
        {
            along = width*up;
            side = right;
        }
        side = (width/norm(side))*side;
        const Vector center = spark.position - along;
        add_quad(vertices, center, along + (width/norm(along))*along, side, {color[0], color[1], color[2], alpha});
        add_quad(glow, spark.position, 5*width*right, 5*width*up, {color[0], 0.6f*color[1], 0.4f*color[2], 0.35f*alpha});
    }
    for (const ParticleSnapshot::Flash& f : flashes)
    {
        const float alpha = 1 - f.age;
        float scale;
        const Vector center = towards_eye(f.position, 4*f.size, scale);
        add_quad(glow, center, 2.2f*scale*f.size*right, 2.2f*scale*f.size*up, {0.45f, 0.65f, 1.0f, 0.45f*alpha});
        add_quad(glow, center, 0.6f*scale*f.size*right, 0.6f*scale*f.size*up, {1, 1, 1, alpha});
    }
    // The lasers: a line that covers what is behind, almost white in its middle, and its glow. The smoke that they cross shines
    for (const ParticleSnapshot::Beam& b : beams)
    {
        const std::array<float, 3>& c = b.rgb;
        auto white = [&c](const float& part, const float& alpha) {
            return std::array<float, 4>{c[0] + part*(1 - c[0]), c[1] + part*(1 - c[1]), c[2] + part*(1 - c[2]), alpha};
        };
        const float intensity = b.intensity, length = norm(b.end - b.start);
        if (length < 1e-6f)
            continue;
        add_beam(vertices, b.start, b.end, eye, right, b.width, 2, !b.hits, white(0.6f*intensity, std::min(1.0f, 0.25f + intensity)));
        add_beam(glow, b.start, b.end, eye, right, 4*b.width, 6, !b.hits, white(0, 0.7f*intensity));
        const Vector z = (1/length)*(b.end - b.start);
        for (const Puff& p : puffs)
        {
            const float along = dot(p.position - b.start, z);
            const float d = norm(p.position - b.start - along*z), radius = 0.8f*p.size;
            if (d >= radius || along < 0 || along > length)
                continue;
            const float half = std::sqrt(radius*radius - d*d);
            const float from = std::max(0.0f, along - half), to = std::min(length, along + half);
            Vector side = cross(z, eye - p.position);
            side = norm(side) > 1e-6f ? (1/norm(side))*side : right;
            add_quad(glow, b.start + 0.5f*(from + to)*z, 0.5f*(to - from)*z, (3*b.width + 0.25f*half)*side,
                     white(0, intensity*std::min(1.0f, 1.5f*p.rgba[3]*(1 - d/radius))));
        }
        if (!b.hits)
            continue;
        const float size = std::max(2.5f*b.width, 0.005f*norm(eye - b.end))*(0.6f + 0.8f*intensity);
        float scale;
        const Vector center = towards_eye(b.end, 4*size, scale);
        add_quad(vertices, center, scale*size*right, scale*size*up, white(0.7f, 1));
        add_quad(glow, center, 4*scale*size*right, 4*scale*size*up, white(0.1f, 0.3f + 0.7f*intensity));
    }
    use_half(vertices, 0, true);
    use_half(glow, 0, true);
    draw_quads(vertices);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE);
    draw_quads(glow);

    // The ghosts, after everything that is seen through them
    if (!ghosts.empty())
    {
        glDisable(GL_TEXTURE_2D);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_BACK);
        glFrontFace(GL_CCW);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(-1, -4);  // farther from the camera than what is at the same place
        const float ambient[4] = {0.65f, 0.65f, 0.65f, 1}, diffuse[4] = {0.65f, 0.65f, 0.65f, 1}, none[4] = {0, 0, 0, 1};
        const float towards_light[4] = {light[0], light[1], light[2], 0};
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
        for (int i = 0; i < 8; i++)
            glDisable(GL_LIGHT0 + i);
        glEnable(GL_LIGHT0);
        glMatrixMode(GL_MODELVIEW);
        glLightfv(GL_LIGHT0, GL_POSITION, towards_light);
        glLightfv(GL_LIGHT0, GL_DIFFUSE, diffuse);
        glLightfv(GL_LIGHT0, GL_AMBIENT, none);
        glLightfv(GL_LIGHT0, GL_SPECULAR, none);
        glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, none);
        glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, none);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        glEnable(GL_COLOR_MATERIAL);
        glEnable(GL_NORMALIZE);
        glEnable(GL_LIGHTING);
        for (const ParticleSnapshot::Ghost& ghost : ghosts)
            draw_ghost(ghost, con);
        glDisable(GL_LIGHTING);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDisable(GL_CULL_FACE);
        glEnable(GL_TEXTURE_2D);
        glMatrixMode(GL_TEXTURE);
    }

    // Letters in the plane of the image, at a point that is below them, in their middle
    auto draw_letters = [&](const std::vector<TextQuad>& quads, const Vector& position, const float& size, const std::array<float, 4>& rgba) {
        std::vector<Vertex> letters;
        for (const TextQuad& q : quads)
            for (const auto& [x, y, u, v] : {std::array{q.x0, q.y0, q.u0, q.v0}, std::array{q.x1, q.y0, q.u1, q.v0},
                                             std::array{q.x1, q.y1, q.u1, q.v1}, std::array{q.x0, q.y1, q.u0, q.v1}})
            {
                const Vector p = position + size*x*right + size*y*up;
                letters.push_back({{p[0], p[1], p[2]}, {u, v}, {0, 0, 0, byte(rgba[3])}});
            }
        // First the outlines, in black, so that that of a letter does not cover the previous one, and then the letters
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        draw_quads(letters);
        for (Vertex& v : letters)
            for (int k = 0; k < 3; k++)
                v.rgba[k] = byte(rgba[k]);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        draw_quads(letters);
    };

    // The texts, at the end, so that they can be read: from the farthest one
    if ((!texts.empty() || !measurements.empty()) && !text_texture_)
        text_texture_ = make_text_texture();
    if (!texts.empty())
    {
        std::sort(texts.begin(), texts.end(), [&forward](const ParticleSnapshot::Text& a, const ParticleSnapshot::Text& b) {
            return dot(forward, a.position) > dot(forward, b.position);
        });
        glBindTexture(GL_TEXTURE_2D, text_texture_);
    }
    for (const ParticleSnapshot::Text& text : texts)
    {
        const float distance = -dot(forward, eye - text.position);
        if (distance <= 0)
            continue;
        // Nearer to the camera, so that the floor or the body below it does not cut it
        float size = std::max(text.size, MIN_TEXT_SIZE*distance), scale;
        const Vector position = towards_eye(text.position, 2*size, scale);
        draw_letters(text_quads(text.text), position, scale*size, text.rgba);
    }

    // The measurements, over everything: a line with its ends, and its length beside it. Their widths are always the same on the screen
    if (!measurements.empty())
    {
        glDisable(GL_DEPTH_TEST);
        // In a small image, e.g., that of a camera, the lines are wider, so that they are not lost between two pixels
        GLint viewport[4];
        float projection[16];
        glGetIntegerv(GL_VIEWPORT, viewport);
        glGetFloatv(GL_PROJECTION_MATRIX, projection);
        const float pixel = projection[15] == 0 && viewport[3] > 0 ? 2/(projection[5]*viewport[3]) : 0;  // at 1 m. 0: orthographic
        const float wider = std::max(1.0f, 1.2f*pixel/(3.5f*BEAM_PIXEL));
        for (const ParticleSnapshot::Measurement& s : measurements)
        {
            const auto& [start, end] = s.points;
            // The line is drawn twice, since it fades to its sides: otherwise, it is faint if its middle is between two pixels
            const std::array<float, 4> half = {s.rgba[0], s.rgba[1], s.rgba[2], 1 - std::sqrt(1 - std::clamp(s.rgba[3], 0.0f, 1.0f))};
            const std::array<float, 4> black = {0, 0, 0, 0.7f*s.rgba[3]};
            std::vector<Vertex> shapes;
            const bool is_line = norm(end - start) > 1e-6f;
            // Their ends are the corners of a frame, smaller if they are together on the screen
            const float apart = std::hypot(dot(end - start, right), dot(end - start, up));
            for (const bool outline : {true, false})
            {
                for (int i = 0; i < (outline ? 1 : 2) && is_line; i++)
                    add_beam(shapes, start, end, eye, right, 0, wider*(outline ? 6.0f : 3.5f), false, outline ? black : half);
                for (const Vector& p : s.points)
                {
                    const float size = std::clamp(0.35f*apart, 0.005f*norm(eye - p), 0.014f*norm(eye - p));
                    for (const float x : {-size, size})
                        for (const float y : {-size, size})
                        {
                            const Vector corner = p + x*right + y*up;
                            for (const Vector& arm : {-0.55f*x*right, -0.55f*y*up})
                                add_beam(shapes, corner, corner + arm, eye, right, 0, outline ? 5.0f : 2.5f, false, outline ? black : s.rgba);
                        }
                }
            }
            use_half(shapes, 0, true);
            glBindTexture(GL_TEXTURE_2D, texture_);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            draw_quads(shapes);

            const Vector middle = 0.5f*(start + end);
            const float distance = -dot(forward, eye - middle);
            if (distance <= 0)
                continue;
            const float size = MEASUREMENT_TEXT_SIZE*distance;
            const std::vector<TextQuad> quads = text_quads(measurement_text(s.distance));
            float half_width = 0;
            for (const TextQuad& q : quads)
                half_width = std::max(half_width, q.x1);
            // Above the line, or on its right side if it is vertical. Above its ends if they are together: their direction changes all the time
            float x = -dot(end - start, up), y = dot(end - start, right);
            const float length = std::hypot(x, y);
            const bool together = length < 0.005f*distance;
            x = together ? 0 : x/length;
            y = together ? 1 : y/length;
            const float side = y < 0 || (y < 0.05f && x < 0) ? -1.0f : 1.0f;
            const float away = std::abs(x)*half_width + std::abs(y)*0.5f + 1.0f;
            const Vector position = middle + size*side*away*x*right + size*(side*away*y - 0.5f)*up;
            glBindTexture(GL_TEXTURE_2D, text_texture_);
            draw_letters(quads, position, size, s.rgba);
        }
    }

    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);
    glPopClientAttrib();
    glPopAttrib();
}

void ParticlePainter::free_textures()
{
    for (unsigned int* texture : {&texture_, &text_texture_, &air_texture_})
        if (*texture)
            glDeleteTextures(1, texture);
    forget_textures();
}

}  // namespace mujoco_stage

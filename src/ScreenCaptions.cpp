/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2027 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "ScreenCaptions.h"
#include "GLFW/glfw3.h"  // the OpenGL 1.1 functions
#include <algorithm>
#include <cmath>
#include <limits>

#ifndef GL_TEXTURE_CUBE_MAP  // of OpenGL 1.3: gl.h of Windows only has 1.1
#define GL_TEXTURE_CUBE_MAP 0x8513
#endif
#ifndef GL_CLAMP_TO_EDGE  // of OpenGL 1.2
#define GL_CLAMP_TO_EDGE 0x812F
#endif

namespace mujoco_stage
{

//--------------------------------------------------------------------------------------------------
// TargetPoints
//--------------------------------------------------------------------------------------------------

namespace
{

using Point = std::array<float, 3>;

// Unit vectors in all directions, at most 30 degrees from each other
const std::vector<Point>& directions()
{
    static const std::vector<Point> list = [] {
        std::vector<Point> d = {{0, 0, 1}, {0, 0, -1}};
        for (int ring = 1; ring < 6; ring++)
            for (int i = 0; i < 12; i++)
            {
                const double a = mjPI*ring/6, b = mjPI*i/6;
                d.push_back({static_cast<float>(std::sin(a)*std::cos(b)), static_cast<float>(std::sin(a)*std::sin(b)), static_cast<float>(std::cos(a))});
            }
        return d;
    }();
    return list;
}

}  // namespace

const std::vector<Point>& TargetPoints::_mesh(const mjModel* m, const int& mesh)
{
    const int count = m->mesh_vertnum[mesh];
    const float* vertices = m->mesh_vert + 3*m->mesh_vertadr[mesh];
    // Another model can have others in the same place of the memory
    std::vector<float> key = {static_cast<float>(count)};
    for (const int i : {0, count/3, count/2, count - 1})
        key.insert(key.end(), vertices + 3*i, vertices + 3*i + 3);
    Mesh& known = meshes_[mesh];
    if (known.vertices == vertices && known.key == key)
        return known.points;
    known.vertices = vertices;
    known.key = std::move(key);
    known.points.clear();
    // The farthest vertex in each direction
    for (const Point& d : directions())
    {
        int farthest = 0;
        float distance = std::numeric_limits<float>::lowest();
        for (int i = 0; i < count; i++)
            if (const float s = d[0]*vertices[3*i] + d[1]*vertices[3*i + 1] + d[2]*vertices[3*i + 2]; s > distance)
            {
                distance = s;
                farthest = i;
            }
        const Point point = {vertices[3*farthest], vertices[3*farthest + 1], vertices[3*farthest + 2]};
        if (std::find(known.points.begin(), known.points.end(), point) == known.points.end())
            known.points.push_back(point);
    }
    return known.points;
}

std::vector<Point> TargetPoints::find(const mjModel* m, const mjData* d, const int& body, const bool& with_children)
{
    std::vector<Point> points;
    if (body < 0 || body >= m->nbody)
        return points;
    for (int b = body; b < m->nbody; b++)
    {
        // MuJoCo numbers the bodies in tree order (a parent before its children)
        int root = b;
        while (with_children && root > body)
            root = m->body_parentid[root];
        if (root != body)
        {
            if (with_children)
                continue;
            break;
        }
        for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; g++)
        {
            const float alpha = m->geom_matid[g] >= 0 ? m->mat_rgba[4*m->geom_matid[g] + 3] : m->geom_rgba[4*g + 3];
            // Those that are seen by default: the other groups have, e.g., the shapes of the collisions
            if (m->geom_group[g] > 2 || alpha == 0)
                continue;
            auto add = [&](const double& x, const double& y, const double& z) {
                const mjtNum local[3] = {x, y, z};
                mjtNum p[3];
                mju_mulMatVec3(p, d->geom_xmat + 9*g, local);
                mju_addTo3(p, d->geom_xpos + 3*g);
                points.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
            };
            const mjtNum* size = m->geom_size + 3*g;
            const mjtNum* aabb = m->geom_aabb + 6*g;  // center and half sizes
            switch (m->geom_type[g])
            {
            case mjGEOM_PLANE:
                if (size[0] > 0 && size[1] > 0)  // otherwise, it has no end
                    for (const int x : {-1, 1})
                        for (const int y : {-1, 1})
                            add(x*size[0], y*size[1], 0);
                break;
            case mjGEOM_SPHERE:
            case mjGEOM_ELLIPSOID:
            case mjGEOM_CAPSULE:
                for (const Point& v : directions())
                {
                    const bool is_ellipsoid = m->geom_type[g] == mjGEOM_ELLIPSOID;
                    const mjtNum half = m->geom_type[g] == mjGEOM_CAPSULE ? (v[2] < 0 ? -size[1] : size[1]) : 0;
                    add(size[0]*v[0], size[is_ellipsoid ? 1 : 0]*v[1], size[is_ellipsoid ? 2 : 0]*v[2] + half);
                }
                break;
            case mjGEOM_CYLINDER:
                for (int i = 0; i < 16; i++)
                    for (const int z : {-1, 1})
                        add(size[0]*std::cos(mjPI*i/8), size[0]*std::sin(mjPI*i/8), z*size[1]);
                break;
            case mjGEOM_MESH:
                if (const int mesh = m->geom_dataid[g]; mesh >= 0 && m->mesh_vertnum[mesh] > 0)
                {
                    for (const Point& p : _mesh(m, mesh))
                        add(p[0], p[1], p[2]);
                    break;
                }
                [[fallthrough]];
            default:
                for (int corner = 0; corner < 8; corner++)
                    add(aabb[0] + (corner & 1 ? aabb[3] : -aabb[3]), aabb[1] + (corner & 2 ? aabb[4] : -aabb[4]),
                        aabb[2] + (corner & 4 ? aabb[5] : -aabb[5]));
            }
        }
    }
    return points;
}

//--------------------------------------------------------------------------------------------------
// CaptionPainter
//--------------------------------------------------------------------------------------------------

namespace
{

// In pixels of the view, from its bottom left corner
struct Pixel
{
    float x, y;
};
struct Rect
{
    float left, bottom, right, top;
};

struct CornerVertex
{
    float x, y;
    GLubyte rgba[4];
};

GLubyte to_byte(const float& value) { return static_cast<GLubyte>(255*std::clamp(value, 0.0f, 1.0f) + 0.5f); }

// A line with smooth sides
void add_line(std::vector<CornerVertex>& vertices, const Pixel& a, const Pixel& b, const float& width, const std::array<float, 4>& rgba)
{
    const float length = std::hypot(b.x - a.x, b.y - a.y);
    if (length < 1e-3f)
        return;
    const float nx = -(b.y - a.y)/length, ny = (b.x - a.x)/length;
    const float inner = std::max(0.5f*width - 0.5f, 0.0f), outer = 0.5f*width + 0.5f;
    const float sides[4] = {-outer, -inner, inner, outer};
    for (int i = 0; i < 3; i++)
        for (const auto& [end, side] : {std::pair(0, i), std::pair(1, i), std::pair(1, i + 1), std::pair(0, i + 1)})
        {
            const Pixel& p = end ? b : a;
            vertices.push_back({p.x + sides[side]*nx, p.y + sides[side]*ny,
                                {to_byte(rgba[0]), to_byte(rgba[1]), to_byte(rgba[2]), to_byte(side == 0 || side == 3 ? 0 : rgba[3])}});
        }
}

// A disc with a smooth side, as quads
void add_disc(std::vector<CornerVertex>& vertices, const Pixel& center, const float& radius, const std::array<float, 4>& rgba)
{
    constexpr int SIDES = 24;
    for (int i = 0; i < SIDES; i++)
    {
        const float a = 2*static_cast<float>(mjPI)*static_cast<float>(i)/SIDES, b = 2*static_cast<float>(mjPI)*static_cast<float>(i + 1)/SIDES;
        for (const auto& [from, to] : {std::pair(0.0f, std::max(radius - 0.5f, 0.0f)), std::pair(std::max(radius - 0.5f, 0.0f), radius + 0.5f)})
            for (const auto& [angle, r] : {std::pair(a, from), std::pair(a, to), std::pair(b, to), std::pair(b, from)})
                vertices.push_back({center.x + r*std::cos(angle), center.y + r*std::sin(angle),
                                    {to_byte(rgba[0]), to_byte(rgba[1]), to_byte(rgba[2]), to_byte(r > radius ? 0 : rgba[3])}});
    }
}

/**
 * @brief frame_on_screen finds the rectangle around some points.
 * @return false if none is in front of the camera.
 */
bool frame_on_screen(const mjvScene& scn, const mjrRect& view, const std::vector<Point>& points, Rect& rect)
{
    const mjvGLCamera camera = mjv_averageCamera(scn.camera, scn.camera + 1);
    const float* f = camera.forward;
    const float* u = camera.up;
    const float right[3] = {f[1]*u[2] - f[2]*u[1], f[2]*u[0] - f[0]*u[2], f[0]*u[1] - f[1]*u[0]};
    const float width = static_cast<float>(view.width), height = static_cast<float>(view.height);
    const float scale = height/(camera.frustum_top - camera.frustum_bottom);  // pixels for each meter of the near plane
    constexpr float BIG = std::numeric_limits<float>::max();
    rect = {BIG, BIG, -BIG, -BIG};
    for (const Point& p : points)
    {
        float depth = 0, x = 0, y = 0;
        for (int k = 0; k < 3; k++)
        {
            depth += (p[k] - camera.pos[k])*f[k];
            x += (p[k] - camera.pos[k])*right[k];
            y += (p[k] - camera.pos[k])*u[k];
        }
        if (depth <= camera.frustum_near)
            continue;
        const float shrink = camera.orthographic ? 1 : camera.frustum_near/depth;
        x = 0.5f*width + scale*(shrink*x - camera.frustum_center);
        y = scale*(shrink*y - camera.frustum_bottom);
        rect = {std::min(rect.left, x), std::min(rect.bottom, y), std::max(rect.right, x), std::max(rect.top, y)};
    }
    return rect.left <= rect.right;
}

}  // namespace

const CaptionPainter::Texture& CaptionPainter::_texture(const ScreenCaption& caption, const int& size)
{
    auto& [texture, font] = textures_[{caption.text, caption.font.get(), size}];
    texture.used = true;
    if (texture.id)
        return texture;
    font = caption.font;  // its address is not used again while the texture exists
    const TextBitmap bitmap = font->draw(caption.text, static_cast<float>(size));
    texture.width = bitmap.width;
    texture.height = bitmap.height;
    texture.margin = bitmap.margin;
    glGenTextures(1, &texture.id);
    glBindTexture(GL_TEXTURE_2D, texture.id);
    for (const GLenum filter : {GL_TEXTURE_MIN_FILTER, GL_TEXTURE_MAG_FILTER})
        glTexParameteri(GL_TEXTURE_2D, filter, GL_NEAREST);  // each pixel has its place
    for (const GLenum wrap : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T})
        glTexParameteri(GL_TEXTURE_2D, wrap, GL_CLAMP_TO_EDGE);
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_LUMINANCE_ALPHA, bitmap.width, bitmap.height, 0, GL_LUMINANCE_ALPHA, GL_UNSIGNED_BYTE, bitmap.pixels.data());
    glPopClientAttrib();
    return texture;
}

void CaptionPainter::draw(const mjvScene& scn, const mjrRect& view, const std::vector<ScreenCaption>& captions)
{
    for (auto& [key, item] : textures_)
        item.first.used = false;
    seen_.clear();
    // The views of the depth and of the segmentation replace the colors of the scene
    const bool is_seen = view.width > 0 && view.height > 0 && !scn.flags[mjRND_DEPTH] && !scn.flags[mjRND_SEGMENT];
    if (is_seen && !captions.empty())
    {
        glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_POLYGON_BIT | GL_LIGHTING_BIT | GL_TEXTURE_BIT
                     | GL_VIEWPORT_BIT);
        glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
        for (const GLenum flag : {GL_LIGHTING, GL_FOG, GL_CULL_FACE, GL_ALPHA_TEST, GL_DEPTH_TEST, GL_STENCIL_TEST, GL_TEXTURE_CUBE_MAP, GL_TEXTURE_2D,
                                  GL_TEXTURE_GEN_S, GL_TEXTURE_GEN_T, GL_TEXTURE_GEN_R, GL_TEXTURE_GEN_Q})
            glDisable(flag);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
        glShadeModel(GL_SMOOTH);
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);  // also in the wireframe view
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glDisableClientState(GL_NORMAL_ARRAY);
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_COLOR_ARRAY);
        glViewport(view.left, view.bottom, view.width, view.height);
        for (const GLenum matrix : {GL_TEXTURE, GL_PROJECTION, GL_MODELVIEW})
        {
            glMatrixMode(matrix);
            glPushMatrix();
            glLoadIdentity();
            if (matrix == GL_PROJECTION)
                glOrtho(0, view.width, 0, view.height, -1, 1);
        }

        const float width = static_cast<float>(view.width), height = static_cast<float>(view.height);
        for (const ScreenCaption& caption : captions)
        {
            if (caption.text.empty() && !caption.is_callout)
                continue;
            constexpr float MIN_SIZE = 11;  // pixels, so that it can be read
            float size = std::max(caption.size*height/1080, MIN_SIZE);
            const float border = 0.5f*size;  // from the sides of the view

            Rect frame{};
            if (caption.is_callout)
            {
                if (!frame_on_screen(scn, view, caption.target, frame))
                    continue;
                // Around it, and not too small
                const float middle_x = 0.5f*(frame.left + frame.right), middle_y = 0.5f*(frame.bottom + frame.top);
                const float half_x = std::max(0.5f*(frame.right - frame.left) + 0.3f*size, 0.6f*size);
                const float half_y = std::max(0.5f*(frame.top - frame.bottom) + 0.3f*size, 0.6f*size);
                frame = {middle_x - half_x, middle_y - half_y, middle_x + half_x, middle_y + half_y};
                // Out of the view: nothing to point at. If only a part is, or it is larger than the view, its frame stays inside
                if (frame.right < 0 || frame.left > width || frame.top < 0 || frame.bottom > height)
                    continue;
                const float inside = 0.25f*size;
                frame = {std::max(frame.left, inside), std::max(frame.bottom, inside), std::min(frame.right, width - inside), std::min(frame.top, height - inside)};
                if (frame.right <= frame.left || frame.top <= frame.bottom)
                    continue;
            }

            // The text never leaves the view: a long one is smaller
            float text_width = 0, text_height = 0;
            caption.font->measure(caption.text, size, text_width, text_height);
            if (const float fit = std::min((width - 2*border)/std::max(text_width, 1.0f), (height - 2*border)/std::max(text_height, 1.0f)); fit < 1)
                size *= std::max(fit, 0.0f);
            const int pixels = std::max(static_cast<int>(size + 0.01f), 4);
            caption.font->measure(caption.text, static_cast<float>(pixels), text_width, text_height);
            const float half_x = 0.5f*text_width, half_y = 0.5f*text_height;
            const float x = std::clamp(caption.position[0]*width, std::min(border + half_x, 0.5f*width), std::max(width - border - half_x, 0.5f*width));
            const float y = std::clamp((1 - caption.position[1])*height, std::min(border + half_y, 0.5f*height), std::max(height - border - half_y, 0.5f*height));
            if (!caption.text.empty())
                seen_.push_back({caption.name, caption.is_callout, (x - half_x)/width, 1 - (y + half_y)/height, (x + half_x)/width, 1 - (y - half_y)/height});

            if (caption.is_callout)
            {
                const float line = std::max(static_cast<float>(pixels)/14, 1.5f);
                std::vector<std::pair<Pixel, Pixel>> lines;
                // The corners of the frame
                const float arm = std::clamp(0.28f*std::min(frame.right - frame.left, frame.top - frame.bottom), 0.3f*size, 0.9f*size);
                for (const int sx : {-1, 1})
                    for (const int sy : {-1, 1})
                    {
                        const Pixel corner = {sx < 0 ? frame.left : frame.right, sy < 0 ? frame.bottom : frame.top};
                        lines.push_back({{corner.x + 0.5f*static_cast<float>(sx)*line, corner.y}, {corner.x - static_cast<float>(sx)*arm, corner.y}});
                        lines.push_back({{corner.x, corner.y - 0.5f*static_cast<float>(sy)*line}, {corner.x, corner.y - static_cast<float>(sy)*arm}});
                    }
                // A line along the text, on the side of the object, and another one from it to the frame
                const Pixel middle = {0.5f*(frame.left + frame.right), 0.5f*(frame.bottom + frame.top)};
                Pixel end{};
                bool has_line = false;
                if (!caption.text.empty())
                {
                    const float bar = middle.y < y ? y - half_y - 0.1f*size : y + half_y + 0.1f*size;
                    const Pixel start = {std::clamp(middle.x, x - half_x, x + half_x), bar};
                    lines.push_back({{x - half_x, bar}, {x + half_x, bar}});
                    const float dx = middle.x - start.x, dy = middle.y - start.y;
                    has_line = start.x < frame.left || start.x > frame.right || start.y < frame.bottom || start.y > frame.top;
                    if (has_line)
                    {
                        // Where it enters the frame
                        const float tx = dx == 0 ? 0 : 1 - 0.5f*(frame.right - frame.left)/std::abs(dx);
                        const float ty = dy == 0 ? 0 : 1 - 0.5f*(frame.top - frame.bottom)/std::abs(dy);
                        const float t = std::clamp(std::max(tx, ty), 0.0f, 1.0f);
                        end = {start.x + t*dx, start.y + t*dy};
                        lines.push_back({start, end});
                    }
                }
                std::vector<CornerVertex> vertices;
                const float outline = std::max(0.06f*static_cast<float>(pixels), 1.0f);
                for (const bool black : {true, false})
                {
                    const std::array<float, 4> rgba = black ? std::array<float, 4>{0, 0, 0, 0.45f*caption.rgba[3]} : caption.rgba;
                    for (const auto& [a, b] : lines)
                        add_line(vertices, a, b, line + (black ? 2*outline : 0), rgba);
                    if (has_line)
                        add_disc(vertices, end, 1.5f*line + (black ? outline : 0), rgba);
                }
                glDisable(GL_TEXTURE_2D);
                glVertexPointer(2, GL_FLOAT, sizeof(CornerVertex), &vertices[0].x);
                glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(CornerVertex), vertices[0].rgba);
                glDrawArrays(GL_QUADS, 0, static_cast<GLsizei>(vertices.size()));
            }

            if (!caption.text.empty())
            {
                const Texture& texture = _texture(caption, pixels);
                glEnable(GL_TEXTURE_2D);
                glBindTexture(GL_TEXTURE_2D, texture.id);
                const float left = std::round(x - half_x) - static_cast<float>(texture.margin);
                const float top = std::round(y + half_y) + static_cast<float>(texture.margin);
                const float right = left + static_cast<float>(texture.width), bottom = top - static_cast<float>(texture.height);
                glColor4f(caption.rgba[0], caption.rgba[1], caption.rgba[2], caption.rgba[3]);
                glBegin(GL_QUADS);
                for (const auto& [px, py, s, t] : {std::array{left, top, 0.0f, 0.0f}, std::array{right, top, 1.0f, 0.0f},
                                                   std::array{right, bottom, 1.0f, 1.0f}, std::array{left, bottom, 0.0f, 1.0f}})
                {
                    glTexCoord2f(s, t);
                    glVertex2f(px, py);
                }
                glEnd();
            }
        }

        for (const GLenum matrix : {GL_TEXTURE, GL_PROJECTION, GL_MODELVIEW})
        {
            glMatrixMode(matrix);
            glPopMatrix();
        }
        glPopClientAttrib();
        glPopAttrib();
    }
    std::erase_if(textures_, [](auto& item) {
        Texture& texture = item.second.first;
        if (!texture.used && texture.id)
            glDeleteTextures(1, &texture.id);
        return !texture.used;
    });
}

void CaptionPainter::free_textures()
{
    for (auto& [key, item] : textures_)
        if (item.first.id)
            glDeleteTextures(1, &item.first.id);
    textures_.clear();
}

}  // namespace mujoco_stage

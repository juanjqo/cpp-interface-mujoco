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
#include <optional>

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

const CaptionPainter::Texture& CaptionPainter::_texture(const std::shared_ptr<const ScreenFont>& text_font, const Words& words)
{
    auto& [texture, font] = textures_[{words.text, text_font.get(), words.size, words.centered, words.outlined}];
    texture.used = true;
    if (texture.id)
        return texture;
    font = text_font;  // its address is not used again while the texture exists
    const TextBitmap bitmap = font->draw(words.text, static_cast<float>(words.size), words.centered, words.outlined);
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

void CaptionPainter::_draw_words(const std::shared_ptr<const ScreenFont>& font, const Words& words, const float& text_left, const float& text_top,
                                 const std::array<float, 4>& rgba)
{
    const Texture& texture = _texture(font, words);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, texture.id);
    const float left = std::round(text_left) - static_cast<float>(texture.margin);
    const float top = std::round(text_top) + static_cast<float>(texture.margin);
    const float right = left + static_cast<float>(texture.width), bottom = top - static_cast<float>(texture.height);
    glColor4f(rgba[0], rgba[1], rgba[2], rgba[3]);
    glBegin(GL_QUADS);
    for (const auto& [px, py, s, t] : {std::array{left, top, 0.0f, 0.0f}, std::array{right, top, 1.0f, 0.0f},
                                       std::array{right, bottom, 1.0f, 1.0f}, std::array{left, bottom, 0.0f, 1.0f}})
    {
        glTexCoord2f(s, t);
        glVertex2f(px, py);
    }
    glEnd();
}

void CaptionPainter::_draw_card(const ScreenCaption& caption, const float& width, const float& height, const std::array<float, 4>& target)
{
    using STYLE = Simulator::CALLOUT_STYLE;
    using Color = std::array<float, 4>;
    const float alpha = caption.rgba[3];
    const Color white = {1, 1, 1, alpha}, gray = {0.86f, 0.9f, 0.95f, alpha}, card = {0.06f, 0.085f, 0.125f, 0.86f*alpha};
    const auto black = [](const Color& c) { return Color{0, 0, 0, 0.45f*c[3]}; };  // around something with that color
    // The first line is the title, and the others are smaller
    const std::size_t end_of_title = std::min(caption.text.find('\n'), caption.text.size());
    const std::string title = caption.text.substr(0, end_of_title), details = caption.text.substr(std::min(end_of_title + 1, caption.text.size()));
    constexpr float MIN_SIZE = 11;  // pixels, so that it can be read

    struct Layout
    {
        int title_size, details_size;
        float title_width = 0, title_height = 0, details_width = 0, details_height = 0;
        float bar;       // the thickness of what has the color: the bar, the line, or the label without details
        float pad_x, pad_y;
        float width, height;
    };
    const auto lay_out = [&](const float& size) {
        Layout l{};
        l.title_size = std::max(static_cast<int>(size + 0.01f), 4);
        l.details_size = std::min(std::max(static_cast<int>(0.6f*size + 0.01f), static_cast<int>(MIN_SIZE)), l.title_size);
        if (!title.empty())
            caption.font->measure(title, static_cast<float>(l.title_size), l.title_width, l.title_height);
        if (!details.empty())
            caption.font->measure(details, static_cast<float>(l.details_size), l.details_width, l.details_height);
        const bool is_line = caption.style == STYLE::UNDERLINE;
        l.bar = std::round(std::max((caption.style == STYLE::CARD ? 0.2f : 0.11f)*size, 2.0f));
        l.pad_x = std::round((is_line ? 0.08f : 0.38f)*size);
        l.pad_y = std::round((is_line ? 0.04f : 0.14f)*size);
        l.width = std::ceil(std::max(l.title_width, l.details_width)) + 2*l.pad_x + (caption.style == STYLE::CARD ? l.bar : 0);
        l.height = std::ceil(l.title_height) + 2*l.pad_y;
        if (caption.style == STYLE::CARD)
            l.height += std::ceil(l.details_height);
        else
            l.height += is_line || details.empty() ? l.bar + std::ceil(l.details_height) : std::ceil(l.details_height) + l.pad_y;
        return l;
    };
    float size = std::max(caption.size*height/1080, MIN_SIZE);
    const float border = 0.5f*size;  // from the sides of the view
    Layout l = lay_out(size);
    // A long one is smaller: all of it is in the view
    for (int i = 0; i < 4 && (l.width > width - 2*border || l.height > height - 2*border) && l.title_size > 4; i++)
        l = lay_out(size *= std::clamp(std::min((width - 2*border)/l.width, (height - 2*border)/l.height), 0.05f, 0.97f));
    const float x = std::clamp(caption.position[0]*width, std::min(border + 0.5f*l.width, 0.5f*width), std::max(width - border - 0.5f*l.width, 0.5f*width));
    const float y = std::clamp((1 - caption.position[1])*height, std::min(border + 0.5f*l.height, 0.5f*height), std::max(height - border - 0.5f*l.height, 0.5f*height));
    Rect box;
    box.left = std::round(x - 0.5f*l.width);
    box.bottom = std::round(y - 0.5f*l.height);
    box.right = box.left + l.width;
    box.top = box.bottom + l.height;

    // The ring, in the middle of what is seen of the object
    const Pixel center = {0.5f*(std::max(target[0], 0.0f) + std::min(target[2], width)), 0.5f*(std::max(target[1], 0.0f) + std::min(target[3], height))};
    const float line = std::max(0.06f*size, 1.5f), outline = std::max(0.05f*size, 1.0f), radius = std::max(0.27f*size, 5.0f);
    const Color& ink = caption.line_rgba;
    std::vector<std::pair<Pixel, Pixel>> lines;
    const float under_title = box.top - l.pad_y - std::ceil(l.title_height);  // where the color of UNDERLINE and LABEL starts
    if (!caption.text.empty() && (center.x < box.left || center.x > box.right || center.y < box.bottom || center.y > box.top))
    {
        Pixel start = {std::clamp(center.x, box.left, box.right), std::clamp(center.y, box.bottom, box.top)};
        if (caption.style == STYLE::UNDERLINE)
        {
            // From the end of the line, and around the text if the object is above it or below it
            const Pixel end = {center.x > 0.5f*(box.left + box.right) ? box.right : box.left, under_title - 0.5f*l.bar};
            if (center.x > box.left && center.x < box.right)
            {
                start = {end.x, start.y};
                lines.push_back({end, start});
            }
            else
                start = end;
        }
        const float length = std::hypot(center.x - start.x, center.y - start.y);
        if (length > radius)
            lines.push_back({start, {center.x + (start.x - center.x)*radius/length, center.y + (start.y - center.y)*radius/length}});
    }
    constexpr int SIDES = 32;
    for (int i = 0; i < SIDES; i++)
    {
        const auto at = [&](const int& k) {
            const float angle = 2*static_cast<float>(mjPI)*static_cast<float>(k)/SIDES;
            return Pixel{center.x + radius*std::cos(angle), center.y + radius*std::sin(angle)};
        };
        lines.push_back({at(i), at(i + 1)});
    }

    std::vector<CornerVertex> vertices;
    const auto add_rect = [&](const Rect& r, const Color& c) {
        for (const auto& [px, py] : {std::pair(r.left, r.top), std::pair(r.right, r.top), std::pair(r.right, r.bottom), std::pair(r.left, r.bottom)})
            vertices.push_back({px, py, {to_byte(c[0]), to_byte(c[1]), to_byte(c[2]), to_byte(c[3])}});
    };
    for (const bool is_outline : {true, false})
    {
        for (const auto& [a, b] : lines)
            add_line(vertices, a, b, line + (is_outline ? 2*outline : 0), is_outline ? black(ink) : ink);
        add_disc(vertices, center, 0.4f*radius + (is_outline ? outline : 0), is_outline ? black(ink) : ink);
    }
    const float text_left = box.left + l.pad_x;
    float title_left = text_left, details_top = under_title;
    Color details_color = caption.has_text_color ? caption.text_rgba : gray;
    if (!caption.text.empty())
    {
        if (caption.style == STYLE::CARD)
        {
            // The bar is on the side of the object
            const bool at_right = center.x > box.right;
            add_rect(box, card);
            add_rect(at_right ? Rect{box.right - l.bar, box.bottom, box.right, box.top} : Rect{box.left, box.bottom, box.left + l.bar, box.top}, caption.rgba);
            title_left += at_right ? 0 : l.bar;
        }
        else if (caption.style == STYLE::UNDERLINE)
        {
            add_rect({box.left - outline, under_title - l.bar - outline, box.right + outline, under_title + outline}, black(caption.rgba));
            add_rect({box.left, under_title - l.bar, box.right, under_title}, caption.rgba);
            details_top -= l.bar;
        }
        else
        {
            const float edge = details.empty() ? box.bottom + l.bar : under_title - std::floor(0.5f*l.pad_y);
            add_rect({box.left, edge, box.right, box.top}, card);
            add_rect({box.left, box.bottom, box.right, edge}, caption.rgba);
            // Black or white, what is read better on the color
            const auto linear = [&](const int& k) { return std::pow(caption.rgba[static_cast<std::size_t>(k)], 2.2f); };
            const bool is_light = 0.2126f*linear(0) + 0.7152f*linear(1) + 0.0722f*linear(2) > 0.3f;
            details_color = is_light ? Color{0.05f, 0.07f, 0.1f, alpha} : white;
            details_top = 0.5f*(edge + box.bottom) + 0.5f*std::ceil(l.details_height);
        }
    }
    glDisable(GL_TEXTURE_2D);
    glVertexPointer(2, GL_FLOAT, sizeof(CornerVertex), &vertices[0].x);
    glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(CornerVertex), vertices[0].rgba);
    glDrawArrays(GL_QUADS, 0, static_cast<GLsizei>(vertices.size()));
    if (caption.text.empty())
        return;
    const bool outlined = caption.style == STYLE::UNDERLINE;  // the others have a background
    if (!title.empty())
        _draw_words(caption.font, {title, l.title_size, false, outlined}, title_left, box.top - l.pad_y, caption.text_rgba);
    if (!details.empty())
        _draw_words(caption.font, {details, l.details_size, false, outlined}, title_left, details_top, details_color);
    seen_.push_back({caption.name, true, box.left/width, 1 - box.top/height, box.right/width, 1 - box.bottom/height});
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
                if (caption.style != Simulator::CALLOUT_STYLE::FRAME)
                {
                    if (frame.right >= 0 && frame.left <= width && frame.top >= 0 && frame.bottom <= height)
                        _draw_card(caption, width, height, {frame.left, frame.bottom, frame.right, frame.top});
                    continue;
                }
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
                std::optional<std::pair<Pixel, Pixel>> underline;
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
                    underline = {{x - half_x, bar}, {x + half_x, bar}};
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
                    const auto color = [&](const std::array<float, 4>& c) { return black ? std::array<float, 4>{0, 0, 0, 0.45f*c[3]} : c; };
                    const std::array<float, 4> rgba = color(caption.line_rgba);
                    for (const auto& [a, b] : lines)
                        add_line(vertices, a, b, line + (black ? 2*outline : 0), rgba);
                    if (underline)
                        add_line(vertices, underline->first, underline->second, line + (black ? 2*outline : 0), color(caption.rgba));
                    if (has_line)
                        add_disc(vertices, end, 1.5f*line + (black ? outline : 0), rgba);
                }
                glDisable(GL_TEXTURE_2D);
                glVertexPointer(2, GL_FLOAT, sizeof(CornerVertex), &vertices[0].x);
                glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(CornerVertex), vertices[0].rgba);
                glDrawArrays(GL_QUADS, 0, static_cast<GLsizei>(vertices.size()));
            }

            if (!caption.text.empty())
                _draw_words(caption.font, {caption.text, pixels}, x - half_x, y + half_y, caption.is_callout ? caption.text_rgba : caption.rgba);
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

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Ink.h"
#include <algorithm>
#include <cmath>
#include <utility>

namespace mujoco_stage
{

namespace
{
using Vector = InkDrawing::Vector;

constexpr float PI = 3.14159265f;
constexpr float JUMP = 0.1f;           // meters between two steps: the pen was moved to another place
constexpr float SAME_SIDE = 0.7f;      // the least cosine between the normals of two touches of a stroke: not around the edge of a box
constexpr float MAX_SLOPE = 0.5f;      // and the sine of the angle between the stroke and the surface: not from a step to the next one
constexpr float SAME_NORMAL = 0.99f;   // of a straight part
constexpr float LIFT = 5e-5f;          // meters over the surface
constexpr std::size_t MAX_STROKE = 256;  // marks: the triangles of the last stroke are made again while it grows

Vector operator+(const Vector& a, const Vector& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
Vector operator-(const Vector& a, const Vector& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vector operator*(const float& s, const Vector& a) { return {s*a[0], s*a[1], s*a[2]}; }
float dot(const Vector& a, const Vector& b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
float norm(const Vector& a) { return std::sqrt(dot(a, a)); }
Vector unit(const Vector& a)
{
    const float length = norm(a);
    return length > 0 ? (1/length)*a : a;
}
Vector cross(const Vector& a, const Vector& b)
{
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

/// The triangles of a stroke: a ribbon on the surface, with round ends and corners
class Ribbon
{
public:
    Ribbon(const InkDrawing::Stroke& stroke, const float& width) : marks_(stroke.marks), half_(0.5f*width)
    {
        for (int k = 0; k < 4; k++)
            rgba_[k] = static_cast<std::uint8_t>(255*stroke.rgba[k] + 0.5f);
        const std::size_t n = marks_.size();
        if (n == 1)
        {
            const Vector& z = marks_[0].normal;
            _fan(marks_[0], unit(cross(z, std::abs(z[2]) < 0.9f ? Vector{0, 0, 1} : Vector{1, 0, 0})), 0, 2*PI);
            return;
        }
        std::vector<Vector> along(n - 1);
        for (std::size_t i = 0; i + 1 < n; i++)
            along[i] = unit(marks_[i + 1].position - marks_[i].position);
        auto side = [&](const std::size_t& mark, const std::size_t& part) { return unit(cross(marks_[mark].normal, along[part])); };
        _fan(marks_[0], along[0], 0.5f*PI, 1.5f*PI);
        Vector start = half_*side(0, 0);
        for (std::size_t i = 0; i + 1 < n; i++)
        {
            Vector end = half_*side(i + 1, i), next = end;
            if (i + 2 < n)
            {
                next = half_*side(i + 1, i + 1);
                if (dot(along[i], along[i + 1]) > 0.5f)  // both parts end in the same line, so that they do not overlap
                {
                    const Vector middle = unit(end + next);
                    end = next = (half_*half_/std::max(dot(middle, end), 0.5f*half_))*middle;
                }
                else
                    _fan(marks_[i + 1], along[i], 0, 2*PI);
            }
            const Vector a = _at(marks_[i]), b = _at(marks_[i + 1]);
            for (const Vector& p : {a - start, b - end, b + end, a - start, b + end, a + start})
                _add(p);
            start = next;
        }
        _fan(marks_[n - 1], along[n - 2], -0.5f*PI, 0.5f*PI);
    }
    std::vector<InkVertex> vertices;

private:
    const std::vector<InkDrawing::Mark>& marks_;
    float half_;
    std::uint8_t rgba_[4];

    static Vector _at(const InkDrawing::Mark& mark) { return mark.position + LIFT*mark.normal; }
    void _add(const Vector& p) { vertices.push_back({{p[0], p[1], p[2]}, {rgba_[0], rgba_[1], rgba_[2], rgba_[3]}}); }
    void _fan(const InkDrawing::Mark& mark, const Vector& along, const float& from, const float& to)
    {
        const int parts = std::max(1, static_cast<int>(std::lround((to - from)/(PI/8))));
        const Vector center = _at(mark), y = unit(cross(mark.normal, along)), x = cross(y, mark.normal);
        auto at = [&](const int& i) {
            const float angle = from + (to - from)*static_cast<float>(i)/static_cast<float>(parts);
            return center + (half_*std::cos(angle))*x + (half_*std::sin(angle))*y;
        };
        for (int i = 0; i < parts; i++)
            for (const Vector& p : {center, at(i), at(i + 1)})
                _add(p);
    }
};
}  // namespace

void InkDrawing::touch(const InkTouch& touch, const char* body_name)
{
    const InkTouch before = last_;
    if (touch.body < 0)
    {
        if (before.body < 0)
            return;
        last_ = InkTouch();
    }
    else
    {
        const Vector step = touch.position - before.position;
        const float distance = norm(step);
        const bool goes_on = before.body == touch.body && before.rgba == touch.rgba && !strokes_.empty()
                             && dot(before.normal, touch.normal) > SAME_SIDE && distance < JUMP
                             && std::max(std::abs(dot(step, before.normal)), std::abs(dot(step, touch.normal))) <= MAX_SLOPE*distance;
        if (goes_on && distance < width_/8)
            return;
        last_ = touch;
        if (goes_on)
            _extend(touch);
        else
            _add_stroke(touch, body_name ? body_name : "");
    }
    if (followed_ && !restarted_)
        news_.push_back(touch);
}

void InkDrawing::_add_stroke(const InkTouch& touch, const std::string& body_name)
{
    strokes_.push_back({touch.body, body_name, touch.rgba, {{touch.position, touch.normal}}, nullptr});
    has_direction_ = false;
    marks_++;
    while (marks_ > MAX_MARKS)
    {
        marks_ -= strokes_.front().marks.size();
        strokes_.erase(strokes_.begin());
    }
}

void InkDrawing::_extend(const InkTouch& touch)
{
    if (strokes_.back().marks.size() >= MAX_STROKE)
    {
        const Stroke& full = strokes_.back();
        const Mark mark = full.marks.back();
        _add_stroke({full.body, mark.position, mark.normal, full.rgba}, std::string(full.body_name));
    }
    Stroke& stroke = strokes_.back();
    stroke.triangles.reset();
    std::vector<Mark>& marks = stroke.marks;
    if (marks.size() > 1)
    {
        // The last mark moves along a straight line, up to what the eye would not see
        const Mark& start = marks[marks.size() - 2];
        const Vector way = touch.position - start.position;
        const float along = dot(way, direction_);
        const bool is_straight = !has_direction_
                                 || (along > dot(marks.back().position - start.position, direction_)
                                     && norm(way - along*direction_) <= std::max(2e-5f, 0.03f*width_));
        if (is_straight && dot(start.normal, touch.normal) > SAME_NORMAL)
        {
            marks.back() = {touch.position, touch.normal};
            if (!has_direction_ && norm(way) > width_/4)
            {
                direction_ = unit(way);
                has_direction_ = true;
            }
            return;
        }
    }
    marks.push_back({touch.position, touch.normal});
    marks_++;
    const Vector way = marks.back().position - marks[marks.size() - 2].position;
    has_direction_ = norm(way) > width_/4;
    direction_ = unit(way);
}

void InkDrawing::clear()
{
    strokes_.clear();
    marks_ = 0;
    last_ = InkTouch();
    news_.clear();
    restarted_ = followed_;
}

void InkDrawing::update_bodies(const std::function<int(const std::string&)>& id_of)
{
    std::erase_if(strokes_, [&](Stroke& stroke) {
        if (stroke.body == 0)  // the world
            return false;
        stroke.body = stroke.body_name.empty() ? -1 : id_of(stroke.body_name);
        if (stroke.body < 0)
            marks_ -= stroke.marks.size();
        return stroke.body < 0;
    });
    last_ = InkTouch();
    news_.clear();
    restarted_ = followed_;
}

InkTriangles InkDrawing::triangles(const Stroke& stroke) const
{
    if (!stroke.triangles)
        stroke.triangles = std::make_shared<const std::vector<InkVertex>>(std::move(Ribbon(stroke, width_).vertices));
    return stroke.triangles;
}

void InkDrawing::follow(const bool& flag)
{
    followed_ = restarted_ = flag;
    news_.clear();
}

InkDrawing::News InkDrawing::take_news()
{
    News news;
    news.restarts = std::exchange(restarted_, false);
    if (news.restarts)
        for (const Stroke& stroke : strokes_)
        {
            news.touches.push_back(InkTouch());
            for (const Mark& mark : stroke.marks)
                news.touches.push_back({stroke.body, mark.position, mark.normal, stroke.rgba});
        }
    else
        news.touches.swap(news_);
    if (news.restarts && !is_touching())
        news.touches.push_back(InkTouch());
    if (news.restarts)
        _follow_last_part();  // as restore() does, so that both go on in the same way
    return news;
}

void InkDrawing::_follow_last_part()
{
    has_direction_ = !strokes_.empty() && strokes_.back().marks.size() > 1;
    if (has_direction_)
    {
        const std::vector<Mark>& marks = strokes_.back().marks;
        direction_ = unit(marks.back().position - marks[marks.size() - 2].position);
    }
}

void InkDrawing::cut_body(const std::string& name, const std::string& piece, const std::array<double, 3>& normal,
                          const double& distance, const std::array<double, 3>& position)
{
    std::vector<Stroke> strokes;
    marks_ = 0;
    for (Stroke& stroke : strokes_)
    {
        if (stroke.body_name != name)
        {
            marks_ += stroke.marks.size();
            strokes.push_back(std::move(stroke));
            continue;
        }
        auto height = [&](const Mark& mark) {
            return normal[0]*mark.position[0] + normal[1]*mark.position[1] + normal[2]*mark.position[2] - distance;
        };
        auto add = [&](const bool& front, Mark mark, const bool& is_new) {
            if (is_new)
                strokes.push_back({stroke.body, front ? piece : name, stroke.rgba, {}, nullptr});
            for (int k = 0; front && k < 3; k++)
                mark.position[k] -= static_cast<float>(position[k]);
            strokes.back().marks.push_back(mark);
            marks_++;
        };
        for (std::size_t i = 0; i < stroke.marks.size(); i++)
        {
            const Mark& mark = stroke.marks[i];
            const double d = height(mark);
            const double before = i > 0 ? height(stroke.marks[i - 1]) : d;
            const bool crosses = (d >= 0) != (before >= 0);
            if (crosses)
            {
                // Both parts have the point of the plane
                const float t = static_cast<float>(before/(before - d));
                Mark middle = mark;
                for (int k = 0; k < 3; k++)
                    middle.position[k] = stroke.marks[i - 1].position[k] + t*(mark.position[k] - stroke.marks[i - 1].position[k]);
                add(before >= 0, middle, false);
                add(d >= 0, middle, true);
            }
            add(d >= 0, mark, i == 0);
        }
    }
    strokes_ = std::move(strokes);
}

void InkDrawing::restore(const std::vector<InkTouch>& marks, const std::function<const char*(const int&)>& name_of_body)
{
    clear();
    for (const InkTouch& mark : marks)
    {
        if (mark.body >= 0 && last_.body < 0)
        {
            const char* name = name_of_body(mark.body);
            _add_stroke(mark, name ? name : "");
        }
        else if (mark.body >= 0)
        {
            strokes_.back().marks.push_back({mark.position, mark.normal});
            marks_++;
        }
        last_ = mark;
    }
    _follow_last_part();
}

}  // namespace mujoco_stage

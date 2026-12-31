/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): what the pens draw on the surfaces of the objects (add_pen()).

#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace mujoco_stage
{

/// Where a pen touches a body, in its frame, or that it touches nothing (body: -1). It is written like this in the recordings
struct InkTouch
{
    using Vector = std::array<float, 3>;
    std::int32_t body = -1;
    Vector position{}, normal{};
    std::array<float, 4> rgba{};
};

struct InkVertex
{
    float position[3];
    std::uint8_t rgba[4];
};
using InkTriangles = std::shared_ptr<const std::vector<InkVertex>>;  // counterclockwise, from outside of the body

/**
 * @brief InkDrawing is what a pen drew: strokes, each one on a body, which carries it. The straight parts of a stroke only need their ends.
 *
 * It only depends on what touch() was given, so a recording has just that.
 */
class InkDrawing
{
public:
    using Vector = InkTouch::Vector;
    static constexpr std::size_t MAX_MARKS = 200000;  // then, the oldest strokes vanish

    struct Mark { Vector position, normal; };
    struct Stroke
    {
        int body;
        std::string body_name;  // the ids can change when the scene is edited
        std::array<float, 4> rgba;
        std::vector<Mark> marks;  // the last one can still move
        mutable InkTriangles triangles;  // null if they are not those of the marks
    };

    explicit InkDrawing(const float& width) : width_(width) {}

    /// The pen touches a body, or nothing. It starts another stroke if the previous touch was not next to this one, on the same side
    void touch(const InkTouch& touch, const char* body_name);
    void clear();
    /// Gives each body its id from the name that it had (-1: it was removed, with its strokes)
    void update_bodies(const std::function<int(const std::string&)>& id_of);
    /// A plane cut a body: what is in front of it, where the normal points, is now on another one, which is at that position of the first
    /// one, with the same axes. update_bodies() gives it its id.
    void cut_body(const std::string& name, const std::string& piece, const std::array<double, 3>& normal, const double& distance,
                  const std::array<double, 3>& position);

    bool is_touching() const { return last_.body >= 0; }
    const std::vector<Stroke>& strokes() const { return strokes_; }
    InkTriangles triangles(const Stroke& stroke) const;

    // For a recording: what changed since the last call. If it restarts, they are the marks of all the strokes, for restore()
    struct News { bool restarts = false; std::vector<InkTouch> touches; };
    void follow(const bool& flag);  // from the start
    News take_news();
    void restore(const std::vector<InkTouch>& marks, const std::function<const char*(const int&)>& name_of_body);

private:
    float width_;
    std::vector<Stroke> strokes_;
    std::size_t marks_ = 0;
    InkTouch last_;
    bool has_direction_ = false;  // the last part of the stroke is long enough to know if it goes on in a straight line
    Vector direction_{};
    bool followed_ = false, restarted_ = false;
    std::vector<InkTouch> news_;

    void _add_stroke(const InkTouch& touch, const std::string& body_name);
    void _extend(const InkTouch& touch);
    void _follow_last_part();
};

}  // namespace mujoco_stage

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2027 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): what is drawn on the screen, over the 3D view: the texts (add_screen_text()) and the callouts (add_callout()).

#pragma once
#include <array>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <vector>
#include "ScreenFont.h"
#include "mujoco_stage/Simulator.h"
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/**
 * @brief ScreenCaption is a text on the screen. That of a callout has also what it points at.
 */
struct ScreenCaption
{
    std::string name;
    std::string text;
    std::array<float, 2> position;  // of its middle, from the top left corner of the view (0, 0) to the bottom right one (1, 1)
    float size;                     // of the font, in pixels of a view with a height of 1080
    std::array<float, 4> rgba;
    std::shared_ptr<const ScreenFont> font;
    bool is_callout = false;
    Simulator::CALLOUT_STYLE style = Simulator::CALLOUT_STYLE::FRAME;
    std::array<float, 4> line_rgba{};  // of the line of a callout, and of what is around its object
    std::array<float, 4> text_rgba{};  // of a callout
    bool has_text_color = false;       // it was chosen, so all the text has it. Otherwise, a style can use others for the small one
    int body = -1;  // that it points at, or that has the site. -1: none
    std::vector<std::array<float, 3>> target;  // points around it, in the world
};

/**
 * @brief TargetPoints finds points around what is seen of a body, to put it in a frame on the screen. It remembers those of the meshes, whose
 *        vertices are only read once.
 */
class TargetPoints
{
public:
    /// With what hangs from the body or not. None if nothing is seen of it
    std::vector<std::array<float, 3>> find(const mjModel* m, const mjData* d, const int& body, const bool& with_children);

private:
    struct Mesh
    {
        const float* vertices = nullptr;
        std::vector<float> key;
        std::vector<std::array<float, 3>> points;  // in its frame
    };
    std::map<int, Mesh> meshes_;
    const std::vector<std::array<float, 3>>& _mesh(const mjModel* m, const int& mesh);
};

/**
 * @brief CaptionPainter draws them on the view that was just drawn, with OpenGL.
 */
class CaptionPainter
{
public:
    void draw(const mjvScene& scn, const mjrRect& view, const std::vector<ScreenCaption>& captions);
    void free_textures();  // the context must be current

    // Where a text was drawn the last time, as ScreenCaption::position
    struct Seen
    {
        std::string name;
        bool is_callout;
        float left, top, right, bottom;
    };
    const std::vector<Seen>& seen() const { return seen_; }

private:
    struct Texture
    {
        unsigned int id = 0;
        int width = 0, height = 0, margin = 0;
        bool used = false;  // in this frame
    };
    struct Words
    {
        std::string text;
        int size;  // of the font, in pixels
        bool centered = true, outlined = true;
    };
    using Key = std::tuple<std::string, const ScreenFont*, int, bool, bool>;  // the values of Words, and the font
    std::map<Key, std::pair<Texture, std::shared_ptr<const ScreenFont>>> textures_;
    std::vector<Seen> seen_;
    const Texture& _texture(const std::shared_ptr<const ScreenFont>& font, const Words& words);
    /// left and top are those of the text, in pixels of the view
    void _draw_words(const std::shared_ptr<const ScreenFont>& font, const Words& words, const float& left, const float& top,
                     const std::array<float, 4>& rgba);
    /// Those of all the styles but FRAME. The caption points at the middle of a rectangle: its left, its bottom, its right and its top
    void _draw_card(const ScreenCaption& caption, const float& width, const float& height, const std::array<float, 4>& target);
};

}  // namespace mujoco_stage

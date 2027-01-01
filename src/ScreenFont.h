/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2027 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the fonts of the texts on the screen (add_screen_text(), add_callout()), which are drawn at their exact
// size, so that they are sharp. They do not need the GUI.

#pragma once
#include "mujoco_stage/Simulator.h"
#include <memory>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief TextBitmap is a text in white, with a black outline if it has one: the gray and the opacity of each pixel, in rows from top to bottom.
 */
struct TextBitmap
{
    int width = 0, height = 0;  // with the margin
    int margin = 0;             // around the letters, where the outline is
    std::vector<unsigned char> pixels;
};

/**
 * @brief ScreenFont is a TrueType font. It does not change, so it can be used in any thread.
 */
class ScreenFont
{
public:
    /**
     * @brief load reads a file. The default font, if its name is empty.
     * @throws std::runtime_error if it cannot be read, or it is not a font.
     */
    static std::shared_ptr<const ScreenFont> load(const std::string& file);
    static std::shared_ptr<const ScreenFont> get(const Simulator::FONT& type);  // one of the library. Not CUSTOM
    // In a recording: the file of one that is not of the library, or the name of its type. It throws as load()
    static std::shared_ptr<const ScreenFont> from_id(const std::string& id);
    std::string id() const;

    ~ScreenFont();
    const Simulator::FONT& type() const { return type_; }
    const std::string& file() const { return file_; }  // empty: it is of the library

    const std::vector<unsigned char>& bytes() const;  // of its file

    /// The width and the height of a text (UTF-8) with its lines, in pixels, without the margin. The size is that of the font
    void measure(const std::string& text, const float& size, float& width, float& height) const;
    /// Its lines are centered, or start at the left. A letter that the font does not have is that of Roboto, or a "?"
    TextBitmap draw(const std::string& text, const float& size, const bool& centered = true, const bool& outlined = true) const;

private:
    ScreenFont();
    struct Data;
    struct Line;
    std::vector<Line> _lines(const std::string& text, const float& size) const;
    std::unique_ptr<Data> data_;
    Simulator::FONT type_ = Simulator::FONT::CUSTOM;
    std::string file_;
};

}  // namespace mujoco_stage

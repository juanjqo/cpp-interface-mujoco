/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <mujoco_stage/PluginSetting.h>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief A drawing of a plugin for the Plugins panel (see Plugin::show_drawing()): lines, circles, rectangles and texts, each one over the
 *        previous ones
 *
 * Its size is in any unit, e.g., 100 x 60: the panel scales it to its width. x goes to the right, and y goes down, from the top-left corner.
 * The panel chooses the thickness of the lines and the tone of the colors.
 *
 * @code
 * PluginDrawing drawing(100, 60);
 * drawing.add_circle(50, 30, 20, PluginDrawing::COLOR::ACCENT, true);
 * drawing.add_text(50, 30, "A", 12);
 * @endcode
 *
 * Its methods throw std::invalid_argument if a number is not finite, or a size is negative.
 */
class PluginDrawing
{
public:
    /// Those of the window
    enum class COLOR
    {
        TEXT,
        DIM,
        ACCENT,
        RED,
        GREEN,
        BLUE,
        YELLOW
    };
    enum class SHAPE
    {
        LINE,
        CIRCLE,
        RECTANGLE,
        TEXT
    };
    struct Shape
    {
        SHAPE type = SHAPE::LINE;
        COLOR color = COLOR::TEXT;
        bool filled = false;
        double x = 0, y = 0;           ///< of an end, the center or the top-left corner
        double width = 0, height = 0;  ///< of a rectangle, or from an end of a line to the other
        double size = 0;               ///< the radius, that of the corners of a rectangle, or the height of the text
        std::string text = {};
    };

    PluginDrawing(const double& width = 1, const double& height = 1);
    void add_line(const double& x1, const double& y1, const double& x2, const double& y2, const COLOR& color = COLOR::TEXT);
    void add_circle(const double& x, const double& y, const double& radius, const COLOR& color = COLOR::TEXT, const bool& filled = false);
    /// From its top-left corner (x, y). rounding is the radius of its corners
    void add_rectangle(const double& x, const double& y, const double& width, const double& height, const COLOR& color = COLOR::TEXT,
                       const bool& filled = false, const double& rounding = 0);
    /// Centered at (x, y), with that height
    void add_text(const double& x, const double& y, const std::string& text, const double& height, const COLOR& color = COLOR::TEXT);

    double get_width() const { return width_; }
    double get_height() const { return height_; }
    const std::vector<Shape>& get_shapes() const { return shapes_; }

private:
    double width_, height_;
    std::vector<Shape> shapes_;
    void _add(Shape shape);
};

/**
 * @brief What a plugin has in the Plugins panel, besides its settings: a button, a value that it shows, or a drawing (see
 *        Plugin::add_button(), Plugin::show_value() and Plugin::show_drawing())
 */
struct PluginItem
{
    enum class TYPE
    {
        BUTTON,
        VALUE,
        DRAWING
    };
    TYPE type = TYPE::BUTTON;
    std::string name;
    std::string description;  ///< for the user
    PluginValue value;        ///< of a VALUE
    PluginDrawing drawing;    ///< of a DRAWING
};

}

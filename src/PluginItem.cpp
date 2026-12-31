/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "mujoco_stage/PluginItem.h"
#include <cmath>
#include <stdexcept>
#include <utility>

namespace mujoco_stage
{

PluginDrawing::PluginDrawing(const double& width, const double& height) : width_(width), height_(height)
{
    if (!std::isfinite(width) || !std::isfinite(height) || width <= 0 || height <= 0)
        throw std::invalid_argument("Bad call in PluginDrawing::PluginDrawing. The size must be positive.");
}

void PluginDrawing::add_line(const double& x1, const double& y1, const double& x2, const double& y2, const COLOR& color)
{
    _add({SHAPE::LINE, color, false, x1, y1, x2 - x1, y2 - y1, 0, {}});
}

void PluginDrawing::add_circle(const double& x, const double& y, const double& radius, const COLOR& color, const bool& filled)
{
    _add({SHAPE::CIRCLE, color, filled, x, y, 0, 0, radius, {}});
}

void PluginDrawing::add_rectangle(const double& x, const double& y, const double& width, const double& height, const COLOR& color,
                                  const bool& filled, const double& rounding)
{
    if (width < 0 || height < 0)
        throw std::invalid_argument("Bad call in PluginDrawing::add_rectangle. The size cannot be negative.");
    _add({SHAPE::RECTANGLE, color, filled, x, y, width, height, rounding, {}});
}

void PluginDrawing::add_text(const double& x, const double& y, const std::string& text, const double& height, const COLOR& color)
{
    _add({SHAPE::TEXT, color, true, x, y, 0, 0, height, text});
}

void PluginDrawing::_add(Shape shape)
{
    for (const double& number : {shape.x, shape.y, shape.width, shape.height, shape.size})
        if (!std::isfinite(number))
            throw std::invalid_argument("Bad call in PluginDrawing. A number is not finite.");
    if (shape.size < 0)
        throw std::invalid_argument("Bad call in PluginDrawing. A size cannot be negative.");
    shapes_.push_back(std::move(shape));
}

}  // namespace mujoco_stage

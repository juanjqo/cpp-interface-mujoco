/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the letters of the texts of the 3D view (add_text()), which do not need the GUI.

#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace mujoco_stage
{

/// The Unicode codes of a text. What is not UTF-8 is a "?"
std::vector<std::uint32_t> decode_text(const std::string& text);

/**
 * @brief TextQuad is a letter of a text: a rectangle, and its part of the image of the letters. The height of a capital letter
 *        is 1. The origin is below the text, in the middle, with x to the right and y up.
 */
struct TextQuad
{
    float x0, y0, x1, y1;
    float u0, v0, u1, v1;  // v0 is that of y0
};

/**
 * @brief text_quads places the letters of a text (UTF-8), with its lines centered. A letter that the font does not have is a "?".
 */
std::vector<TextQuad> text_quads(const std::string& text);

/**
 * @brief TextImage has the letters in white, with a black outline: the gray and the opacity of each pixel, in rows from top to
 *        bottom.
 */
struct TextImage
{
    int size = 0;  // it is a square
    std::vector<unsigned char> pixels;
};
TextImage text_image();

}  // namespace mujoco_stage

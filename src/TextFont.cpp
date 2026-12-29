/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "TextFont.h"
#include "lodepng.h"
#include <algorithm>
#include <cstdint>
#include <map>
#include <stdexcept>

// Embedded by CMakeLists.txt (see tools/text_font/text_font.py, which describes it)
extern const unsigned char mujoco_stage_text_font[];
extern const unsigned int mujoco_stage_text_font_size;

namespace mujoco_stage
{

namespace
{

constexpr float IMAGE_SIZE = 1024;
constexpr std::size_t HEADER_BYTES = 12, LETTER_BYTES = 20;

std::uint32_t read(const std::size_t& position, const int& bytes)
{
    std::uint32_t value = 0;
    for (int i = 0; i < bytes; i++)
        value |= static_cast<std::uint32_t>(mujoco_stage_text_font[position + i]) << 8*i;
    return value;
}

struct Letter
{
    float x, y, width, height;  // in the image
    float left, top;            // from the pen, downwards
    float advance;
};

struct Font
{
    float capital, line;  // heights, in pixels
    std::map<std::uint32_t, Letter> letters;
};

const Font& font()
{
    static const Font font = [] {
        Font f;
        f.capital = static_cast<float>(read(0, 4));
        f.line = static_cast<float>(read(4, 4));
        for (std::size_t i = 0, p = HEADER_BYTES; i < read(8, 4); i++, p += LETTER_BYTES)
        {
            auto number = [&p](const int& k) { return static_cast<float>(read(p + 4 + 2*k, 2)); };
            auto signed_number = [&p](const int& k) { return static_cast<float>(static_cast<std::int16_t>(read(p + 4 + 2*k, 2))); };
            f.letters[read(p, 4)] = {number(0), number(1), number(2), number(3), signed_number(4), signed_number(5), number(6)/64};
        }
        return f;
    }();
    return font;
}

// The Unicode codes of a text. What is not UTF-8 is a "?"
std::vector<std::uint32_t> decode(const std::string& text)
{
    std::vector<std::uint32_t> codes;
    for (std::size_t i = 0; i < text.size();)
    {
        const auto first = static_cast<unsigned char>(text[i++]);
        const int more = first < 0x80 ? 0 : first >= 0xc2 && first < 0xe0 ? 1 : first >= 0xe0 && first < 0xf0 ? 2
                         : first >= 0xf0 && first < 0xf5 ? 3 : -1;
        std::uint32_t code = more == 0 ? first : first & (0x3f >> std::max(more, 0));
        bool valid = more >= 0;
        for (int k = 0; k < more && valid; k++)
        {
            valid = i < text.size() && (static_cast<unsigned char>(text[i]) & 0xc0) == 0x80;
            if (valid)
                code = code << 6 | (static_cast<unsigned char>(text[i++]) & 0x3f);
        }
        codes.push_back(valid ? code : '?');
    }
    return codes;
}

}  // namespace

std::vector<TextQuad> text_quads(const std::string& text)
{
    const Font& f = font();
    std::vector<TextQuad> quads;
    std::size_t line_start = 0;
    float pen = 0, baseline = 0;  // in pixels, with y up
    auto end_line = [&] {
        for (std::size_t i = line_start; i < quads.size(); i++)
        {
            quads[i].x0 -= 0.5f*pen;
            quads[i].x1 -= 0.5f*pen;
        }
        line_start = quads.size();
        pen = 0;
    };
    for (const std::uint32_t& code : decode(text))
    {
        if (code == '\n')
        {
            end_line();
            baseline -= f.line;
            continue;
        }
        auto it = f.letters.find(code == '\t' ? ' ' : code);
        if (it == f.letters.end())
        {
            if (code < ' ')
                continue;
            it = f.letters.find('?');
        }
        const Letter& l = it->second;
        if (l.width > 0)
            quads.push_back({pen + l.left, baseline - l.top - l.height, pen + l.left + l.width, baseline - l.top,
                             l.x/IMAGE_SIZE, (l.y + l.height)/IMAGE_SIZE, (l.x + l.width)/IMAGE_SIZE, l.y/IMAGE_SIZE});
        pen += l.advance;
    }
    end_line();
    for (TextQuad& q : quads)
    {
        // The last line is on the origin
        q.y0 -= baseline;
        q.y1 -= baseline;
        for (float* v : {&q.x0, &q.y0, &q.x1, &q.y1})
            *v /= f.capital;
    }
    return quads;
}

TextImage text_image()
{
    const std::size_t start = HEADER_BYTES + LETTER_BYTES*read(8, 4);
    TextImage image;
    unsigned int width = 0, height = 0;
    const unsigned int error = lodepng::decode(image.pixels, width, height, mujoco_stage_text_font + start,
                                               mujoco_stage_text_font_size - start, LCT_GREY_ALPHA, 8);
    if (error || width != height || width != IMAGE_SIZE)
        throw std::runtime_error("The letters of the texts are damaged.");
    image.size = static_cast<int>(width);
    return image;
}

}  // namespace mujoco_stage

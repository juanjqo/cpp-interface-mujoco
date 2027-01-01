/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2027 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "ScreenFont.h"
#include "TextFont.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>

// The one of Dear ImGui, which has its own copy of these functions: these are only of this file
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#define STBTT_STATIC
#define STB_TRUETYPE_IMPLEMENTATION
#include "imstb_truetype.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

// Embedded by CMakeLists.txt
extern const unsigned char mujoco_stage_gui_font[];
extern const unsigned int mujoco_stage_gui_font_size;
extern const unsigned char mujoco_stage_font_condensed[];
extern const unsigned int mujoco_stage_font_condensed_size;
extern const unsigned char mujoco_stage_font_serif[];
extern const unsigned int mujoco_stage_font_serif_size;
extern const unsigned char mujoco_stage_font_mono[];
extern const unsigned int mujoco_stage_font_mono_size;
extern const unsigned char mujoco_stage_font_handwritten[];
extern const unsigned int mujoco_stage_font_handwritten_size;

namespace mujoco_stage
{

struct ScreenFont::Data
{
    std::vector<unsigned char> bytes;  // the font reads them
    stbtt_fontinfo info{};
    float ascent = 0, descent = 0, line = 0;  // in the units of the font, with y up

    bool init()
    {
        const int start = bytes.size() < 12 ? -1 : stbtt_GetFontOffsetForIndex(bytes.data(), 0);
        if (start < 0 || !stbtt_InitFont(&info, bytes.data(), start))
            return false;
        int a, d, gap;
        stbtt_GetFontVMetrics(&info, &a, &d, &gap);
        ascent = static_cast<float>(a);
        descent = static_cast<float>(d);
        line = static_cast<float>(a - d + gap);
        return ascent > descent && scale(1) > 0;
    }
    float scale(const float& size) const { return stbtt_ScaleForMappingEmToPixels(&info, size); }
};

struct ScreenFont::Line
{
    struct Letter
    {
        const Data* font;  // this one, or that which has the letters that are not in it
        int glyph;
        float x;  // in pixels, from the start of the line
    };
    std::vector<Letter> letters;
    float width = 0;
};

ScreenFont::ScreenFont() : data_(std::make_unique<Data>()) {}
ScreenFont::~ScreenFont() = default;

namespace
{
struct LibraryFont
{
    Simulator::FONT type;
    const char* id;  // in the recordings: do not change them. An older version does not find a file with this name, and uses the default
    const unsigned char* bytes;
    const unsigned int* size;
};
const LibraryFont LIBRARY_FONTS[] = {
    {Simulator::FONT::SANS, "", mujoco_stage_gui_font, &mujoco_stage_gui_font_size},
    {Simulator::FONT::CONDENSED, ":condensed", mujoco_stage_font_condensed, &mujoco_stage_font_condensed_size},
    {Simulator::FONT::SERIF, ":serif", mujoco_stage_font_serif, &mujoco_stage_font_serif_size},
    {Simulator::FONT::MONO, ":mono", mujoco_stage_font_mono, &mujoco_stage_font_mono_size},
    {Simulator::FONT::HANDWRITTEN, ":handwritten", mujoco_stage_font_handwritten, &mujoco_stage_font_handwritten_size},
};
}  // namespace

std::shared_ptr<const ScreenFont> ScreenFont::get(const Simulator::FONT& type)
{
    static const std::map<Simulator::FONT, std::shared_ptr<const ScreenFont>> fonts = [] {
        std::map<Simulator::FONT, std::shared_ptr<const ScreenFont>> list;
        for (const LibraryFont& font : LIBRARY_FONTS)
        {
            std::shared_ptr<ScreenFont> f(new ScreenFont());
            f->type_ = font.type;
            f->data_->bytes.assign(font.bytes, font.bytes + *font.size);
            if (!f->data_->init())
                throw std::runtime_error("A font of the texts is damaged.");
            list[font.type] = f;
        }
        return list;
    }();
    const auto it = fonts.find(type);
    if (it == fonts.end())
        throw std::invalid_argument("The font is not one of the library.");
    return it->second;
}

std::shared_ptr<const ScreenFont> ScreenFont::from_id(const std::string& id)
{
    for (const LibraryFont& font : LIBRARY_FONTS)
        if (id == font.id)
            return get(font.type);
    return load(id);
}

const std::vector<unsigned char>& ScreenFont::bytes() const
{
    return data_->bytes;
}

std::string ScreenFont::id() const
{
    for (const LibraryFont& font : LIBRARY_FONTS)
        if (type_ == font.type)
            return font.id;
    return file_;
}

std::shared_ptr<const ScreenFont> ScreenFont::load(const std::string& file)
{
    if (file.empty())
        return get(Simulator::FONT::SANS);
    const std::filesystem::path path = file;
    std::error_code error;
    if (!std::filesystem::is_regular_file(path, error))
        throw std::runtime_error("The font \"" + file + "\" does not exist.");
    std::shared_ptr<ScreenFont> font(new ScreenFont());
    font->file_ = file;
    std::ifstream stream(path, std::ios::binary);
    font->data_->bytes.assign(std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>());
    if (!font->data_->init())
        throw std::runtime_error("The file \"" + file + "\" is not a TrueType or OpenType font.");
    return font;
}

std::vector<ScreenFont::Line> ScreenFont::_lines(const std::string& text, const float& size) const
{
    std::vector<Line> lines(1);
    Line::Letter previous{nullptr, 0, 0};
    for (const std::uint32_t& code : decode_text(text))
    {
        if (code == '\n')
        {
            lines.emplace_back();
            previous.font = nullptr;
            continue;
        }
        if (code < ' ' && code != '\t')
            continue;
        const Data* font = data_.get();
        int glyph = stbtt_FindGlyphIndex(&font->info, static_cast<int>(code == '\t' ? ' ' : code));
        if (glyph == 0)
        {
            // Roboto has, e.g., the Greek letters
            const Data* other = get(Simulator::FONT::SANS)->data_.get();
            if (const int found = stbtt_FindGlyphIndex(&other->info, static_cast<int>(code)))
            {
                font = other;
                glyph = found;
            }
            else
                glyph = stbtt_FindGlyphIndex(&font->info, '?');
        }
        const float scale = font->scale(size);
        Line& line = lines.back();
        if (previous.font == font)
            line.width += scale*static_cast<float>(stbtt_GetGlyphKernAdvance(&font->info, previous.glyph, glyph));
        int advance, bearing;
        stbtt_GetGlyphHMetrics(&font->info, glyph, &advance, &bearing);
        line.letters.push_back({font, glyph, line.width});
        line.width += scale*static_cast<float>(advance);
        previous = line.letters.back();
    }
    return lines;
}

void ScreenFont::measure(const std::string& text, const float& size, float& width, float& height) const
{
    const std::vector<Line> lines = _lines(text, size);
    width = 0;
    for (const Line& line : lines)
        width = std::max(width, line.width);
    height = data_->scale(size)*(data_->ascent - data_->descent + data_->line*static_cast<float>(lines.size() - 1));
}

TextBitmap ScreenFont::draw(const std::string& text, const float& size, const bool& centered, const bool& outlined) const
{
    const float scale = data_->scale(size);
    const std::vector<Line> lines = _lines(text, size);
    float text_width, text_height;
    measure(text, size, text_width, text_height);
    const float radius = std::clamp(0.05f*size, 1.0f, 4.0f);  // of the outline
    TextBitmap bitmap;
    bitmap.margin = static_cast<int>(std::ceil(radius)) + 2;
    const int width = bitmap.width = static_cast<int>(std::ceil(text_width)) + 2*bitmap.margin;
    const int height = bitmap.height = static_cast<int>(std::ceil(text_height)) + 2*bitmap.margin;

    // How much of each pixel the letters cover
    std::vector<unsigned char> covered(static_cast<std::size_t>(width)*static_cast<std::size_t>(height)), letter;
    for (std::size_t i = 0; i < lines.size(); i++)
    {
        const int baseline = bitmap.margin + static_cast<int>(std::lround(scale*(data_->ascent + data_->line*static_cast<float>(i))));
        const float start = static_cast<float>(bitmap.margin) + (centered ? 0.5f*(text_width - lines[i].width) : 0);
        for (const Line::Letter& l : lines[i].letters)
        {
            const float x = start + l.x, left = std::floor(x), shift = x - left;
            const float letter_scale = l.font->scale(size);
            int x0, y0, x1, y1;
            stbtt_GetGlyphBitmapBoxSubpixel(&l.font->info, l.glyph, letter_scale, letter_scale, shift, 0, &x0, &y0, &x1, &y1);
            const int w = x1 - x0, h = y1 - y0;
            if (w <= 0 || h <= 0)
                continue;
            letter.assign(static_cast<std::size_t>(w)*static_cast<std::size_t>(h), 0);
            stbtt_MakeGlyphBitmapSubpixel(&l.font->info, letter.data(), w, h, w, letter_scale, letter_scale, shift, 0, l.glyph);
            for (int row = 0; row < h; row++)
                for (int column = 0; column < w; column++)
                {
                    const int px = static_cast<int>(left) + x0 + column, py = baseline + y0 + row;
                    if (px < 0 || px >= width || py < 0 || py >= height)
                        continue;
                    unsigned char& pixel = covered[static_cast<std::size_t>(py)*width + px];
                    pixel = std::max(pixel, letter[static_cast<std::size_t>(row)*w + column]);
                }
        }
    }

    // Around each covered pixel, a disc with smooth sides
    std::vector<unsigned char> outline(covered.size());
    const int reach = static_cast<int>(std::ceil(radius));
    for (int dy = -reach; dy <= reach && outlined; dy++)
        for (int dx = -reach; dx <= reach; dx++)
        {
            const float weight = std::clamp(radius + 0.5f - std::hypot(static_cast<float>(dx), static_cast<float>(dy)), 0.0f, 1.0f);
            const int factor = static_cast<int>(256*weight);
            if (factor == 0)
                continue;
            for (int y = std::max(0, -dy); y < std::min(height, height - dy); y++)
            {
                const unsigned char* from = covered.data() + static_cast<std::size_t>(y + dy)*width + dx;
                unsigned char* to = outline.data() + static_cast<std::size_t>(y)*width;
                for (int x = std::max(0, -dx); x < std::min(width, width - dx); x++)
                    to[x] = std::max(to[x], static_cast<unsigned char>(from[x]*factor >> 8));
            }
        }

    bitmap.pixels.resize(2*covered.size());
    for (std::size_t i = 0; i < covered.size(); i++)
    {
        constexpr float OUTLINE = 0.7f;  // its opacity
        const float white = static_cast<float>(covered[i])/255;
        const float opacity = white + (1 - white)*OUTLINE*static_cast<float>(outline[i])/255;
        bitmap.pixels[2*i] = static_cast<unsigned char>(opacity > 0 ? std::lround(255*white/opacity) : 0);
        bitmap.pixels[2*i + 1] = static_cast<unsigned char>(std::lround(255*opacity));
    }
    return bitmap;
}

}  // namespace mujoco_stage

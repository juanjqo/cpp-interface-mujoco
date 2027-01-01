/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "SceneTexts.h"

#include <algorithm>
#include <iterator>
#include <utility>

namespace mujoco_stage
{

namespace
{
constexpr const char* VERSION_NAME = "mujoco_stage_version";
// How the names of those of this library start
constexpr const char* NAMES[] = {"mujoco_stage_layer:", "mujoco_stage_hidden_layers", "mujoco_stage_plugin:", "mujoco_stage_callout:",
                                 "mujoco_stage_screen_text:", "mujoco_stage_measurement:", "mujoco_stage_view", VERSION_NAME};
}  // namespace

std::string join_items(const std::vector<std::string>& items)
{
    std::string text;
    for (const std::string& item : items)
    {
        if (!text.empty())
            text += "; ";
        for (std::size_t i = 0; i < item.size(); i++)
        {
            const char c = item[i];
            if (c == ';')
                text += "%3B";
            else if (c == '%')
                text += "%25";
            else if (c == ' ' && (i == 0 || i + 1 == item.size()))
                text += "%20";  // split_items() removes the others
            // MuJoCo writes a text with these in a CDATA section, which its previous versions do not read
            else if (c == '<')
                text += "%3C";
            else if (c == '>')
                text += "%3E";
            else if (c == '&')
                text += "%26";
            else if (c == '"')
                text += "%22";
            else if (c == '\'')
                text += "%27";
            else if (c == '\n')
                text += "%0A";  // XML changes these for spaces
            else if (c == '\r')
                text += "%0D";
            else if (c == '\t')
                text += "%09";
            else
                text += c;
        }
    }
    return text;
}

std::vector<std::string> split_items(const std::string& data)
{
    std::vector<std::string> items;
    for (std::size_t start = 0; start <= data.size();)
    {
        const std::size_t end = std::min(data.find(';', start), data.size());
        std::string item = data.substr(start, end - start);
        start = end + 1;
        const char* const spaces = " \t\r\n";
        item.erase(0, std::min(item.find_first_not_of(spaces), item.size()));
        item.erase(item.find_last_not_of(spaces) + 1);
        for (const auto& [code, character] : {std::pair("%3B", ";"), std::pair("%20", " "), std::pair("%0A", "\n"),
                                              std::pair("%0D", "\r"), std::pair("%09", "\t"), std::pair("%3C", "<"), std::pair("%3E", ">"),
                                              std::pair("%26", "&"), std::pair("%22", "\""), std::pair("%27", "'"), std::pair("%25", "%")})  // % at the end
            for (std::size_t i = 0; (i = item.find(code, i)) != std::string::npos; i++)
                item.replace(i, 3, character);
        if (!item.empty())
            items.push_back(item);
    }
    return items;
}

SceneTexts take_scene_texts(mjSpec* spec)
{
    SceneTexts texts;
    std::vector<mjsElement*> elements;
    for (mjsElement* e = mjs_firstElement(spec, mjOBJ_TEXT); e; e = mjs_nextElement(spec, e))
    {
        const std::string name = mjs_getString(mjs_getName(e));
        if (std::none_of(std::begin(NAMES), std::end(NAMES), [&](const char* start) { return name.rfind(start, 0) == 0; }))
            continue;
        texts[name] = mjs_getString(mjs_asText(e)->data);
        elements.push_back(e);
    }
    for (mjsElement* e : elements)
        mjs_delete(spec, e);
    return texts;
}

void add_scene_texts(mjSpec* spec, const SceneTexts& texts)
{
    for (const auto& [name, data] : texts)
    {
        mjsText* text = mjs_addText(spec);
        mjs_setName(text->element, name.c_str());
        mjs_setString(text->data, data.c_str());
    }
}

void add_version(SceneTexts& texts, const std::string& version)
{
    if (!texts.empty())
        texts[VERSION_NAME] = version;
}

std::string with_comment(const std::string& xml, const std::string& version)
{
    // A "<" of a value is written "&lt;", so it is only found where a text starts
    const std::size_t text = xml.find("<text name=\"mujoco_stage_");
    if (text == std::string::npos)
        return xml;
    const std::size_t line = xml.rfind('\n', text) + 1;
    const std::string indent(text - line, ' ');
    return xml.substr(0, line) + indent + "<!-- Written by mujoco_stage " + version + " (https://github.com/juanjqo/mujoco_stage): the layers, the\n"
           + indent + "     callouts, the view, etc. Only mujoco_stage uses these texts: MuJoCo ignores them. -->\n" + xml.substr(line);
}

}  // namespace mujoco_stage

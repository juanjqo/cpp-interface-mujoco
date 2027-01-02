/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "SceneDrawings.h"
#include "Layers.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace mujoco_stage
{

namespace
{
const std::string CALLOUT_TEXT = "mujoco_stage_callout:";
const std::string SCREEN_TEXT = "mujoco_stage_screen_text:";
const std::string MEASUREMENT_TEXT = "mujoco_stage_measurement:";
const std::string VIEW_TEXT = "mujoco_stage_view";

using VIEW_MODE = Simulator::VIEW_MODE;
using VIEW_OPTION = Simulator::VIEW_OPTION;
using VIEW_FRAMES = Simulator::VIEW_FRAMES;
using VIEW_LABELS = Simulator::VIEW_LABELS;
using VIEW_GROUP = Simulator::VIEW_GROUP;
using MEASUREMENT = Simulator::MEASUREMENT;
using CALLOUT_STYLE = Simulator::CALLOUT_STYLE;

// The words of the file for each value
template <typename T>
using Words = std::vector<std::pair<T, const char*>>;
const Words<VIEW_MODE> MODES = {{VIEW_MODE::WIREFRAME, "wireframe"}, {VIEW_MODE::NORMAL, "normal"}, {VIEW_MODE::DYNAMIC, "dynamic"},
                                {VIEW_MODE::COLLISION, "collision"}, {VIEW_MODE::REALISTIC, "realistic"}};
const Words<VIEW_OPTION> OPTIONS = {
    {VIEW_OPTION::SHADOWS, "shadows"}, {VIEW_OPTION::REFLECTIONS, "reflections"}, {VIEW_OPTION::SKYBOX, "skybox"},
    {VIEW_OPTION::HAZE, "haze"}, {VIEW_OPTION::FOG, "fog"}, {VIEW_OPTION::JOINTS, "joints"}, {VIEW_OPTION::ACTUATORS, "actuators"},
    {VIEW_OPTION::INERTIAS, "inertias"}, {VIEW_OPTION::CONTACT_POINTS, "contact_points"}, {VIEW_OPTION::CONTACT_FORCES, "contact_forces"},
    {VIEW_OPTION::TRANSPARENT, "transparent"}, {VIEW_OPTION::CONVEX_HULLS, "convex_hulls"}, {VIEW_OPTION::CAMERAS, "cameras"},
    {VIEW_OPTION::LIGHTS, "lights"}, {VIEW_OPTION::TENDONS, "tendons"}, {VIEW_OPTION::RANGEFINDERS, "rangefinders"},
    {VIEW_OPTION::CONSTRAINTS, "constraints"}, {VIEW_OPTION::STATIC_BODIES, "static_bodies"}, {VIEW_OPTION::TEXTURES, "textures"},
    {VIEW_OPTION::PERTURBED_BODY, "perturbed_body"}, {VIEW_OPTION::PERTURBATION_FORCES, "perturbation_forces"},
    {VIEW_OPTION::CENTERS_OF_MASS, "centers_of_mass"}, {VIEW_OPTION::GROUND_PROJECTIONS, "ground_projections"},
    {VIEW_OPTION::SUPPORT_POLYGONS, "support_polygons"}, {VIEW_OPTION::PREVIEW_ENVIRONMENT, "preview_environment"},
    {VIEW_OPTION::WORLD_AXES, "world_axes"}, {VIEW_OPTION::SENSORS, "sensors"}, {VIEW_OPTION::JOINT_AXES, "joint_axes"},
    {VIEW_OPTION::MOVE_GUIDE, "move_guide"}};
const Words<VIEW_FRAMES> FRAMES = {
    {VIEW_FRAMES::NONE, "none"}, {VIEW_FRAMES::BODIES, "bodies"}, {VIEW_FRAMES::GEOMETRIES, "geometries"}, {VIEW_FRAMES::SITES, "sites"},
    {VIEW_FRAMES::CAMERAS, "cameras"}, {VIEW_FRAMES::LIGHTS, "lights"}, {VIEW_FRAMES::CONTACTS, "contacts"}, {VIEW_FRAMES::WORLD, "world"}};
const Words<VIEW_LABELS> LABELS = {
    {VIEW_LABELS::NONE, "none"}, {VIEW_LABELS::BODIES, "bodies"}, {VIEW_LABELS::JOINTS, "joints"}, {VIEW_LABELS::GEOMETRIES, "geometries"},
    {VIEW_LABELS::SITES, "sites"}, {VIEW_LABELS::CAMERAS, "cameras"}, {VIEW_LABELS::LIGHTS, "lights"}, {VIEW_LABELS::TENDONS, "tendons"},
    {VIEW_LABELS::ACTUATORS, "actuators"}, {VIEW_LABELS::CONSTRAINTS, "constraints"}, {VIEW_LABELS::FLEXES, "flexes"},
    {VIEW_LABELS::SKINS, "skins"}, {VIEW_LABELS::SELECTION, "selection"}, {VIEW_LABELS::SELECTION_POINT, "selection_point"},
    {VIEW_LABELS::CONTACTS, "contacts"}, {VIEW_LABELS::CONTACT_FORCES, "contact_forces"}, {VIEW_LABELS::ISLANDS, "islands"}};
const Words<VIEW_GROUP> GROUPS = {{VIEW_GROUP::GEOMETRIES, "geometry_groups"}, {VIEW_GROUP::SITES, "site_groups"},
                                  {VIEW_GROUP::JOINTS, "joint_groups"}};
const Words<CALLOUT_STYLE> STYLES = {{CALLOUT_STYLE::FRAME, "frame"}, {CALLOUT_STYLE::CARD, "card"}, {CALLOUT_STYLE::UNDERLINE, "underline"},
                                     {CALLOUT_STYLE::LABEL, "label"}};
using BODY_SCOPE = Simulator::BODY_SCOPE;
const Words<BODY_SCOPE> BODY_SCOPES = {{BODY_SCOPE::BODY, "body"}, {BODY_SCOPE::BRANCH, "branch"}};
const Words<MEASUREMENT> MEASUREMENTS = {{MEASUREMENT::SURFACES, "surfaces"}, {MEASUREMENT::ORIGINS, "origins"}};

template <typename T>
std::string word_of(const Words<T>& words, const T& value)
{
    for (const auto& [v, word] : words)
        if (v == value)
            return word;
    return "";
}

template <typename T>
T value_of(const Words<T>& words, const std::string& text)
{
    for (const auto& [value, word] : words)
        if (text == word)
            return value;
    throw std::invalid_argument(text);
}

// With any language of the system
template <typename Numbers>
std::string text_of_all(const Numbers& numbers)
{
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    bool first = true;
    for (const auto& number : numbers)
    {
        stream << (first ? "" : " ") << (number == 0 ? 0 : number);  // not "-0"
        first = false;
    }
    return stream.str();
}
std::string text_of(const double& number) { return text_of_all(std::array<double, 1>{number}); }

template <std::size_t N>
std::array<double, N> numbers_of(const std::string& text)
{
    std::istringstream stream(text);
    stream.imbue(std::locale::classic());
    std::array<double, N> numbers{};
    for (double& number : numbers)
        if (!(stream >> number) || !std::isfinite(number))
            throw std::invalid_argument(text);
    if (!(stream >> std::ws).eof())
        throw std::invalid_argument(text);
    return numbers;
}

template <std::size_t N>
std::array<float, N> floats_of(const std::string& text)
{
    std::array<float, N> floats{};
    const std::array<double, N> numbers = numbers_of<N>(text);
    std::transform(numbers.begin(), numbers.end(), floats.begin(), [](const double& x) { return static_cast<float>(x); });
    return floats;
}

bool flag_of(const std::string& text)
{
    if (text != "true" && text != "false")
        throw std::invalid_argument(text);
    return text == "true";
}

// "key=value" of each item, in order
std::vector<std::pair<std::string, std::string>> pairs_of(const std::string& data)
{
    std::vector<std::pair<std::string, std::string>> pairs;
    for (const std::string& item : split_items(data))
    {
        const std::size_t end = std::min(item.find('='), item.size());
        pairs.emplace_back(item.substr(0, end), item.substr(std::min(end + 1, item.size())));
    }
    return pairs;
}

std::string write_caption(const SavedCaption& saved, const bool& is_callout)
{
    const Particles::Caption& caption = saved.caption;
    std::vector<std::string> items;
    if (is_callout)
        items.push_back((caption.source == Simulator::TRAIL_SOURCE::SITE ? "site=" : "body=") + caption.source_name);
    items.push_back("text=" + caption.text);
    items.push_back("position=" + text_of_all(caption.position));
    items.push_back("size=" + text_of(caption.size));
    items.push_back("color=" + text_of_all(caption.rgba));
    if (!saved.font.empty())
        items.push_back("font=" + saved.font);
    if (is_callout && caption.style != CALLOUT_STYLE::FRAME)
        items.push_back("style=" + word_of(STYLES, caption.style));
    if (is_callout && caption.line_rgba)
        items.push_back("line_color=" + text_of_all(*caption.line_rgba));
    if (is_callout && caption.text_rgba)
        items.push_back("text_color=" + text_of_all(*caption.text_rgba));
    if (caption.with_children)
        items.push_back("with_children=true");
    if (!caption.enabled)
        items.push_back("visible=false");
    if (caption.layer != Layers::DEFAULT)
        items.push_back("layer=" + caption.layer);
    return join_items(items);
}

SavedCaption read_caption(const std::string& data, const bool& is_callout)
{
    SavedCaption saved;
    Particles::Caption& caption = saved.caption;
    caption.position = {0.5f, 0.5f};
    caption.rgba = {1, 1, 1, 1};
    if (!is_callout)
        caption.source_name = "world";
    // What another version wrote, and this one does not know, is not an error
    for (const auto& [key, value] : pairs_of(data))
    {
        if (is_callout && (key == "body" || key == "site"))
        {
            caption.source = key == "site" ? Simulator::TRAIL_SOURCE::SITE : Simulator::TRAIL_SOURCE::BODY;
            caption.source_name = value;
        }
        else if (key == "text")
            caption.text = value;
        else if (key == "position")
            caption.position = floats_of<2>(value);
        else if (key == "size")
            caption.size = floats_of<1>(value)[0];
        else if (key == "color")
            caption.rgba = floats_of<4>(value);
        else if (key == "font")
            saved.font = value;
        else if (key == "line_color")
            caption.line_rgba = floats_of<4>(value);
        else if (key == "text_color")
            caption.text_rgba = floats_of<4>(value);
        else if (key == "style")
        {
            // One of a later version has the usual one
            for (const auto& [style, word] : STYLES)
                if (value == word)
                    caption.style = style;
        }
        else if (key == "with_children")
            caption.with_children = flag_of(value);
        else if (key == "visible")
            caption.enabled = flag_of(value);
        else if (key == "layer" && !value.empty())
            caption.layer = value;
    }
    return saved;
}

std::string write_measurement(const Particles::Measurement& measurement)
{
    std::vector<std::string> items = {"from=" + measurement.source_name, "to=" + measurement.other_name,
                                      "type=" + word_of(MEASUREMENTS, measurement.type), "color=" + text_of_all(measurement.rgba)};
    if (measurement.scopes.from != BODY_SCOPE::BRANCH)
        items.push_back("from_scope=" + word_of(BODY_SCOPES, measurement.scopes.from));
    if (measurement.scopes.to != BODY_SCOPE::BRANCH)
        items.push_back("to_scope=" + word_of(BODY_SCOPES, measurement.scopes.to));
    if (!measurement.enabled)
        items.push_back("visible=false");
    if (measurement.layer != Layers::MEASUREMENTS)
        items.push_back("layer=" + measurement.layer);
    return join_items(items);
}

Particles::Measurement read_measurement(const std::string& data)
{
    Particles::Measurement measurement;
    measurement.layer = Layers::MEASUREMENTS;
    measurement.rgba = {1, 1, 1, 1};
    for (const auto& [key, value] : pairs_of(data))
    {
        if (key == "from")
            measurement.source_name = value;
        else if (key == "to")
            measurement.other_name = value;
        else if (key == "type")
            measurement.type = value_of(MEASUREMENTS, value);
        else if (key == "from_scope")
            measurement.scopes.from = value_of(BODY_SCOPES, value);
        else if (key == "to_scope")
            measurement.scopes.to = value_of(BODY_SCOPES, value);
        else if (key == "color")
            measurement.rgba = floats_of<4>(value);
        else if (key == "visible")
            measurement.enabled = flag_of(value);
        else if (key == "layer" && !value.empty())
            measurement.layer = value;
    }
    return measurement;
}

std::string write_view(const SavedView& view)
{
    std::vector<std::string> items;
    if (view.mode)
        items.push_back("mode=" + word_of(MODES, *view.mode));
    for (const auto& [option, word] : OPTIONS)
        if (const auto it = view.options.find(option); it != view.options.end())
            items.push_back(word + std::string(it->second ? "=true" : "=false"));
    if (view.frames)
        items.push_back("frames=" + word_of(FRAMES, *view.frames));
    if (view.labels)
        items.push_back("labels=" + word_of(LABELS, *view.labels));
    for (const auto& [type, shown] : view.groups)
    {
        std::vector<int> groups;
        for (std::size_t i = 0; i < shown.size(); i++)
            if (shown[i])
                groups.push_back(static_cast<int>(i));
        items.push_back(word_of(GROUPS, type) + "=" + text_of_all(groups));
    }
    if (view.orthographic)
        items.push_back(std::string("orthographic=") + (*view.orthographic ? "true" : "false"));
    if (!view.followed_body.empty())
        items.push_back("follow=" + view.followed_body);
    if (view.camera)
    {
        items.push_back("target=" + text_of_all(view.camera->target));
        items.push_back("distance=" + text_of(view.camera->distance));
        items.push_back("azimuth=" + text_of(view.camera->azimuth));
        items.push_back("elevation=" + text_of(view.camera->elevation));
    }
    if (!view.model_camera.empty())
        items.push_back("camera=" + view.model_camera);
    return join_items(items);
}

SavedView read_view(const std::string& data, std::vector<std::string>& ignored)
{
    SavedView view;
    SavedView::Camera camera;
    int camera_values = 0;
    for (const auto& [key, value] : pairs_of(data))
    {
        try
        {
            const auto option = std::find_if(OPTIONS.begin(), OPTIONS.end(), [&key = key](const auto& o) { return key == o.second; });
            const auto groups = std::find_if(GROUPS.begin(), GROUPS.end(), [&key = key](const auto& g) { return key == g.second; });
            if (option != OPTIONS.end())
                view.options[option->first] = flag_of(value);
            else if (groups != GROUPS.end())
            {
                std::array<bool, mjNGROUP> shown{};
                std::istringstream stream(value);
                for (std::string group; stream >> group;)
                {
                    const double i = numbers_of<1>(group)[0];
                    if (!(i >= 0 && i < mjNGROUP))
                        throw std::invalid_argument(value);
                    shown[static_cast<std::size_t>(i)] = true;
                }
                view.groups[groups->first] = shown;
            }
            else if (key == "mode")
                view.mode = value_of(MODES, value);
            else if (key == "frames")
                view.frames = value_of(FRAMES, value);
            else if (key == "labels")
                view.labels = value_of(LABELS, value);
            else if (key == "orthographic")
                view.orthographic = flag_of(value);
            else if (key == "follow")
                view.followed_body = value;
            else if (key == "camera")
                view.model_camera = value;
            else if (key == "target")
                camera.target = numbers_of<3>(value), camera_values++;
            else if (key == "distance")
                camera.distance = numbers_of<1>(value)[0], camera_values++;
            else if (key == "azimuth")
                camera.azimuth = numbers_of<1>(value)[0], camera_values++;
            else if (key == "elevation")
                camera.elevation = numbers_of<1>(value)[0], camera_values++;
        }
        catch (const std::invalid_argument&)
        {
            ignored.push_back("\"" + key + "=" + value + "\", of the view");
        }
    }
    if (camera_values == 4)
        view.camera = camera;
    return view;
}
}  // namespace

SceneTexts write_drawings(const SavedDrawings& drawings)
{
    SceneTexts texts;
    for (const auto& [name, callout] : drawings.callouts)
        texts[CALLOUT_TEXT + name] = write_caption(callout, true);
    for (const auto& [name, text] : drawings.screen_texts)
        texts[SCREEN_TEXT + name] = write_caption(text, false);
    for (const auto& [name, measurement] : drawings.measurements)
        texts[MEASUREMENT_TEXT + name] = write_measurement(measurement);
    if (const std::string view = write_view(drawings.view); !view.empty())
        texts[VIEW_TEXT] = view;
    return texts;
}

SavedDrawings read_drawings(const SceneTexts& texts)
{
    SavedDrawings drawings;
    for (const auto& [text, data] : texts)
    {
        // The name after the start of that of the text
        const auto name_after = [&text = text](const std::string& start) { return text.rfind(start, 0) == 0 ? text.substr(start.size()) : ""; };
        std::string name;
        try
        {
            if (text == VIEW_TEXT)
                drawings.view = read_view(data, drawings.ignored);
            else if (!(name = name_after(CALLOUT_TEXT)).empty())
                drawings.callouts[name] = read_caption(data, true);
            else if (!(name = name_after(SCREEN_TEXT)).empty())
                drawings.screen_texts[name] = read_caption(data, false);
            else if (!(name = name_after(MEASUREMENT_TEXT)).empty())
                drawings.measurements[name] = read_measurement(data);
        }
        catch (const std::invalid_argument& e)
        {
            drawings.ignored.push_back("\"" + text + "\", because of \"" + e.what() + "\"");
        }
    }
    return drawings;
}

bool same_camera(const SavedView::Camera& a, const SavedView::Camera& b)
{
    SavedView first, second;
    first.camera = a;
    second.camera = b;
    return write_view(first) == write_view(second);
}

std::vector<Simulator::VIEW_OPTION> view_options()
{
    std::vector<VIEW_OPTION> options;
    std::transform(OPTIONS.begin(), OPTIONS.end(), std::back_inserter(options), [](const auto& option) { return option.first; });
    return options;
}

}  // namespace mujoco_stage

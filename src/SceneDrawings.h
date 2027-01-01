/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the callouts, the texts on the screen, the measurements and the view, as the XML file of a scene has them

#pragma once
#include "mujoco_stage/Simulator.h"
#include "mujoco/mujoco.h"
#include "Particles.h"
#include "SceneTexts.h"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * How the window shows the scene. Only what is not as usual, so that most of the files do not have it:
 *
 *     <text name="mujoco_stage_view" data="mode=wireframe; haze=false; target=0 0 0.5; distance=2; azimuth=120; elevation=-20"/>
 */
struct SavedView
{
    struct Camera
    {
        std::array<double, 3> target{};
        double distance = 0, azimuth = 0, elevation = 0;
    };
    std::optional<Simulator::VIEW_MODE> mode;
    std::map<Simulator::VIEW_OPTION, bool> options;
    std::optional<Simulator::VIEW_FRAMES> frames;
    std::optional<Simulator::VIEW_LABELS> labels;
    std::map<Simulator::VIEW_GROUP, std::array<bool, mjNGROUP>> groups;  // whether each one is shown
    std::optional<Camera> camera;
    std::optional<bool> orthographic;
    std::string followed_body, model_camera;  // see set_camera_tracking() and set_view_camera()
};

/**
 * What is only drawn, by its name:
 *
 *     <text name="mujoco_stage_callout:tool" data="site=tool; text=The tool; position=0.2 0.3; size=32; color=1 1 1 1; font=:mono; style=card"/>
 *     <text name="mujoco_stage_screen_text:title" data="text=My demo; position=0.5 0.1; size=48; color=1 1 1 1"/>
 *     <text name="mujoco_stage_measurement:gap" data="from=box; to=shelf; type=surfaces; color=1 0.8 0.2 1"/>
 */
struct SavedCaption
{
    Particles::Caption caption;  // without its font
    std::string font;            // ScreenFont::id(), but the path of a file can be relative to the folder of the scene
};
struct SavedDrawings
{
    std::map<std::string, SavedCaption> callouts, screen_texts;
    std::map<std::string, Particles::Measurement> measurements;
    SavedView view;
    std::vector<std::string> ignored;  // what cannot be read, to warn about it
};
SceneTexts write_drawings(const SavedDrawings& drawings);
/// The values can be out of range, and the objects may not exist
SavedDrawings read_drawings(const SceneTexts& texts);

/// Whether both are written in the same way
bool same_camera(const SavedView::Camera& a, const SavedView::Camera& b);
/// All of them
std::vector<Simulator::VIEW_OPTION> view_options();

}  // namespace mujoco_stage

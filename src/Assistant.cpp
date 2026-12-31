/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Assistant.h"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>
#include <vector>

namespace mujoco_stage
{

namespace
{
using CAPPY = Assistant::CAPPY;
using Situation = Assistant::Situation;

struct SituationTip
{
    Assistant::Tip tip;
    bool (*applies)(const Situation&);
    double hold;  // seconds that the situation must last
};

/// About what the user is doing, from the most important one
const std::vector<SituationTip>& situation_tips()
{
    static const std::vector<SituationTip> tips = {
        {{"empty_scene", "The scene is empty. Double-click an object of the Library panel to add it, or drag it to the floor.", CAPPY::TIPS},
         [](const Situation& s) { return s.bodies == 0 && !s.replaying; }, 2},
        {{"slow", "The simulation runs slower than real time. The Profiler panel shows what takes the longest. Fewer contacts or "
                  "simpler collision meshes usually help.", CAPPY::NEWTON},
         [](const Situation& s) { return s.running && !s.replaying && s.simulation_time > 1 && s.real_time_factor > 0
                                         && s.real_time_factor < 0.8; }, 5},
        {{"fixed_body", "This object does not fall because it is fixed. To let the physics move it, choose the type Free in the "
                        "Properties panel.", CAPPY::NEWTON},
         [](const Situation& s) { return s.running && !s.replaying && s.selected_fixed; }, 3},
        {{"camera", "Each program moves the camera in its own way. Here, drag with the left button to rotate it, and with the right button "
                    "to move it. The wheel zooms.", CAPPY::TIPS},
         [](const Situation& s) { return s.bodies > 0 && !s.moves_camera; }, 2},
        {{"play", "Press Space to start the simulation, and see what your objects do. Backspace takes them back to the start.", CAPPY::TIPS},
         [](const Situation& s) { return !s.running && !s.replaying && s.added > 0 && s.simulation_time == 0; }, 8},
        {{"tools", "Press W to move the selected object, E to rotate it, S to scale it, and F to look at it closely.", CAPPY::TIPS},
         [](const Situation& s) { return !s.running && !s.replaying && s.selected; }, 4},
        {{"perturb", "While the simulation runs, you can pull the selected object: hold Ctrl and drag it with the right button. "
                     "The left button turns it.", CAPPY::NEWTON},
         [](const Situation& s) { return s.running && !s.replaying && s.selected_moves; }, 3},
        {{"save", "You have changes that are not saved. Ctrl+S saves the scene in a file.", CAPPY::NOTES},
         [](const Situation& s) { return s.modified && s.added > 0; }, 180},
        {{"plot_sensors", "This scene has sensors. Right-click one in the Scene panel and choose Plot, to see its values over time.", CAPPY::NOTES},
         [](const Situation& s) { return s.sensors > 0 && !s.plots && s.running; }, 5},
        {{"realistic", "For better images, try the last button above the 3D view: it draws the scene with a physically based renderer.", CAPPY::TIPS},
         [](const Situation& s) { return s.realistic_available && s.added >= 3; }, 5},
        {{"more_robots", "Do you need more robots? MuJoCo Menagerie has many: arms, hands, quadrupeds, humanoids... Download it, and choose "
                         "its folder with Add folder... in the Library panel.", CAPPY::TIPS,
          "https://github.com/google-deepmind/mujoco_menagerie", "Get mujoco_menagerie"},
         [](const Situation& s) { return s.without_menagerie && !s.running && !s.replaying; }, 20},
        {{"more_assets", "Do you need more objects? mujoco_stage_assets has furniture, tools, valves, a kitchen, a plant... Download it, and "
                         "choose its folder with Add folder... in the Library panel.", CAPPY::TIPS,
          "https://github.com/juanjqo/mujoco_stage_assets", "Get mujoco_stage_assets"},
         [](const Situation& s) { return s.without_more_assets && !s.running && !s.replaying; }, 20},
        {{"documentation", "The documentation of mujoco_stage has a guide of this window, tutorials, examples, and all the functions to do "
                           "the same from your code.", CAPPY::NOTES, "https://juanjqo.github.io/mujoco_stage/", "Open the documentation"},
         [](const Situation& s) { return !s.running && !s.replaying; }, 120},
    };
    return tips;
}

/// Only for those who ask for them
const std::vector<Assistant::Tip>& other_tips()
{
    static const std::vector<Assistant::Tip> tips = {
        {"camera_buttons", "Without a mouse, or without its middle button? Hold the magnifier, the hand or the arrows on the right of the 3D "
                           "view, and drag to zoom, move or rotate the camera.", CAPPY::TIPS},
        {"camera_axes", "Click X, Y or Z in the corner of the 3D view, to look along that axis. F shows the whole scene again, or the "
                        "selected object.", CAPPY::TIPS},
        {"measure", "How far is it? Press M and click two objects: a line shows the distance between them, also while they move.", CAPPY::TIPS},
        {"undo", "Ctrl+Z undoes the last change, and Ctrl+Y does it again. Ctrl+D duplicates the selected object.", CAPPY::NOTES},
        {"capture", "F12 saves a screenshot, and F10 starts and stops a video.", CAPPY::NOTES},
        {"drop", "You can drop a model on this window, to open it or to add it to the scene.", CAPPY::TIPS},
        {"folders", "Do you have a folder with models? Add folder... in the Library panel shows them with their images.", CAPPY::TIPS},
        {"state", "F5 saves the state of the simulation, and F9 goes back to it.", CAPPY::NOTES},
        {"record", "Capture > Record the simulation keeps every step. Replay it later from any point of view, also backwards.", CAPPY::NOTES},
    };
    return tips;
}

/// What the errors and the warnings of MuJoCo mean. The first one whose text is found
const std::vector<std::pair<const char*, Assistant::Tip>>& known_errors()
{
    static const std::vector<std::pair<const char*, Assistant::Tip>> errors = {
        {"huge value in Q", {"unstable", "The simulation became unstable: something moves too fast. Try a shorter timestep "
                                         "in the Physics panel, and check that no object starts inside another one.", CAPPY::NEWTON}},
        {"mass and inertia of moving bodies", {"no_mass", "A body that moves has no mass. In the file, give it a geometry, or a mass with "
                                                          "<inertial>.", CAPPY::NEWTON}},
        {"inertia must satisfy", {"inertia", "The inertia of a body is not possible in the real world. Check its <inertial>, or add "
                                             "balanceinertia=\"true\" to <compiler> to correct it.", CAPPY::NEWTON}},
        {"repeated name", {"repeated_name", "Two elements of the same type have the same name. Rename one of them in the file.", CAPPY::WARNING}},
        {"Error opening file", {"missing_file", "The model needs a file that was not found. Its meshes and images are looked for in the folder of "
                                                "the model, or in the meshdir and texturedir of its <compiler>.", CAPPY::WARNING}},
        {"Schema violation", {"schema", "MuJoCo does not know something that is written in the file. The details of the message have its line: "
                                        "it is often a spelling mistake.", CAPPY::WARNING}},
        {"XML parse error", {"xml", "The file is not valid XML. Look for a tag that is not closed near the line of the message.", CAPPY::WARNING}},
        {"unknown transmission target", {"actuator", "An actuator is for a joint that does not exist. Check the name of the joint.", CAPPY::WARNING}},
    };
    return errors;
}
}  // namespace

void Assistant::_say(const Tip& tip, const bool& asked)
{
    tip_ = tip;
    asked_ = asked;
    tip_time_ = read_since_ = situation_.now;
    shrunk_time_ = -1;
}

double Assistant::reading_time(const std::string& text)
{
    return std::clamp(2 + 0.05 * text.size(), 5.0, 10.0);
}

bool Assistant::is_asleep() const
{
    const bool speaking = !tip_.text.empty() && !is_shrunk();
    return !speaking && (situation_.idle >= SLEEP || std::min(situation_.away, situation_.now - spoke_time_) >= AWAY);
}

Assistant::CAPPY Assistant::quiet_cappy(const double& now, double& since)
{
    constexpr CAPPY DISGUISES[] = {CAPPY::NEWTON, CAPPY::MOZART, CAPPY::GAUSS, CAPPY::BEETHOVEN};
    const double round = std::floor(std::max(now, 0.0) / (COFFEE + DISGUISE));
    since = round * (COFFEE + DISGUISE);
    if (now < since + COFFEE)
        return CAPPY::COFFEE;
    since += COFFEE;
    return DISGUISES[static_cast<long>(round) % std::size(DISGUISES)];
}

void Assistant::update(const Situation& situation)
{
    situation_ = situation;
    const double now = situation.now;
    if (free_time_ < 0)
        free_time_ = now + FIRST_WAIT;
    if (situation.idle >= SLEEP)
        free_time_ = std::max(free_time_, now + FIRST_WAIT);  // nobody would read a tip

    const SituationTip* wanted = nullptr;
    bool still_applies = true;
    for (const SituationTip& candidate : situation_tips())
    {
        const std::string& id = candidate.tip.id;
        if (!candidate.applies(situation))
        {
            since_.erase(id);
            still_applies = still_applies && tip_.id != id;
            continue;
        }
        const double since = since_.emplace(id, now).first->second;
        if (!wanted && now - since >= candidate.hold && !seen_.count(id))
            wanted = &candidate;
    }

    // What nobody asked for goes away when the user does what it says. When there was time to read it, it shrinks, and what the user
    // asked for, or opened, is closed
    if (!tip_.text.empty() && !asked_ && !still_applies)
        close();
    if (situation.reading)
        read_since_ = now;
    if (!tip_.text.empty() && !is_shrunk() && now - read_since_ > reading_time(tip_.text))
    {
        if (asked_)
            close();
        else
            shrunk_time_ = now;
    }
    if (wanted && tip_.text.empty() && !situation.busy && now >= free_time_)
    {
        _say(wanted->tip, false);
        seen_.insert(wanted->tip.id);
    }
    if (!tip_.text.empty() && !is_shrunk())
        spoke_time_ = now;
}

void Assistant::explain(const std::string& error)
{
    for (const auto& [text, tip] : known_errors())
    {
        if (error.find(text) == std::string::npos)
            continue;
        // An unstable simulation gives many warnings
        const auto last = explained_.find(tip.id);
        if (last == explained_.end() || situation_.now - last->second > WAIT)
        {
            explained_[tip.id] = situation_.now;
            _say(tip, false);
            tip_.is_warning = true;
        }
        return;
    }
}

void Assistant::say(const std::string& text, const CAPPY& cappy, const bool& is_warning)
{
    _say({"program", text, cappy}, false);
    tip_.is_warning = is_warning;
}

void Assistant::click()
{
    if (!is_shrunk())
        return next();
    shrunk_time_ = -1;
    read_since_ = situation_.now;
    asked_ = true;
}

void Assistant::next()
{
    for (int round = 0; round < 2; round++)
    {
        for (const SituationTip& candidate : situation_tips())
        {
            if (candidate.applies(situation_) && candidate.tip.id != tip_.id && asked_tips_.insert(candidate.tip.id).second)
                return _say(candidate.tip, true);
        }
        for (const Tip& tip : other_tips())
        {
            if (tip.id != tip_.id && asked_tips_.insert(tip.id).second)
                return _say(tip, true);
        }
        asked_tips_.clear();  // it gave all of them: again from the first one
    }
}

void Assistant::close()
{
    if (!tip_.text.empty())
        free_time_ = situation_.now + WAIT;
    tip_ = Tip();
    shrunk_time_ = -1;
}

}  // namespace mujoco_stage

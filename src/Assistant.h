/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include "mujoco_stage/Simulator.h"

#include <map>
#include <set>
#include <string>

namespace mujoco_stage
{

/**
 * @brief The Assistant class decides what the assistant of the GUI says, and when. The GUI draws it (MujocoGui::_assistant()).
 *
 * On its own, it only gives a tip that is about what the user is doing, once in its life, and never two in a row. It explains the
 * errors that it knows each time that they happen. The other tips are for those who ask for them (next()).
 *
 * What nobody asked for shrinks to a small cloud when there was time to read it (is_shrunk()), and stays there until the user opens
 * it, or it is not about what they are doing any more. What they open, or ask for, is closed when there was time to read it, so nobody
 * needs to close anything. There is only one: an error, or a message of the
 * program (say()), replaces a tip.
 *
 * It sleeps when the mouse is not near it for a while, or nobody uses the window (is_asleep()). What it says wakes it up. While nobody
 * uses the window, it gives no tips.
 */
class Assistant
{
public:
    /// The drawings of resources/assistant.rgba (see tools/assistant/assistant.py). NEWTON is for what is about physics
    using CAPPY = Simulator::CAPPY;

    /// What the user is doing, in a frame
    struct Situation
    {
        double now = 0;             // seconds, of a clock that never stops
        bool busy = false;          // do not interrupt: something is dragged, written, asked or recorded
        bool reading = false;       // the mouse is over what it says
        double idle = 0;            // seconds without the mouse and the keyboard
        double away = 0;            // seconds without the mouse near the assistant
        bool running = false;
        bool replaying = false;
        double simulation_time = 0;
        double real_time_factor = 1;
        int bodies = 0;             // without the world
        int added = 0;              // in the GUI
        int sensors = 0;
        bool moves_camera = false;  // the user already rotated it, and moved it, with the mouse
        bool plots = false;         // the Plots panel is open
        bool selected = false;      // a body
        bool selected_moves = false;  // it has joints, or its parents do
        bool selected_fixed = false;  // it could move if the user changed its type
        bool modified = false;      // there are changes that are not saved
        bool realistic_available = false;  // the view mode REALISTIC, and it is not the current one
        bool without_menagerie = false;    // mujoco_menagerie could be in the Library panel, and it is not
        bool without_more_assets = false;  // nor mujoco_stage_assets
    };

    struct Tip
    {
        std::string id;
        std::string text;
        CAPPY cappy = CAPPY::TIPS;
        std::string link = {};  // a web page about it, and its text
        std::string link_text = {};
        bool is_warning = false;    // an error, or a warning
    };

    static constexpr double FIRST_WAIT = 3;    // seconds until the first tip, and from one to the next
    static constexpr double WAIT = 45;
    static constexpr double SLEEP = 120;       // seconds without the mouse and the keyboard until it sleeps
    static constexpr double AWAY = 60;         // or without the mouse near it, since it spoke
    static constexpr double COFFEE = 25;       // when it says nothing: seconds with its coffee, and then as somebody else
    static constexpr double DISGUISE = 20;
    static double reading_time(const std::string& text);  // seconds until it shrinks, or is closed

    /// The tips that it already gave, e.g., in other programs. It does not give them again, unless the user asks for them
    void set_seen(const std::set<std::string>& tips) { seen_ = tips; }
    const std::set<std::string>& seen() const { return seen_; }
    void update(const Situation& situation);  // each frame
    /// An error or a warning. It says something only if it can explain it
    void explain(const std::string& error);
    void say(const std::string& text, const CAPPY& cappy, const bool& is_warning);  // a message of the program
    void click();  // on it: opens the tip if it is shrunk, or asks for another one
    void next();   // the user asks for a tip: the first ones are about what they are doing
    void close();
    const Tip& tip() const { return tip_; }  // without a text: it says nothing
    double tip_time() const { return tip_time_; }  // when it began (Situation::now)
    bool is_shrunk() const { return shrunk_time_ >= 0; }
    double shrunk_time() const { return shrunk_time_; }  // when it shrank
    bool is_asleep() const;
    /// The drawing while it says nothing at an instant (Situation::now), and since when: with its coffee, and each time as another scientist
    /// or composer. Not those that mean something, as WARNING
    static CAPPY quiet_cappy(const double& now, double& since);

private:
    Situation situation_;
    Tip tip_;
    bool asked_ = false;            // the user asked for tip_
    double tip_time_ = 0;
    double read_since_ = 0;         // the time to read it begins again when the mouse leaves it
    double shrunk_time_ = -1;       // -1: it is open
    double free_time_ = -1;         // it is quiet until then
    double spoke_time_ = 0;         // the last time that what it says was open
    std::map<std::string, double> since_;  // when the situation of each tip began
    std::map<std::string, double> explained_;  // when each error was
    std::set<std::string> seen_;    // given on its own
    std::set<std::string> asked_tips_;  // those already given in this round

    void _say(const Tip& tip, const bool& asked);
};

}  // namespace mujoco_stage

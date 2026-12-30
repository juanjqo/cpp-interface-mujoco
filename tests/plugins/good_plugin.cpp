/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// A plugin that is a library, for the tests of load_plugin(): it says what it does in the text "plugin"
#include <mujoco_stage/Plugin.h>
#include <stdexcept>
#include <string>

namespace test_plugins
{

class GoodPlugin : public mujoco_stage::Plugin
{
public:
    GoodPlugin() { add_number_setting("gain", 50.0, 0, 500, "It does nothing"); }
    void setting_changed(mujoco_stage::Simulator& sim, const std::string& name) override
    {
        if (get_setting(name).as_double() == 13)
            throw std::runtime_error("bad luck");  // it crosses from one library to the other
        sim.set_text("plugin", name);
    }
    void start(mujoco_stage::Simulator& sim) override
    {
        if (sim.get_joint_names().empty())
            throw std::runtime_error("There are no joints");
        sim.set_text("plugin", "started");
    }
    void stop(mujoco_stage::Simulator& sim) override { sim.set_text("plugin", "stopped after " + std::to_string(steps_)); }
    void model_changed(mujoco_stage::Simulator& sim) override { sim.set_text("plugin", "changed"); }
    bool has_before_step() const override { return true; }
    void before_step(mujoco_stage::Simulator&) override { steps_++; }

private:
    int steps_ = 0;
};

}

MUJOCO_STAGE_PLUGIN(test_plugins::GoodPlugin)

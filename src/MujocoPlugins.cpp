/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "MujocoPlugins.h"
#include <cstdio>
#include <mutex>
#include "plugin/actuator/pid.h"
#include "plugin/sdf/bolt.h"
#include "plugin/sdf/bowl.h"
#include "plugin/sdf/gear.h"
#include "plugin/sdf/nut.h"
#include "plugin/sdf/torus.h"
#include "plugin/sensor/touch_grid.h"

namespace mujoco_stage
{

void register_mujoco_plugins()
{
    struct Own
    {
        const char* name;
        void (*add)();
    };
    static constexpr Own OWN[] = {{"mujoco.pid", mujoco::plugin::actuator::Pid::RegisterPlugin},
                                  {"mujoco.sensor.touch_grid", mujoco::plugin::sensor::TouchGrid::RegisterPlugin},
                                  {"mujoco.sdf.bolt", mujoco::plugin::sdf::Bolt::RegisterPlugin},
                                  {"mujoco.sdf.bowl", mujoco::plugin::sdf::Bowl::RegisterPlugin},
                                  {"mujoco.sdf.gear", mujoco::plugin::sdf::Gear::RegisterPlugin},
                                  {"mujoco.sdf.nut", mujoco::plugin::sdf::Nut::RegisterPlugin},
                                  {"mujoco.sdf.torus", mujoco::plugin::sdf::Torus::RegisterPlugin}};
    static std::mutex mutex;
    const std::lock_guard<std::mutex> lock(mutex);
    for (const Own& own : OWN)
        if (!mjp_getPlugin(own.name, nullptr))  // MuJoCo ends the program if there are two with the same name
            own.add();
}

std::vector<std::string> mujoco_plugin_names()
{
    std::vector<std::string> names;
    for (int i = 0; i < mjp_pluginCount(); i++)
        if (const mjpPlugin* plugin = mjp_getPluginAtSlot(i))
            names.emplace_back(plugin->name);
    return names;
}

mjSpec* parse_xml(const char* file, const mjVFS* vfs, char* error, const int& error_size)
{
    const auto lacks_plugin = [&]() {
        const std::string text = error;
        return text.find("plugin ") != std::string::npos && text.find(" not found") != std::string::npos;
    };
    mjSpec* spec = mj_parseXML(file, vfs, error, error_size);
    if (spec || !lacks_plugin())
        return spec;
    register_mujoco_plugins();
    spec = mj_parseXML(file, vfs, error, error_size);
    if (!spec && lacks_plugin())
    {
        const std::string text = std::string(error) + "\nLoad the library of that plugin of MuJoCo first, with load_mujoco_plugins() or in the "
                                 "menu Plugins of the editor.";
        std::snprintf(error, static_cast<std::size_t>(error_size), "%s", text.c_str());
    }
    return spec;
}

}  // namespace mujoco_stage

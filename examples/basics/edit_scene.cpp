/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Change the scene while it runs. It is in the web page, in Basic examples

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>

using DQ_robotics::E_;
using DQ_robotics::i_;
using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    scene.add_asset("table", "table");

    mujoco_stage::Simulator sim;
    sim.load_model(scene.build());

    int cycle = 0, count = 0;
    sim.run(500, [&]()
    {
        // A new box per second, until there are 10
        if (++cycle % 500 != 0 || count == 10)
            return;
        sim.edit_scene([&](SceneBuilder& edited)
        {
            const auto pose = 1 + 0.5*E_*(0.01*(count % 2)*i_ + 1.5*k_);
            edited.add_box("box_" + std::to_string(count), pose,
                           {0.05, 0.05, 0.02}, SceneBuilder::BODY::FREE,
                           {0.1*count, 0.5, 1, 1});
        });
        count++;
    });
}

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Simulate step by step, without a window. It is in the web page, in Basic examples

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>
#include <iostream>

using DQ_robotics::E_;
using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    scene.add_sphere("ball", 1 + 0.5*E_*(1*k_), 0.05,
                     SceneBuilder::BODY::FREE);

    Simulator sim(Simulator::DISPLAY::HEADLESS);
    sim.load_model(scene.build());
    while (sim.get_contacts("ball").empty())
        sim.trigger_next_simulation_step();  // as fast as the computer can
    std::cout << "The ball touches the floor after "
              << sim.get_simulation_time() << " s" << std::endl;
}

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Record a simulation, and see it again. It is in the web page, in Basic examples

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>

using DQ_robotics::E_;
using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    scene.add_asset("chair", "chair", 1 + 0.5*E_*(1*k_));  // it falls from 1 m

    Simulator sim(Simulator::DISPLAY::HEADLESS);
    sim.load_model(scene.build());
    sim.start_state_recording("chair.mjrec");
    while (sim.get_simulation_time() < 2)
        sim.trigger_next_simulation_step();
    sim.stop_state_recording();

    Simulator replay;
    replay.load_state_recording("chair.mjrec");
    replay.set_replay_speed(0.25);  // in slow motion
    replay.run(60, [] {});
}

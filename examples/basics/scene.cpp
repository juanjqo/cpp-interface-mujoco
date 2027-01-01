/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Build a scene in the code. It is in the web page, in Basic examples

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>

using DQ_robotics::E_;
using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    scene.add_asset("table", "table");
    // A red ball with a radius of 5 cm, 1.5 m above the floor.
    // FREE: the physics moves it, so it falls
    scene.add_sphere("ball", 1 + 0.5*E_*(1.5*k_), 0.05,
                     SceneBuilder::BODY::FREE, {1, 0, 0, 1});

    mujoco_stage::Simulator sim;
    sim.load_model(scene.build());
    sim.run(500, [] {});
}

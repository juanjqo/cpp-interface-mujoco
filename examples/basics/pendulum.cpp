/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Join a body to the world. It is in the web page, in Basic examples

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>

using DQ_robotics::E_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    // 60 cm long, 1 m above the floor
    scene.add_capsule("rod", 1 + 0.5*E_*(1*k_), 0.02, 0.3);
    // It turns about the y axis, at its upper end
    scene.add_joint("pivot", "rod", SceneBuilder::JOINT::HINGE,
                    0.3*k_, j_);

    mujoco_stage::Simulator sim;
    sim.load_model(scene.build());
    // It starts at 1 rad
    sim.set_joint_positions({"pivot"}, Eigen::VectorXd::Constant(1, 1.0));
    sim.run(500, [] {});
}

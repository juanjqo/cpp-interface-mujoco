/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Read a sensor. It is in the web page, in Basic examples

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>

using DQ_robotics::DQ;
using DQ_robotics::E_;
using DQ_robotics::j_;
using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    scene.add_capsule("rod", 1 + 0.5*E_*(1*k_), 0.02, 0.3);
    scene.add_joint("pivot", "rod", SceneBuilder::JOINT::HINGE,
                    0.3*k_, j_);
    // At the lower end of the pendulum
    scene.add_imu("imu", 1 - 0.5*E_*(0.3*k_), "rod");

    mujoco_stage::Simulator sim;
    sim.load_model(scene.build());
    sim.set_joint_positions({"pivot"}, Eigen::VectorXd::Constant(1, 1.0));

    sim.run(500, [&]()
    {
        // A pure quaternion, in rad/s
        const DQ w = sim.get_imu_angular_velocity("imu");
        sim.plot("angular velocity", w.vec3());  // in the Plots panel
    });
}

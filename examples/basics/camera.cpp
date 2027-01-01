/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// See what a camera sees. It is in the web page, in Basic examples

#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>
#include <iostream>

using DQ_robotics::i_;
using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    scene.add_asset("chair", "chair");
    // From a point, towards another one
    scene.add_camera("camera", SceneBuilder::look_at(2*i_ + 1.5*k_, 0.4*k_));

    mujoco_stage::Simulator sim;
    sim.load_model(scene.build());
    sim.start_camera("camera", 30);  // 30 images per second
    // A window in the GUI, only to see them
    sim.set_camera_window("camera", true);

    int cycle = 0;
    sim.run(30, [&]()
    {
        if (++cycle % 30 != 0)  // it prints once per second
            return;
        // image.rgb has its pixels
        const auto image = sim.get_camera_image("camera");
        std::cout << image.width << "x" << image.height
                  << ", image " << image.count << std::endl;
    });
}

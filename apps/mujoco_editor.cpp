/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

// An editor of MuJoCo models: opens a model in the window of the interface, to add sites, sensors, cameras and objects,
// place them and save it.
//
//   mujoco_editor [model.xml | recording.mjrec]
//
// It also replays the recordings of DQ_MujocoInterface::start_state_recording().

#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h>
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h>
#include <chrono>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>

using namespace DQ_robotics_extensions;

int main(int argc, char** argv)
{
    const std::string file = argc > 1 ? argv[1] : "";
    if (argc > 2 || file == "-h" || file == "--help")
    {
        std::cout << "Usage: mujoco_editor [model.xml | recording.mjrec]\n"
                  << "Edit a MuJoCo model, or a new scene. Save it with File > Save (Ctrl+S).\n"
                  << "Or replay the recording of a simulation." << std::endl;
        return argc > 2 ? 1 : 0;
    }
    try
    {
        DQ_MujocoInterface mi(DQ_MujocoInterface::RENDERING::WINDOW, "mujoco_editor");
        mi.set_editor_enabled(true);
        if (file.empty())
        {
            DQ_MujocoSceneBuilder scene("scene");
            scene.add_floor();
            mi.load_model(scene.build());
        }
        else if (std::filesystem::path(file).extension() == ".mjrec")
            mi.load_state_recording(file);
        else
            mi.load_model(file);
        // The simulation is paused, so that the model is edited as it starts: play it to try it, and reset it
        while (!mi.should_close_window())
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    catch (const std::exception& e)
    {
        std::cerr << "mujoco_editor: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// An editor of MuJoCo models: opens a model in the window of the simulator, to add sites, sensors, cameras and objects,
// place them and save it.
//
//   mujoco_stage_editor [model.xml | recording.mjrec]
//
// It also replays the recordings of Simulator::start_state_recording().

#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/SceneBuilder.h>
#ifdef HAS_GENERIC_ROBOTS
#include <mujoco_stage/robots/GenericDifferentialRobot.h>
#include <mujoco_stage/robots/GenericHumanoidRobot.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>
#include <mujoco_stage/robots/GenericQuadrupedRobot.h>
#endif
#ifdef IS_MACOS_APP
#include "macos/opened_files.h"
#endif
#include <chrono>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

using namespace mujoco_stage;

/// Where the recent files and the favorite folders are kept, in the folder of the user for that. Empty if there is none.
static std::string history_file()
{
    auto folder_of = [](const char* variable) {
        const char* value = std::getenv(variable);
        return std::filesystem::path(value ? value : "");
    };
#if defined(_WIN32)
    std::filesystem::path folder = folder_of("APPDATA");
#elif defined(__APPLE__)
    std::filesystem::path folder = folder_of("HOME");
    if (!folder.empty())
        folder /= "Library/Application Support";
#else
    std::filesystem::path folder = folder_of("XDG_CONFIG_HOME");
    if (folder.empty() && !folder_of("HOME").empty())
        folder = folder_of("HOME") / ".config";
#endif
    if (folder.empty())
        return "";
    const std::filesystem::path file = folder / "mujoco_stage_editor" / "files.txt";
    // The first time, it takes those of its previous name (until 2.0), mujoco_editor
    const std::filesystem::path previous = folder / "mujoco_editor" / "files.txt";
    std::error_code error;
    if (!std::filesystem::exists(file, error) && std::filesystem::exists(previous, error))
    {
        std::filesystem::create_directories(file.parent_path(), error);
        std::filesystem::copy_file(previous, file, error);
    }
    return file.string();
}

static void load_new_scene(Simulator& sim)
{
    SceneBuilder scene("scene");
    scene.add_floor();
    sim.load_model(scene.build());
}

#ifdef IS_MACOS_APP
/// The Finder starts the app in other conditions than a terminal
static void prepare_macos_app()
{
    listen_to_opened_files();
    // ffmpeg, for the videos: the PATH of the apps does not have the folders of Homebrew
    const char* path = std::getenv("PATH");
    setenv("PATH", (std::string(path ? path : "/usr/bin:/bin") + ":/opt/homebrew/bin:/usr/local/bin").c_str(), 1);
}

/// It starts in the root folder, and GLFW changes to a folder of the app: files are saved in that of the user instead
static void go_to_home()
{
    std::error_code error;
    if (const char* home = std::getenv("HOME"))
        std::filesystem::current_path(home, error);
}
#endif

int main(int argc, char** argv)
{
    const std::string file = argc > 1 ? argv[1] : "";
    if (argc > 2 || file == "-h" || file == "--help")
    {
        std::cout << "Usage: mujoco_stage_editor [model.xml | recording.mjrec]\n"
                  << "Edit a MuJoCo model, or a new scene. Save it with File > Save (Ctrl+S).\n"
                  << "Or replay the recording of a simulation." << std::endl;
        return argc > 2 ? 1 : 0;
    }
    try
    {
#ifdef IS_MACOS_APP
        prepare_macos_app();
#endif
        Simulator sim(Simulator::DISPLAY::WINDOW, "mujoco_stage_editor");
        sim.set_editor_enabled(true);
        sim.set_center_of_mass_size(Simulator::MARKER_SIZE_MODE::AUTO, 0.6);
        sim.set_ground_projection_size(Simulator::MARKER_SIZE_MODE::AUTO, 0.85);
        sim.set_window_maximized(true);
        sim.set_floor_mode(Simulator::FLOOR_MODE::GRID);  // the first time. The next line brings the one that was chosen in the window
        sim.set_file_history(history_file());
#ifdef HAS_GENERIC_ROBOTS
        sim.add_library_robot("Generic manipulator", robots::GenericManipulatorRobot::description(), "An arm with 6 joints");
        sim.add_library_robot("Generic quadruped", robots::GenericQuadrupedRobot::description(), "Four legs with 2 joints each");
        sim.add_library_robot("Generic humanoid", robots::GenericHumanoidRobot::description(), "29 joints, as those of the Unitree G1");
        sim.add_library_robot("Generic differential", robots::GenericDifferentialRobot::description(), "A mobile base with two wheels");
#endif
        if (file.empty())
            load_new_scene(sim);
        else
        {
            try
            {
                if (std::filesystem::path(file).extension() == ".mjrec")
                    sim.load_state_recording(file);
                else
                    sim.load_model(file);
            }
            catch (const std::exception& e)
            {
                // There is no terminal if it was opened from the desktop: the window tries it again, and says why it cannot
                std::cerr << "mujoco_stage_editor: " << e.what() << std::endl;
                load_new_scene(sim);
                sim.open_file(file);
            }
        }
        // The simulation is paused, so that the model is edited as it starts: play it to try it, and reset it
#ifdef IS_MACOS_APP
        go_to_home();
#endif
        while (!sim.should_close_window())
        {
#ifdef IS_MACOS_APP
            if (const std::vector<std::string> files = take_opened_files(); !files.empty())
                sim.open_file(files.back());
#endif
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "mujoco_stage_editor: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}

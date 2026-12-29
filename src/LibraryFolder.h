/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the models of the folders of the Library panel (Simulator::add_library_folder()).

#pragma once
#include <atomic>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief A model of a folder of the library: a file, and its variants (e.g., panda.xml and panda_nohand.xml).
 */
struct LibraryModel
{
    std::string name;                // of its file, or of its folder if that says more (e.g., for robot.xml)
    std::vector<std::string> files;  // their absolute paths. The first one is the model, and the others are its variants
};

/**
 * @brief find_library_models finds the models (MJCF) that are in a folder, also inside its folders, in the order of their paths.
 *
 * As in MuJoCo Menagerie, a folder can have several files about a robot. Those without bodies (e.g., the actuators that
 * another file includes) are left out, and also those named scene*, if there are others: they are the same robot with a floor.
 * It only reads the files: a model that is found may not be valid.
 * @param stop The search ends when it is true.
 * @throws std::runtime_error If the folder cannot be read
 */
std::vector<LibraryModel> find_library_models(const std::string& folder, const std::atomic<bool>& stop);

/**
 * @brief is_environment_file returns whether a model is an environment, by the name of its file: environment_*.xml, as those of the
 *        assets of the library. It is a complete place in one body, with its floor and its lights.
 */
bool is_environment_file(const std::string& file);

/**
 * @brief has_collection returns whether the folders of a library have a collection of models, e.g., mujoco_menagerie: it is one of
 *        them, or it is inside one of them, or the other way around.
 * @param name The name of its folder, which can have something after it, as in mujoco_menagerie-main.
 * @param content A path that is in it, which tells that it is that one if the user gave its folder another name.
 */
bool has_collection(const std::vector<std::string>& folders, const std::string& name, const std::string& content);

/// The name of an environment without its prefix: kitchen, for environment_kitchen. Other names stay as they are
std::string without_environment_prefix(const std::string& name);

}  // namespace mujoco_stage

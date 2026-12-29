/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): where the dialog of File > Save saves a file, and its new folders.

#pragma once
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>

namespace mujoco_stage
{

/**
 * @brief The file that the dialog saves
 * @param folder The one that the dialog shows
 * @param selected The folder selected in the list, with one click (empty: none). The file is saved there.
 * @param name What was written as the name, which can also be a path
 */
inline std::filesystem::path file_to_save(const std::string& folder, const std::string& selected, const std::string& name)
{
    return std::filesystem::path(selected.empty() ? folder : selected) / name;
}

/**
 * @brief Make a folder in another one
 * @return Its path
 * @throws std::runtime_error With a message for the user, if the name is not that of a folder, or if it cannot be made
 */
inline std::string make_folder(const std::string& folder, const std::string& name)
{
    const std::filesystem::path path(name);
    if (name.find_first_not_of(" ") == std::string::npos || name == "." || name == ".." || path != path.filename())
        throw std::runtime_error("Write only the name of the folder");
    const std::filesystem::path made = std::filesystem::path(folder) / path;
    std::error_code error;
    if (std::filesystem::exists(made, error))
        throw std::runtime_error(name + " already exists");
    if (!std::filesystem::create_directory(made, error) || error)
        throw std::runtime_error("It cannot be made: " + error.message());
    return made.string();
}

}  // namespace mujoco_stage

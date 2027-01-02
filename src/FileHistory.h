/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#pragma once
#include "mujoco_stage/Simulator.h"
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The FileHistory class keeps the files that were opened or saved, and the favorite folders, for the File menu and
 *        its dialog, the folders of the Library panel, the plugins, and what the assistant remembers. They are kept in a file only if set_file() is called.
 *
 * All its functions can be called from any thread. No other lock is taken while its mutex is held.
 */
class FileHistory
{
public:
    static constexpr std::size_t MAX_RECENT = 12;  // the oldest ones are forgotten

    /// Reads the file, if it exists, and writes the changes there. If it cannot be written, they are only in memory.
    void set_file(const std::string& file);

    void add_recent(const std::string& file);  // the first one of the list
    void clear_recent();
    void add_recent_plugin(const std::string& file);
    void clear_recent_plugins();
    void set_favorite(const std::string& folder, const bool& flag);
    void set_library_folder(const std::string& folder, const bool& flag);

    std::vector<std::string> recent() const;
    std::vector<std::string> recent_plugins() const;
    std::vector<std::string> favorites() const;
    std::vector<std::string> library_folders() const;
    using Floor = Simulator::FLOOR_MODE;
    // The floor chosen in the editor. Empty: the one that suits each model
    void set_floor(const std::optional<Floor>& floor);
    std::optional<Floor> floor() const;

    // The assistant of the GUI: the tips that it already gave, and whether the user wants it
    void add_tip(const std::string& id);
    std::set<std::string> tips() const;
    void set_assistant(const bool& flag);
    bool assistant() const;

    static std::string absolute_path(const std::string& path);  // as those of the lists

private:
    mutable std::mutex mutex_;
    std::string file_;
    std::vector<std::string> recent_, plugins_, favorites_, library_;
    std::set<std::string> tips_;
    std::optional<Floor> floor_;
    bool assistant_ = true;

    void _read();
    void _write() const;
    void _add_recent(std::vector<std::string>& files, const std::string& file);
    void _clear(std::vector<std::string>& files);
    void _set_folder(std::vector<std::string>& folders, const std::string& folder, const bool& flag);
};

}  // namespace mujoco_stage

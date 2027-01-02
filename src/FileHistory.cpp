/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/


#include "FileHistory.h"
#include <algorithm>
#include <filesystem>
#include <fstream>

namespace mujoco_stage
{

namespace
{
const std::string RECENT = "recent ";      // the beginning of the lines of the file
const std::string FAVORITE = "favorite ";
const std::string LIBRARY = "library ";
const std::string TIP = "tip ";
const std::string PLUGIN = "plugin ";
const std::string MUJOCO_FLOOR = "floor mujoco";
const std::string GRID_FLOOR = "floor grid";
const std::string NO_FLOOR = "floor off";
const std::string NO_ASSISTANT = "assistant off";  // all the line
}  // namespace

std::string FileHistory::absolute_path(const std::string& path)
{
    std::error_code error;
    std::filesystem::path absolute = std::filesystem::absolute(path, error).lexically_normal();
    if (!absolute.has_filename() && absolute.has_relative_path())
        absolute = absolute.parent_path();  // without the last /
    return absolute.string();
}

void FileHistory::set_file(const std::string& file)
{
    std::lock_guard<std::mutex> lock(mutex_);
    file_ = file.empty() ? "" : absolute_path(file);
    _read();
}

void FileHistory::add_recent(const std::string& file)
{
    _add_recent(recent_, file);
}

void FileHistory::add_recent_plugin(const std::string& file)
{
    _add_recent(plugins_, file);
}

void FileHistory::_add_recent(std::vector<std::string>& files, const std::string& file)
{
    const std::string path = absolute_path(file);
    if (path.find('\n') != std::string::npos)
        return;  // the file has one per line
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    std::erase(files, path);
    files.insert(files.begin(), path);
    if (files.size() > MAX_RECENT)
        files.resize(MAX_RECENT);
    _write();
}

void FileHistory::clear_recent()
{
    _clear(recent_);
}

void FileHistory::clear_recent_plugins()
{
    _clear(plugins_);
}

void FileHistory::_clear(std::vector<std::string>& files)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    files.clear();
    _write();
}

void FileHistory::set_favorite(const std::string& folder, const bool& flag)
{
    _set_folder(favorites_, folder, flag);
}

void FileHistory::set_library_folder(const std::string& folder, const bool& flag)
{
    _set_folder(library_, folder, flag);
}

void FileHistory::_set_folder(std::vector<std::string>& folders, const std::string& folder, const bool& flag)
{
    const std::string path = absolute_path(folder);
    if (path.find('\n') != std::string::npos)
        return;
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    const auto it = std::find(folders.begin(), folders.end(), path);
    if (flag && it == folders.end())
        folders.push_back(path);
    else if (!flag && it != folders.end())
        folders.erase(it);
    _write();
}

std::vector<std::string> FileHistory::recent() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return recent_;
}

std::vector<std::string> FileHistory::recent_plugins() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return plugins_;
}

std::vector<std::string> FileHistory::favorites() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return favorites_;
}

std::vector<std::string> FileHistory::library_folders() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return library_;
}

void FileHistory::add_tip(const std::string& id)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    if (tips_.insert(id).second)
        _write();
}

std::set<std::string> FileHistory::tips() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return tips_;
}

void FileHistory::set_floor(const std::optional<Floor>& floor)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    if (floor_ == floor)
        return;
    floor_ = floor;
    _write();
}

std::optional<FileHistory::Floor> FileHistory::floor() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return floor_;
}

void FileHistory::set_assistant(const bool& flag)
{
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    if (assistant_ == flag)
        return;
    assistant_ = flag;
    _write();
}

bool FileHistory::assistant() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return assistant_;
}

/**
 * @brief _read reads the file before each change, since another program can have changed it (e.g., two editors).
 */
void FileHistory::_read()
{
    if (file_.empty())
        return;
    std::ifstream in(file_, std::ios::binary);
    if (!in)
        return;
    recent_.clear();
    plugins_.clear();
    favorites_.clear();
    library_.clear();
    tips_.clear();
    floor_.reset();
    assistant_ = true;
    for (std::string line; std::getline(in, line);)
    {
        if (line.rfind(RECENT, 0) == 0 && recent_.size() < MAX_RECENT)
            recent_.push_back(line.substr(RECENT.size()));
        else if (line.rfind(PLUGIN, 0) == 0 && plugins_.size() < MAX_RECENT)
            plugins_.push_back(line.substr(PLUGIN.size()));
        else if (line.rfind(FAVORITE, 0) == 0)
            favorites_.push_back(line.substr(FAVORITE.size()));
        else if (line.rfind(LIBRARY, 0) == 0)
            library_.push_back(line.substr(LIBRARY.size()));
        else if (line.rfind(TIP, 0) == 0)
            tips_.insert(line.substr(TIP.size()));
        else if (line == MUJOCO_FLOOR)
            floor_ = Floor::MUJOCO;
        else if (line == GRID_FLOOR)
            floor_ = Floor::GRID;
        else if (line == NO_FLOOR)
            floor_ = Floor::OFF;
        else if (line == NO_ASSISTANT)
            assistant_ = false;
    }
}

void FileHistory::_write() const
{
    if (file_.empty())
        return;
    std::error_code error;
    const std::filesystem::path path(file_);
    std::filesystem::create_directories(path.parent_path(), error);
    // At once, so that the previous file is not lost if it cannot be completed
    const std::string unfinished = file_ + ".part";
    std::ofstream out(unfinished, std::ios::binary);
    for (const std::string& file : recent_)
        out << RECENT << file << "\n";
    for (const std::string& file : plugins_)
        out << PLUGIN << file << "\n";
    for (const std::string& folder : favorites_)
        out << FAVORITE << folder << "\n";
    for (const std::string& folder : library_)
        out << LIBRARY << folder << "\n";
    for (const std::string& tip : tips_)
        out << TIP << tip << "\n";
    if (floor_)
        out << (floor_ == Floor::MUJOCO ? MUJOCO_FLOOR : floor_ == Floor::GRID ? GRID_FLOOR : NO_FLOOR) << "\n";
    if (!assistant_)
        out << NO_ASSISTANT << "\n";
    out.close();
    if (out)
        std::filesystem::rename(unfinished, path, error);
    if (!out || error)
        std::filesystem::remove(unfinished, error);
}

}  // namespace mujoco_stage

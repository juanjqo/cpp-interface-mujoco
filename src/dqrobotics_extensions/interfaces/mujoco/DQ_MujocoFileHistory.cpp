/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/


#include "DQ_MujocoFileHistory.h"
#include <algorithm>
#include <filesystem>
#include <fstream>

namespace DQ_robotics_extensions
{

namespace
{
const std::string RECENT = "recent ";      // the beginning of the lines of the file
const std::string FAVORITE = "favorite ";

std::string absolute_path(const std::string& path)
{
    std::error_code error;
    std::filesystem::path absolute = std::filesystem::absolute(path, error).lexically_normal();
    if (!absolute.has_filename() && absolute.has_relative_path())
        absolute = absolute.parent_path();  // without the last /
    return absolute.string();
}
}  // namespace

void FileHistory::set_file(const std::string& file)
{
    std::lock_guard<std::mutex> lock(mutex_);
    file_ = file.empty() ? "" : absolute_path(file);
    _read();
}

void FileHistory::add_recent(const std::string& file)
{
    const std::string path = absolute_path(file);
    if (path.find('\n') != std::string::npos)
        return;  // the file has one per line
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    std::erase(recent_, path);
    recent_.insert(recent_.begin(), path);
    if (recent_.size() > MAX_RECENT)
        recent_.resize(MAX_RECENT);
    _write();
}

void FileHistory::clear_recent()
{
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    recent_.clear();
    _write();
}

void FileHistory::set_favorite(const std::string& folder, const bool& flag)
{
    const std::string path = absolute_path(folder);
    if (path.find('\n') != std::string::npos)
        return;
    std::lock_guard<std::mutex> lock(mutex_);
    _read();
    const auto it = std::find(favorites_.begin(), favorites_.end(), path);
    if (flag && it == favorites_.end())
        favorites_.push_back(path);
    else if (!flag && it != favorites_.end())
        favorites_.erase(it);
    _write();
}

std::vector<std::string> FileHistory::recent() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return recent_;
}

std::vector<std::string> FileHistory::favorites() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return favorites_;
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
    favorites_.clear();
    for (std::string line; std::getline(in, line);)
    {
        if (line.rfind(RECENT, 0) == 0 && recent_.size() < MAX_RECENT)
            recent_.push_back(line.substr(RECENT.size()));
        else if (line.rfind(FAVORITE, 0) == 0)
            favorites_.push_back(line.substr(FAVORITE.size()));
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
    for (const std::string& folder : favorites_)
        out << FAVORITE << folder << "\n";
    out.close();
    if (out)
        std::filesystem::rename(unfinished, path, error);
    if (!out || error)
        std::filesystem::remove(unfinished, error);
}

}  // namespace DQ_robotics_extensions

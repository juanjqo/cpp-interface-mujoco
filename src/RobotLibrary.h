/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the robots of the Library panel (Simulator::add_library_robot()).

#pragma once
#include <mujoco_stage/RobotDescription.h>
#include <algorithm>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The RobotLibrary class keeps the robots that the program adds to the Library panel.
 *
 * All its functions can be called from any thread. No other lock is taken while its mutex is held.
 */
class RobotLibrary
{
public:
    struct Robot
    {
        std::string name, description;
        std::shared_ptr<const RobotDescription> robot;
        int id;  // another one if the robot is replaced
    };

    void add(const std::string& name, const RobotDescription& robot, const std::string& description)
    {
        Robot added{name, description, std::make_shared<const RobotDescription>(robot), 0};
        std::lock_guard<std::mutex> lock(mutex_);
        added.id = ++last_id_;
        const auto it = _find(name);
        if (it != robots_.end())
            *it = std::move(added);
        else
            robots_.push_back(std::move(added));
        version_++;
    }

    void remove(const std::string& name)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (const auto it = _find(name); it != robots_.end())
        {
            robots_.erase(it);
            version_++;
        }
    }

    std::vector<Robot> robots() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return robots_;
    }

    /// Changes with the robots
    int version() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return version_;
    }

private:
    mutable std::mutex mutex_;
    std::vector<Robot> robots_;
    int last_id_ = 0, version_ = 0;

    std::vector<Robot>::iterator _find(const std::string& name)
    {
        return std::find_if(robots_.begin(), robots_.end(), [&](const Robot& r) { return r.name == name; });
    }
};

}  // namespace mujoco_stage

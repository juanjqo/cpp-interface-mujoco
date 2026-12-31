/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the layers of what is only drawn (set_layer(), set_layer_visible(), ...).

#pragma once
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief Layers has the names of the layers, and which ones are shown. Each element has the name of its own layer. From any
 *        thread: nothing else is locked while its mutex is.
 */
class Layers
{
public:
    static constexpr const char* DEFAULT = "default";  // that of the elements at first. It always exists
    static constexpr const char* SENSORS = "sensors";  // that of the sensors at first. It exists if one of them is in it
    static constexpr const char* MEASUREMENTS = "measurements";  // that of the measured distances at first, the same

    bool add(const std::string& layer)  // false if it exists: it stays as it is
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return visible_.try_emplace(layer, true).second;
    }
    bool exists(const std::string& layer) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return visible_.count(layer) > 0;
    }
    bool set_visible(const std::string& layer, const bool& flag)  // false if it does not exist
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = visible_.find(layer);
        if (it == visible_.end())
            return false;
        it->second = flag;
        if (is_replay_)
            chosen_[layer] = flag;
        return true;
    }
    bool is_visible(const std::string& layer) const  // also if it does not exist
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = visible_.find(layer);
        return it == visible_.end() || it->second;
    }
    void remove(const std::string& layer)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        visible_.erase(layer);  // not from chosen_: before an instant of a recording, it may not exist yet
    }

    // In the replay of a recording, which hides and shows the layers as they were. What is chosen meanwhile with set_visible() has
    // priority until its end, e.g., to see what was hidden in the simulation
    void set_replay(const bool& flag)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        is_replay_ = flag;
        chosen_.clear();
    }
    void replay(const std::string& layer, const bool& flag)  // adds it if it does not exist
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = chosen_.find(layer);
        visible_[layer] = it == chosen_.end() ? flag : it->second;
    }
    std::vector<std::string> names() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<std::string> names;
        for (const auto& [name, visible] : visible_)
            names.push_back(name);
        return names;
    }

    std::map<std::string, bool> all() const  // and whether each one is shown
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return visible_;
    }

private:
    mutable std::mutex mutex_;
    std::map<std::string, bool> visible_{{DEFAULT, true}};
    bool is_replay_ = false;
    std::map<std::string, bool> chosen_;
};

}  // namespace mujoco_stage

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
        visible_.erase(layer);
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
};

}  // namespace mujoco_stage

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include <limits>
#include <string>
#include <variant>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The value of a setting of a plugin: true or false, an integer, a number or a text
 */
class PluginValue
{
public:
    enum class TYPE
    {
        BOOLEAN,
        INTEGER,
        NUMBER,
        TEXT
    };
    PluginValue(const bool& value = false);
    PluginValue(const int& value);
    PluginValue(const double& value);
    PluginValue(const char* value);
    PluginValue(const std::string& value);

    TYPE type() const;
    // They throw std::runtime_error if it is of another type
    bool as_bool() const;
    int as_int() const;
    double as_double() const;  ///< also of an integer
    std::string as_text() const;

    bool operator==(const PluginValue& other) const;
    bool operator!=(const PluginValue& other) const;

private:
    std::variant<bool, int, double, std::string> value_;  // in the order of TYPE
};

/**
 * @brief A setting of a plugin, which the user can change (see Plugin::add_setting())
 */
struct PluginSetting
{
    std::string name;
    PluginValue value;                 ///< the current one. Its type does not change
    std::string description;           ///< for the user
    double min = -std::numeric_limits<double>::infinity();  ///< of an integer or a number
    double max = std::numeric_limits<double>::infinity();
    std::vector<std::string> choices;  ///< the texts that it can have (empty: any)
    bool is_file = false;              ///< a text that is the path of a file. It may not exist
    std::vector<std::string> extensions;  ///< of the files that the window shows to choose one, e.g., ".csv" (empty: all)
};

}

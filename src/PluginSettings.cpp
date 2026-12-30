/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "PluginSettings.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <type_traits>

namespace mujoco_stage
{

//--------------------------------------------------------------------------------------------------
// The values
//--------------------------------------------------------------------------------------------------

namespace
{
const char* name_of(const PluginValue::TYPE& type)
{
    switch (type)
    {
    case PluginValue::TYPE::BOOLEAN: return "true or false";
    case PluginValue::TYPE::INTEGER: return "an integer";
    case PluginValue::TYPE::NUMBER:  return "a number";
    case PluginValue::TYPE::TEXT:    break;
    }
    return "a text";
}

// As the files have them, with any language of the system
std::string text_of_number(const double& number)
{
    std::string text;
    for (int digits = 6; digits <= std::numeric_limits<double>::max_digits10; digits++)
    {
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        stream.precision(digits);
        stream << number;
        text = stream.str();
        std::istringstream back(text);
        back.imbue(std::locale::classic());
        double read = 0;
        if (back >> read && read == number)
            break;  // the shortest one
    }
    return text;
}

template <typename T>
T get(const std::variant<bool, int, double, std::string>& value, const PluginValue::TYPE& type)
{
    if (const T* const same = std::get_if<T>(&value))
        return *same;
    throw std::runtime_error(std::string("The value of the setting is not ") + name_of(type) + ".");
}
}  // namespace

PluginValue::PluginValue(const bool& value) : value_(value) {}
PluginValue::PluginValue(const int& value) : value_(value) {}
PluginValue::PluginValue(const double& value) : value_(value) {}
PluginValue::PluginValue(const char* value) : value_(std::string(value ? value : "")) {}
PluginValue::PluginValue(const std::string& value) : value_(value) {}

PluginValue::TYPE PluginValue::type() const { return static_cast<TYPE>(value_.index()); }
bool PluginValue::as_bool() const { return get<bool>(value_, TYPE::BOOLEAN); }
int PluginValue::as_int() const { return get<int>(value_, TYPE::INTEGER); }
double PluginValue::as_double() const { return type() == TYPE::INTEGER ? as_int() : get<double>(value_, TYPE::NUMBER); }
std::string PluginValue::as_text() const { return get<std::string>(value_, TYPE::TEXT); }
bool PluginValue::operator==(const PluginValue& other) const { return value_ == other.value_; }
bool PluginValue::operator!=(const PluginValue& other) const { return !(*this == other); }

std::string text_of(const PluginValue& value)
{
    switch (value.type())
    {
    case PluginValue::TYPE::BOOLEAN: return value.as_bool() ? "true" : "false";
    case PluginValue::TYPE::INTEGER: return std::to_string(value.as_int());
    case PluginValue::TYPE::NUMBER:  return text_of_number(value.as_double());
    case PluginValue::TYPE::TEXT:    break;
    }
    return value.as_text();
}

PluginValue value_of(const std::string& text, const PluginValue::TYPE& type)
{
    using TYPE = PluginValue::TYPE;
    if (type == TYPE::TEXT)
        return text;
    if (type == TYPE::BOOLEAN && (text == "true" || text == "false"))
        return text == "true";
    std::istringstream stream(text);
    stream.imbue(std::locale::classic());
    int integer = 0;
    double number = 0;
    if (type == TYPE::INTEGER && stream >> integer && stream.peek() == std::istringstream::traits_type::eof())
        return integer;
    if (type == TYPE::NUMBER && stream >> number && stream.peek() == std::istringstream::traits_type::eof())
        return number;
    throw std::invalid_argument("\"" + text + "\" is not " + name_of(type));
}

PluginValue checked_value(const PluginSetting& setting, const PluginValue& value)
{
    using TYPE = PluginValue::TYPE;
    const TYPE type = setting.value.type();
    const bool to_number = type == TYPE::NUMBER && value.type() == TYPE::INTEGER;
    if (value.type() != type && !to_number)
        throw std::invalid_argument("\"" + setting.name + "\" is " + name_of(type) + ", not " + name_of(value.type()));
    if (type == TYPE::TEXT && !setting.choices.empty()
        && std::find(setting.choices.begin(), setting.choices.end(), value.as_text()) == setting.choices.end())
        throw std::invalid_argument("\"" + setting.name + "\" cannot be \"" + value.as_text() + "\"");
    if (type != TYPE::INTEGER && type != TYPE::NUMBER)
        return value;
    const double number = value.as_double();
    if (!std::isfinite(number))
        throw std::invalid_argument("\"" + setting.name + "\" must be a finite number");
    if (number < setting.min || number > setting.max)
        throw std::invalid_argument("\"" + setting.name + "\" cannot be " + text_of(value) + ": it goes from "
                                    + text_of_number(setting.min) + " to " + text_of_number(setting.max));
    return to_number ? PluginValue(number) : value;
}

//--------------------------------------------------------------------------------------------------
// The file
//--------------------------------------------------------------------------------------------------

namespace
{
const std::string PLUGIN_TEXT = "mujoco_stage_plugin:";

// The name of a setting ends at the first "="
void replace_all(std::string& text, const std::string& from, const std::string& to)
{
    for (std::size_t i = 0; (i = text.find(from, i)) != std::string::npos; i += to.size())
        text.replace(i, from.size(), to);
}
}  // namespace

SceneTexts write_plugin_settings(const PluginSettings& settings)
{
    SceneTexts texts;
    for (const auto& [plugin, saved] : settings)
    {
        std::vector<std::string> items;
        for (const auto& [setting, value] : saved)
        {
            std::string name = setting;
            replace_all(name, "%", "%25");
            replace_all(name, "=", "%3D");
            items.push_back(name + "=" + value);
        }
        if (!items.empty())
            texts[PLUGIN_TEXT + plugin] = join_items(items);
    }
    return texts;
}

PluginSettings read_plugin_settings(const SceneTexts& texts)
{
    PluginSettings settings;
    for (const auto& [text, data] : texts)
    {
        if (text.rfind(PLUGIN_TEXT, 0) != 0)
            continue;
        SavedSettings& saved = settings[text.substr(PLUGIN_TEXT.size())];
        for (const std::string& item : split_items(data))
        {
            const std::size_t end = item.find('=');
            std::string name = item.substr(0, end);
            replace_all(name, "%3D", "=");
            replace_all(name, "%25", "%");
            if (end != std::string::npos)
                saved[name] = item.substr(end + 1);
        }
    }
    return settings;
}

}  // namespace mujoco_stage

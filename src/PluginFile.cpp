/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "PluginFile.h"
#include <algorithm>
#include <cctype>
#include <map>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace mujoco_stage
{

namespace
{
namespace fs = std::filesystem;

#if defined(_WIN32)
const std::vector<std::string> EXTENSIONS = {".dll"};
#elif defined(__APPLE__)
const std::vector<std::string> EXTENSIONS = {".so", ".dylib"};  // CMake gives the first one to the MODULE libraries
#else
const std::vector<std::string> EXTENSIONS = {".so"};
#endif

#ifdef _WIN32
using Library = HMODULE;

/// @throws std::runtime_error with the reason of the system
Library open_library(const fs::path& file)
{
    // Its other libraries are also looked for in its folder. No windows with the errors
    DWORD previous_mode = 0;
    SetThreadErrorMode(SEM_FAILCRITICALERRORS | SEM_NOOPENFILEERRORBOX, &previous_mode);
    const Library library = LoadLibraryExW(file.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    const DWORD error = GetLastError();
    SetThreadErrorMode(previous_mode, nullptr);
    if (!library)
        throw std::runtime_error(std::system_category().message(static_cast<int>(error))
                                 + (error == ERROR_MOD_NOT_FOUND ? " It can be one of the libraries that it uses." : ""));
    return library;
}

template <typename Function>
Function function_of(const Library& library, const char* name)
{
    return reinterpret_cast<Function>(reinterpret_cast<void*>(GetProcAddress(library, name)));
}
#else
using Library = void*;

Library open_library(const fs::path& file)
{
    // All its symbols now, so that what it lacks is known here. They are not shared with the other plugins
    const Library library = dlopen(file.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!library)
    {
        const char* error = dlerror();
        throw std::runtime_error(error ? error : "unknown error");
    }
    return library;
}

template <typename Function>
Function function_of(const Library& library, const char* name)
{
    return reinterpret_cast<Function>(dlsym(library, name));
}
#endif
}  // namespace

std::shared_ptr<Plugin> load_plugin_file(const std::string& file)
{
#ifdef MUJOCO_STAGE_IS_STATIC
    // The plugin would have its own copy of this library
    throw std::runtime_error("The plugin \"" + file + "\" cannot be loaded, since mujoco_stage was built as a static library "
                             "(BUILD_SHARED_LIBS=OFF). Use add_plugin() instead.");
#else
    std::error_code error;
    const fs::path path = fs::weakly_canonical(file, error).make_preferred();  // Windows needs its own separators
    if (error || !fs::is_regular_file(path, error))
        throw std::runtime_error("There is no file \"" + file + "\".");

    // A library that is already loaded is not read again: without this, the user would see the old one
    static std::mutex mutex;
    static std::map<fs::path, fs::file_time_type> loaded;  // when each one was changed
    std::unique_lock<std::mutex> lock(mutex);
    const fs::file_time_type time = fs::last_write_time(path, error);
    if (const auto it = loaded.find(path); it != loaded.end() && it->second != time)
        throw std::runtime_error("The plugin \"" + file + "\" was built again after it was loaded. Start the program again to use the "
                                 "new one.");

    Library library;
    try
    {
        library = open_library(path);
    }
    catch (const std::runtime_error& e)
    {
        throw std::runtime_error("The plugin \"" + file + "\" cannot be loaded: " + e.what());
    }
    loaded.emplace(path, time);
    const auto build = function_of<const char* (*)()>(library, "mujoco_stage_plugin_build");
    const auto create = function_of<Plugin* (*)()>(library, "mujoco_stage_create_plugin");
    if (!build || !create)
        throw std::runtime_error("The file \"" + file + "\" is not a plugin of mujoco_stage: it does not have MUJOCO_STAGE_PLUGIN().");
    // Their classes must be the same
    if (const std::string plugin_build = build(); plugin_build != MUJOCO_STAGE_PLUGIN_BUILD)
        throw std::runtime_error("The plugin \"" + file + "\" was built with mujoco_stage " + plugin_build + ", and this is "
                                 MUJOCO_STAGE_PLUGIN_BUILD ". Build it again with this version.");
    lock.unlock();
    std::shared_ptr<Plugin> plugin(create());
    if (!plugin)
        throw std::runtime_error("The plugin \"" + file + "\" did not make its object.");
    return plugin;
#endif
}

bool is_plugin_file(const fs::path& file)
{
    std::string extension = file.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(), [](const unsigned char& c) { return std::tolower(c); });
    return std::find(EXTENSIONS.begin(), EXTENSIONS.end(), extension) != EXTENSIONS.end();
}

std::string plugin_extensions()
{
    std::string text;
    for (const std::string& extension : EXTENSIONS)
        text += (text.empty() ? "" : ", ") + extension;
    return text;
}

std::string plugin_name(const std::string& file)
{
    const std::string name = fs::path(file).stem().string();
    return name.size() > 3 && name.rfind("lib", 0) == 0 ? name.substr(3) : name;
}

}  // namespace mujoco_stage

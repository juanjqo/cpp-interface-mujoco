/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "PluginFile.h"
#include <algorithm>
#include <cctype>
#include <fstream>
#include <iterator>
#include <map>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <vector>
#include "Messages.h"
#include "MujocoPlugins.h"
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

// A library that was loaded
struct Loaded
{
    Library library;
    fs::file_time_type time;                 // when the file was changed
    std::vector<std::string> mujoco_plugins;  // those that it registered
};
std::mutex mutex;  // of the ones that are loaded
std::map<fs::path, Loaded> loaded;

/// @throws std::runtime_error if there is no such file
fs::path existing_file(const std::string& file)
{
    std::error_code error;
    const fs::path path = fs::weakly_canonical(file, error).make_preferred();  // Windows needs its own separators
    if (error || !fs::is_regular_file(path, error))
        throw std::runtime_error("There is no file \"" + file + "\".");
    return path;
}

/**
 * @brief open_once loads a library, unless it is already loaded. The caller must hold the mutex.
 * @param file The path that the user gave, for the errors
 */
const Loaded& open_once(const fs::path& path, const std::string& file)
{
    // A library that is already loaded is not read again: without this, the user would see the old one
    std::error_code error;
    const fs::file_time_type time = fs::last_write_time(path, error);
    if (const auto it = loaded.find(path); it != loaded.end())
    {
        if (it->second.time != time)
            throw std::runtime_error("The plugin \"" + file + "\" was built again after it was loaded. Start the program again to use "
                                     "the new one.");
        return it->second;
    }
    const std::size_t before = mujoco_plugin_names().size();
    Loaded result;
    try
    {
        result.library = open_library(path);
    }
    catch (const std::runtime_error& e)
    {
        throw std::runtime_error("The plugin \"" + file + "\" cannot be loaded: " + e.what());
    }
    result.time = time;
    const std::vector<std::string> names = mujoco_plugin_names();
    result.mujoco_plugins.assign(names.begin() + static_cast<std::ptrdiff_t>(std::min(before, names.size())), names.end());
    return loaded.emplace(path, std::move(result)).first->second;
}

/// What must be the same in a plugin and in this library: MUJOCO_STAGE_PLUGIN_BUILD without the last number of the version, which
/// only changes if the public headers do not (see tests/public_headers.cmake)
[[maybe_unused]] std::string compatible_build(const std::string& build)
{
    const std::size_t patch = build.find('.', build.find('.') + 1);
    if (patch == std::string::npos)
        return build;
    const std::size_t rest = build.find(' ', patch);
    return build.substr(0, patch) + (rest == std::string::npos ? "" : build.substr(rest));
}

std::string content_of(const fs::path& path)
{
    std::ifstream in(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), {});
}

/// Loads the plugins of MuJoCo of a library. The caller must hold the mutex.
std::vector<std::string> load_mujoco_library(const fs::path& path, const std::string& file)
{
    if (const auto it = loaded.find(path); it == loaded.end())
    {
        // MuJoCo ends the program if a library registers another plugin with a name that is already used, e.g., those that come with
        // MuJoCo, which this library has. They can only be known before that by the texts of the file
        const std::string content = content_of(path);
        std::vector<std::string> available;
        for (const std::string& name : mujoco_plugin_names())
            if (content.find(name + '\0') != std::string::npos)
                available.push_back(name);
        if (!available.empty())
            return available;
    }
    return open_once(path, file).mujoco_plugins;
}
}  // namespace

std::shared_ptr<Plugin> load_plugin_file(const std::string& file)
{
#ifdef MUJOCO_STAGE_IS_STATIC
    // The plugin would have its own copy of this library
    throw std::runtime_error("The plugin \"" + file + "\" cannot be loaded, since mujoco_stage was built as a static library "
                             "(BUILD_SHARED_LIBS=OFF). Use add_plugin() instead.");
#else
    std::unique_lock<std::mutex> lock(mutex);
    const Library library = open_once(existing_file(file), file).library;
    const auto build = function_of<const char* (*)()>(library, "mujoco_stage_plugin_build");
    const auto create = function_of<Plugin* (*)()>(library, "mujoco_stage_create_plugin");
    if (!build || !create)
        throw std::runtime_error("The file \"" + file + "\" is not a plugin of mujoco_stage: it does not have MUJOCO_STAGE_PLUGIN().");
    // Their classes must be the same
    if (const std::string plugin_build = build(); compatible_build(plugin_build) != compatible_build(MUJOCO_STAGE_PLUGIN_BUILD))
        throw std::runtime_error("The plugin \"" + file + "\" was built with mujoco_stage " + plugin_build + ", and this is "
                                 MUJOCO_STAGE_PLUGIN_BUILD ". Build it again with this version.");
    lock.unlock();
    std::shared_ptr<Plugin> plugin(create());
    if (!plugin)
        throw std::runtime_error("The plugin \"" + file + "\" did not make its object.");
    return plugin;
#endif
}

std::vector<std::string> load_mujoco_plugin_files(const std::string& path)
{
    register_mujoco_plugins();
    const std::lock_guard<std::mutex> lock(mutex);
    std::error_code error;
    if (!fs::is_directory(path, error))
    {
        const std::vector<std::string> names = load_mujoco_library(existing_file(path), path);
        if (names.empty())
            throw std::runtime_error("The file \"" + path + "\" has no plugins of MuJoCo.");
        return names;
    }
    std::vector<fs::path> files;
    for (fs::directory_iterator it(path, error); !error && it != fs::directory_iterator(); it.increment(error))
        if (is_plugin_file(it->path()))
            files.push_back(it->path());
    if (error)
        throw std::runtime_error("The folder \"" + path + "\" cannot be read: " + error.message() + ".");
    std::sort(files.begin(), files.end());
    std::vector<std::string> all;
    for (const fs::path& file : files)
        try
        {
            for (const std::string& name : load_mujoco_library(existing_file(file.string()), file.string()))
                all.push_back(name);
        }
        catch (const std::runtime_error& e)
        {
            report_warning(e.what());  // the others can still be used
        }
    if (all.empty())
        throw std::runtime_error("The folder \"" + path + "\" has no plugins of MuJoCo.");
    return all;
}

bool is_stage_plugin(const std::string& file)
{
    return content_of(file).find("mujoco_stage_create_plugin") != std::string::npos;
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

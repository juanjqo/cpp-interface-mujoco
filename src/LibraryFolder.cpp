/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "LibraryFolder.h"
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <system_error>

namespace mujoco_stage
{

namespace
{
namespace fs = std::filesystem;
// So that a folder chosen by mistake (e.g., that of the user) does not take minutes
constexpr int MAX_DEPTH = 5;
constexpr int MAX_FOLDERS = 5000;
constexpr std::size_t MAX_MODELS = 2000;
constexpr std::uintmax_t MAX_FILE_SIZE = 20'000'000;  // bytes. The meshes are in other files
const std::string ENVIRONMENT_PREFIX = "environment_";

std::string lower_case(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(),
                   [](const unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

/// Whether a file is an MJCF model with something in it, or that includes other files
bool has_model(const fs::path& file)
{
    std::error_code error;
    const std::uintmax_t size = fs::file_size(file, error);
    if (error || size > MAX_FILE_SIZE)
        return false;
    std::ifstream in(file, std::ios::binary);
    const std::string xml{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    const std::size_t root = xml.find("<mujoco");
    if (root == std::string::npos || xml.compare(root, 15, "<mujocoinclude>") == 0)
        return false;
    for (const char* element : {"<body", "<geom", "<include"})
        if (xml.find(element, root) != std::string::npos)
            return true;
    return false;
}

/// Whether text has a word: panda_nohand has panda, but not hand
bool has_word(const std::string& text, const std::string& word)
{
    auto is_border = [&](const std::size_t& i) { return i >= text.size() || !std::isalnum(static_cast<unsigned char>(text[i])); };
    for (std::size_t i = text.find(word); i != std::string::npos; i = text.find(word, i + 1))
        if ((i == 0 || is_border(i - 1)) && is_border(i + word.size()))
            return true;
    return false;
}

/// Adds the models of the files of a folder
void group_files(std::vector<fs::path> files, std::vector<LibraryModel>& models)
{
    auto is_scene = [](const fs::path& file) { return lower_case(file.stem().string()).rfind("scene", 0) == 0; };
    if (!std::all_of(files.begin(), files.end(), is_scene))
        files.erase(std::remove_if(files.begin(), files.end(), is_scene), files.end());
    // The shortest names first, since those of the variants have that of the model
    std::sort(files.begin(), files.end(), [](const fs::path& a, const fs::path& b) {
        const std::string name_a = a.stem().string(), name_b = b.stem().string();
        return name_a.size() != name_b.size() ? name_a.size() < name_b.size() : name_a < name_b;
    });
    std::vector<LibraryModel> found;
    for (const fs::path& file : files)
    {
        const std::string name = file.stem().string();
        const auto model = std::find_if(found.begin(), found.end(), [&](const LibraryModel& m) { return has_word(name, m.name); });
        if (model != found.end())
            model->files.push_back(file.string());
        else
            found.push_back({name, {file.string()}});
    }
    std::sort(found.begin(), found.end(), [](const LibraryModel& a, const LibraryModel& b) { return a.name < b.name; });
    std::move(found.begin(), found.end(), std::back_inserter(models));
}
}  // namespace

std::vector<LibraryModel> find_library_models(const std::string& folder, const std::atomic<bool>& stop)
{
    std::error_code error;
    if (!fs::is_directory(folder, error))
        throw std::runtime_error("There is no folder " + folder);
    std::map<fs::path, std::vector<fs::path>> files;  // by their folder
    std::size_t count = 0;
    int folders = 0;
    fs::recursive_directory_iterator it(folder, fs::directory_options::skip_permission_denied, error);
    if (error)
        throw std::runtime_error("The folder cannot be read: " + error.message());
    for (; !error && !stop && it != fs::recursive_directory_iterator() && folders < MAX_FOLDERS && count < MAX_MODELS;
         it.increment(error))
    {
        std::error_code ignored;
        const std::string name = lower_case(it->path().filename().string());
        if (it->is_directory(ignored))
        {
            // Those of the meshes can have files of each part
            if (++folders >= MAX_FOLDERS || it.depth() + 1 >= MAX_DEPTH || name.rfind('.', 0) == 0 || name == "assets"
                || name == "meshes" || name == "textures" || name == "node_modules")
                it.disable_recursion_pending();
        }
        else if (name.rfind('.', 0) != 0 && lower_case(it->path().extension().string()) == ".xml" && has_model(it->path()))
        {
            files[it->path().parent_path()].push_back(it->path());
            count++;
        }
    }

    std::vector<LibraryModel> models;
    for (const auto& [parent, its_files] : files)
        group_files(its_files, models);

    // Names that say which one it is: left_hand can be of several robots
    std::map<std::string, int> times;
    for (const LibraryModel& model : models)
        times[model.name]++;
    for (LibraryModel& model : models)
    {
        const std::string parent = fs::path(model.files[0]).parent_path().filename().string();
        const std::string name = lower_case(model.name);
        if (name == "robot" || name == "model" || name.rfind("scene", 0) == 0)
            model.name = times[model.name] > 1 || name.rfind("scene_", 0) != 0 ? parent : model.name;
        else if (times[model.name] > 1)
            model.name = parent + " " + model.name;
    }
    return models;
}

bool is_environment_file(const std::string& file)
{
    const fs::path path(file);
    const std::string name = path.stem().string();
    return lower_case(path.extension().string()) == ".xml" && name.size() > ENVIRONMENT_PREFIX.size()
           && name.rfind(ENVIRONMENT_PREFIX, 0) == 0;
}

bool has_collection(const std::vector<std::string>& folders, const std::string& name, const std::string& content)
{
    auto has_name = [&](const fs::path& path) { return lower_case(path.filename().string()).rfind(name, 0) == 0; };
    for (const std::string& folder : folders)
    {
        std::error_code error;
        const fs::path path(folder);
        if (std::any_of(path.begin(), path.end(), has_name) || fs::exists(path / content, error))
            return true;
        for (fs::directory_iterator it(path, error); !error && it != fs::directory_iterator(); it.increment(error))
        {
            std::error_code ignored;
            if (has_name(it->path()) && it->is_directory(ignored))
                return true;
        }
    }
    return false;
}

std::string without_environment_prefix(const std::string& name)
{
    return name.size() > ENVIRONMENT_PREFIX.size() && name.rfind(ENVIRONMENT_PREFIX, 0) == 0
           ? name.substr(ENVIRONMENT_PREFIX.size()) : name;
}

}  // namespace mujoco_stage

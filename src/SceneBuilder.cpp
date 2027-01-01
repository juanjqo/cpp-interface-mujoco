/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "ActuatorGains.h"
#include "SceneBuilderImpl.h"
#include "MujocoPlugins.h"
#include "ScaleObject.h"
#include <algorithm>
#include <cctype>
#include <memory>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <locale>
#include <mutex>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

// The precision of the numbers in the XML that MuJoCo writes: 6 significant digits by default, and
// 0 to write each number exactly (the shortest text that reads back as the same number). Exported by
// MuJoCo (src/xml/xml_numeric_format.h) but not in its public headers.
/// @cond IMPLEMENTATION
extern "C" {
MJAPI int _mjPRIVATE__get_xml_precision();
MJAPI void _mjPRIVATE__set_xml_precision(const int precision);
}
/// @endcond

namespace mujoco_stage
{

using namespace DQ_robotics;
using namespace Eigen;

// The implementation details are not part of the documentation
/// @cond IMPLEMENTATION

namespace
{
/**
 * @brief set_pose writes a unit dual quaternion as the position and quaternion (w, x, y, z) of a
 *        MuJoCo element.
 */
void set_pose(double pos[3], double quat[4], const DQ& pose, const std::string& function_name)
{
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    const VectorXd p = pose.translation().vec3();
    const VectorXd r = pose.P().vec4();
    for (int k = 0; k < 3; k++)
        pos[k] = p(k);
    for (int k = 0; k < 4; k++)
        quat[k] = r(k);
}

DQ pose_from_qpos(const mjtNum* qpos)
{
    const DQ r = DQ(qpos[3], qpos[4], qpos[5], qpos[6]).normalize();
    const DQ p = qpos[0]*i_ + qpos[1]*j_ + qpos[2]*k_;
    return r + 0.5*E_*p*r;
}

std::vector<double> qpos_from_pose(const DQ& pose)
{
    const VectorXd p = pose.translation().vec3();
    const VectorXd r = pose.P().vec4();
    return {p(0), p(1), p(2), r(0), r(1), r(2), r(3)};
}

std::string name_of(const mjModel* m, const mjtObj& type, const int& id)
{
    const char* name = mj_id2name(m, type, id);
    return name ? name : "";
}

std::set<std::string> names_of(const mjSpec* spec, const mjtObj& type)
{
    std::set<std::string> names;
    for (mjsElement* e = mjs_firstElement(spec, type); e; e = mjs_nextElement(spec, e))
        names.insert(mjs_getString(mjs_getName(e)));
    return names;
}

std::set<mjsElement*> elements_of(const mjSpec* spec, const mjtObj& type)
{
    std::set<mjsElement*> elements;
    for (mjsElement* e = mjs_firstElement(spec, type); e; e = mjs_nextElement(spec, e))
        elements.insert(e);
    return elements;
}

// The elements that refer to files. MuJoCo looks for them in the meshdir of the compiler (meshes,
// skins, height fields) or in its texturedir (textures).
const mjtObj file_types[] = {mjOBJ_MESH, mjOBJ_SKIN, mjOBJ_HFIELD, mjOBJ_TEXTURE};

// The elements used by others (see used_assets())
const mjtObj asset_types[] = {mjOBJ_MESH, mjOBJ_HFIELD, mjOBJ_MATERIAL, mjOBJ_TEXTURE};

// The file names of an element (in C++, mjString is std::string), empty ones included
std::vector<std::string*> files_of(mjsElement* element)
{
    switch (element->elemtype)
    {
    case mjOBJ_MESH:   return {mjs_asMesh(element)->file};
    case mjOBJ_SKIN:   return {mjs_asSkin(element)->file};
    case mjOBJ_HFIELD: return {mjs_asHField(element)->file};
    case mjOBJ_TEXTURE:
    {
        mjsTexture* texture = mjs_asTexture(element);
        std::vector<std::string*> files = {texture->file};
        for (std::string& file : *texture->cubefiles)
            files.push_back(&file);
        return files;
    }
    default:           return {};
    }
}

// The assets (materials, textures, meshes and height fields) that the elements of a scene use
std::set<mjsElement*> used_assets(const mjSpec* spec)
{
    std::set<mjsElement*> used;
    auto use = [&](const mjtObj& type, const std::string& name) {
        if (!name.empty())
            if (mjsElement* e = mjs_findElement(spec, type, name.c_str()))
                used.insert(e);
    };
    auto use_geom = [&](const mjsGeom* geom) {
        use(mjOBJ_MATERIAL, *geom->material);
        use(mjOBJ_MESH, *geom->meshname);
        use(mjOBJ_HFIELD, *geom->hfieldname);
    };
    auto use_site = [&](const mjsSite* site) {
        use(mjOBJ_MATERIAL, *site->material);
        use(mjOBJ_MESH, *site->meshname);
    };
    // The geoms, sites and lights added to a body take the values of its default class
    auto use_default = [&](const mjsDefault* def) {
        if (!def)
            return;
        use_geom(def->geom);
        use_site(def->site);
        use(mjOBJ_TEXTURE, *def->light->texture);
    };

    use_default(mjs_getSpecDefault(spec));
    for (mjsElement* e : elements_of(spec, mjOBJ_BODY))
        use_default(mjs_getDefault(e));
    for (mjsElement* e : elements_of(spec, mjOBJ_GEOM))
        use_geom(mjs_asGeom(e));
    for (mjsElement* e : elements_of(spec, mjOBJ_SITE))
        use_site(mjs_asSite(e));
    for (mjsElement* e : elements_of(spec, mjOBJ_LIGHT))
        use(mjOBJ_TEXTURE, *mjs_asLight(e)->texture);
    for (mjsElement* e : elements_of(spec, mjOBJ_TENDON))
        use(mjOBJ_MATERIAL, *mjs_asTendon(e)->material);
    for (mjsElement* e : elements_of(spec, mjOBJ_FLEX))
        for (const std::string& name : *mjs_asFlex(e)->material)  // one for all its elements, or one for each
            use(mjOBJ_MATERIAL, name);
    for (mjsElement* e : elements_of(spec, mjOBJ_SKIN))
        use(mjOBJ_MATERIAL, *mjs_asSkin(e)->material);
    for (mjsElement* e : elements_of(spec, mjOBJ_TUPLE))
    {
        const mjsTuple* tuple = mjs_asTuple(e);
        for (std::size_t i = 0; i < tuple->objname->size() && i < tuple->objtype->size(); i++)
            use(static_cast<mjtObj>(tuple->objtype->at(i)), tuple->objname->at(i));
    }
    // Those used by the assets above: the materials of the meshes, and then the textures of the materials
    for (mjsElement* e : elements_of(spec, mjOBJ_MESH))
        if (used.count(e))
            use(mjOBJ_MATERIAL, *mjs_asMesh(e)->material);
    for (mjsElement* e : elements_of(spec, mjOBJ_MATERIAL))
        if (used.count(e))
            for (const std::string& texture : *mjs_asMaterial(e)->textures)
                use(mjOBJ_TEXTURE, texture);
    return used;
}

/**
 * @brief remove_unused removes from the model of a robot what its scene does not use, before the robot is attached: the
 *        keyframes, and the assets of its floor and its sky (e.g., a large skybox texture), which make the scene slow to
 *        compile and to render. MuJoCo looks through the whole model to delete an element, so it takes much longer once it is
 *        in a scene with many robots.
 */
void remove_unused(mjSpec* robot)
{
    mjsBody* world = mjs_findBody(robot, "world");
    for (mjsElement* e = mjs_firstChild(world, mjOBJ_GEOM, 0); e; e = mjs_nextChild(world, e, 0))
        mjs_setString(mjs_asGeom(e)->material, "");
    const std::set<mjsElement*> used = used_assets(robot);
    for (const mjtObj& type : asset_types)
        for (mjsElement* e : elements_of(robot, type))
            if (!used.count(e))
                mjs_delete(robot, e);
    for (mjsElement* e : elements_of(robot, mjOBJ_KEY))
        mjs_delete(robot, e);
}

// The materials that set_material(), set_texture(), etc. add are copies of others, and their names say what changed:
// "<name> metallic=1 roughness=0.2 texture=<image> normal=<image> roughness_map=<image> repeat=2 1"
const std::string values_suffix = " metallic=";
const std::string texture_suffix = " texture=";
const std::string normal_suffix = " normal=";
const std::string roughness_suffix = " roughness_map=";
const std::string repeat_suffix = " repeat=";
const std::string image_prefix = "image=";  // of the names of the textures that set_texture(), set_normal_map(), etc. add

struct MaterialName
{
    std::string original, values, texture, normal, roughness, repeat;  // the last ones: empty if they did not change
    explicit MaterialName(const std::string& name) : original(name)
    {
        auto cut = [this](const std::string& suffix) {
            const std::size_t n = original.rfind(suffix);
            const std::string end = n == std::string::npos ? "" : original.substr(n);
            original.erase(original.size() - end.size());
            return end;
        };
        repeat = cut(repeat_suffix);
        roughness = cut(roughness_suffix);
        normal = cut(normal_suffix);
        texture = cut(texture_suffix);
        values = cut(values_suffix);
    }
    std::string str() const { return original + changes(); }
    std::string changes() const { return values + texture + normal + roughness + repeat; }
    bool is_added() const { return !changes().empty(); }
};

bool is_map(const std::size_t& role) { return role == mjTEXROLE_NORMAL || role == mjTEXROLE_ROUGHNESS; }

/**
 * @brief has_image returns whether a material (or nullptr) has an image, besides the maps of set_normal_map() and
 *        set_roughness_map().
 */
bool has_image(const mjsMaterial* material)
{
    for (std::size_t role = 0; material && role < material->textures->size(); role++)
        if (!is_map(role) && !(*material->textures)[role].empty())
            return true;
    return false;
}

bool has_maps(const mjsMaterial* material)
{
    for (std::size_t role = 0; material && role < material->textures->size(); role++)
        if (is_map(role) && !(*material->textures)[role].empty())
            return true;
    return false;
}

std::string repeat_text(const Vector2d& repeat)
{
    std::ostringstream text;
    text.imbue(std::locale::classic());
    text << repeat_suffix << repeat(0) << " " << repeat(1);
    return text.str();
}

/**
 * @brief remove_unused_materials removes the materials that set_material(), set_texture(), etc. added and that nothing uses,
 *        since each change adds another one (e.g., while the user tries some of them in the GUI), and then their images. It is
 *        for a copy that is going to be written.
 */
void remove_unused_materials(mjSpec* spec)
{
    for (const mjtObj& type : {mjOBJ_MATERIAL, mjOBJ_TEXTURE})
    {
        std::set<mjsElement*> unused;
        for (mjsElement* e : elements_of(spec, type))
            if (const std::string name = *mjs_getName(e); type == mjOBJ_MATERIAL
                                                              ? MaterialName(name).is_added()
                                                              : name.find(image_prefix) != std::string::npos)
                unused.insert(e);
        if (unused.empty())
            continue;
        for (mjsElement* e : used_assets(spec))
            unused.erase(e);
        for (mjsElement* e : unused)
            mjs_delete(spec, e);
    }
}

/**
 * @brief delete_default_class deletes a default class, and the ones inside it.
 * @return False if there is no class with that name.
 */
bool delete_default_class(mjSpec* spec, const std::string& name)
{
    // MuJoCo does not number the classes of an attached model, and mjs_delete() needs their numbers
    // (it crashes otherwise). Deleting any other class numbers them all.
    const std::string temporary_name = name + "_temporary";
    if (mjsDefault* temporary = mjs_addDefault(spec, temporary_name.c_str(), nullptr))
        mjs_delete(spec, temporary->element);
    mjsDefault* def = mjs_findDefault(spec, name.c_str());
    return def && mjs_delete(spec, def->element) == 0;
}

/**
 * @brief delete_unused_default_class deletes a default class, and the ones inside it, if no element
 *        of the scene uses them.
 */
void delete_unused_default_class(mjSpec* spec, const std::string& name)
{
    if (!mjs_findDefault(spec, name.c_str()))
        return;
    std::set<std::string> used;
    for (const mjtObj& type : {mjOBJ_BODY, mjOBJ_JOINT, mjOBJ_GEOM, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT,
                               mjOBJ_FLEX, mjOBJ_MESH, mjOBJ_MATERIAL, mjOBJ_PAIR, mjOBJ_EQUALITY,
                               mjOBJ_TENDON, mjOBJ_ACTUATOR})
        for (mjsElement* e : elements_of(spec, type))
            if (const mjsDefault* def = mjs_getDefault(e))
                used.insert(*mjs_getName(def->element));

    // MuJoCo does not tell which classes are inside another one: see which ones are gone in a copy
    struct SpecCopy
    {
        mjSpec* spec;
        ~SpecCopy() { if (spec) mj_deleteSpec(spec); }
    } copy{mj_copySpec(spec)};
    if (!copy.spec || !delete_default_class(copy.spec, name))
        return;
    for (const std::string& used_name : used)
        if (!mjs_findDefault(copy.spec, used_name.c_str()))
            return;
    delete_default_class(spec, name);
}

std::string strip_path(const std::string& file)
{
    const std::size_t n = file.find_last_of("/\\");
    return n == std::string::npos ? file : file.substr(n + 1);
}

std::string join_path(const std::string& directory, const std::string& file)
{
    if (directory.empty() || std::filesystem::path(file).is_absolute())
        return file;
    const char last = directory.back();
    return (last == '/' || last == '\\') ? directory + file : directory + "/" + file;
}

// The path of a file of a robot, or of add_mesh(), in the scene: robot_assets/<name>_<hash>.<extension>. The hash
// (64-bit FNV-1a of the content) makes it the same for the same file, and different for different
// files, also in the file name (MuJoCo's virtual file system falls back to matching file names).
std::string scene_path(const std::string& original, const std::vector<unsigned char>& content)
{
    std::uint64_t hash = 14695981039346656037ULL;
    for (const unsigned char& byte : content)
    {
        hash ^= byte;
        hash *= 1099511628211ULL;
    }
    char hash_text[17];
    std::snprintf(hash_text, sizeof(hash_text), "%016llx", static_cast<unsigned long long>(hash));

    const std::string name = strip_path(original);
    const std::size_t dot = name.find_last_of('.');
    const std::string stem = dot == std::string::npos ? name : name.substr(0, dot);
    const std::string extension = dot == std::string::npos ? "" : name.substr(dot);
    return "robot_assets/" + stem + "_" + hash_text + extension;
}

std::vector<unsigned char> read_file(const std::string& file, const std::string& function_name)
{
    std::ifstream stream(file, std::ios::binary);
    std::vector<unsigned char> content{std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
    if (!stream || content.empty())
        throw std::runtime_error(function_name + ". Failed to read the file \"" + file + "\".");
    return content;
}

// The path of a file of an element of a robot, relative to the XML file, as MuJoCo resolves it
std::string original_path(mjSpec* child, mjsElement* e, const std::string& file)
{
    // The model where the element was defined, which is another one, perhaps in another directory, if it was
    // attached (<attach>)
    const mjSpec* origin = mjs_getOriginSpec(e);
    if (!origin)
        origin = child;
    const std::string directory = mjs_getString(e->elemtype == mjOBJ_TEXTURE ? origin->compiler.texturedir
                                                                             : origin->compiler.meshdir);
    const std::string path = join_path(directory, origin->strippath ? strip_path(file) : file);
    const std::string child_directory = mjs_getString(child->modelfiledir);
    std::string origin_directory = mjs_getString(origin->modelfiledir);
    if (origin_directory.rfind(child_directory, 0) == 0)
        origin_directory.erase(0, child_directory.size());
    return join_path(origin_directory, path);
}

/**
 * @brief relocate_files points the files of a robot, parsed into child, to their paths in the
 *        scene (see scene_path()), since the scene, when saved, does not keep the directories of
 *        the attached models (meshdir, texturedir).
 * @return The files, by their path in the scene, with their content in robot_model.assets.
 */
std::map<std::string, const std::vector<unsigned char>*> relocate_files(mjSpec* child,
                                                                        const Model& robot_model,
                                                                        const std::string& function_name)
{
    std::map<std::string, const std::vector<unsigned char>*> files;
    std::set<mjSpec*> origins = {child};
    for (const mjtObj& type : file_types)
        for (mjsElement* e = mjs_firstElement(child, type); e; e = mjs_nextElement(child, e))
        {
            if (mjSpec* origin = mjs_getOriginSpec(e))
                origins.insert(origin);
            for (std::string* file : files_of(e))
            {
                if (file->empty())
                    continue;
                const std::string original = original_path(child, e, *file);
                const auto it = robot_model.assets.find(original);
                if (it == robot_model.assets.end())
                    throw std::invalid_argument(function_name + ". The file \"" + original + "\" of the robot "
                                                "is not in the assets of its model.");
                const std::string path = scene_path(original, it->second);
                files[path] = &it->second;
                *file = path;
            }
        }
    for (mjSpec* origin : origins)
    {
        mjs_setString(origin->compiler.meshdir, "");
        mjs_setString(origin->compiler.texturedir, "");
        mjs_setString(origin->modelfiledir, "");
    }
    return files;
}

// A virtual file system with the given files, deleted with it
struct ScopedVFS
{
    mjVFS vfs;
    ScopedVFS() { mj_defaultVFS(&vfs); }
    ~ScopedVFS() { mj_deleteVFS(&vfs); }
    ScopedVFS(const ScopedVFS&) = delete;
    ScopedVFS& operator=(const ScopedVFS&) = delete;

    bool add(const std::string& name, const void* buffer, const std::size_t& size)
    {
        return size <= static_cast<std::size_t>(std::numeric_limits<int>::max())
               && mj_addBufferVFS(&vfs, name.c_str(), buffer, static_cast<int>(size)) == 0;
    }
};

// The model of a robot before it is attached, deleted with it
struct ScopedModel
{
    mjSpec* spec = nullptr;
    mjModel* model = nullptr;
    ScopedModel() = default;
    ~ScopedModel()
    {
        if (model) mj_deleteModel(model);
        if (spec) mj_deleteSpec(spec);
    }
    ScopedModel(const ScopedModel&) = delete;
    ScopedModel& operator=(const ScopedModel&) = delete;
};

// The bodies of a model attached to its world
std::vector<int> root_bodies(const mjModel* model)
{
    std::vector<int> roots;
    for (int b = 1; b < model->nbody; b++)
        if (model->body_parentid[b] == 0)
            roots.push_back(b);
    return roots;
}

/**
 * @brief parse_file parses an MJCF file into parsed.spec.
 */
void parse_file(const std::string& file, ScopedModel& parsed, const std::string& function_name)
{
    const std::string extension = std::filesystem::path(file).extension().string();
    // MuJoCo welds the base of a URDF robot to the world, so the base would be left out
    if (extension == ".urdf" || extension == ".URDF")
        throw std::invalid_argument(function_name + ". The file \"" + file + "\" is a URDF. Convert it to MJCF first.");
    char error[1000] = "";
    parsed.spec = parse_xml(file.c_str(), nullptr, error, sizeof(error));
    if (!parsed.spec)
        throw std::runtime_error(function_name + ". Failed to parse the file \"" + file + "\": " + error);
    take_scene_texts(parsed.spec);  // they are of that scene
}

/**
 * @brief compile_file compiles into parsed.model what parse_file() read.
 */
void compile_file(const std::string& file, ScopedModel& parsed, const std::string& function_name)
{
    parsed.model = mj_compile(parsed.spec, nullptr);
    if (!parsed.model)
        throw std::runtime_error(function_name + ". Failed to compile the file \"" + file + "\": "
                                 + mjs_getError(parsed.spec));
    if (root_bodies(parsed.model).empty())
        throw std::invalid_argument(function_name + ". The file \"" + file + "\" has no bodies.");
}

/**
 * @brief read_assets reads the files that a parsed MJCF file uses, by their path relative to it.
 */
std::map<std::string, std::vector<unsigned char>> read_assets(const std::string& file, mjSpec* spec,
                                                              const std::string& function_name)
{
    std::map<std::string, std::vector<unsigned char>> assets;
    for (const mjtObj& type : file_types)
        for (mjsElement* e = mjs_firstElement(spec, type); e; e = mjs_nextElement(spec, e))
            for (const std::string* name : files_of(e))
            {
                if (name->empty())
                    continue;
                const std::string original = original_path(spec, e, *name);
                if (!assets.count(original))
                    assets[original] = read_file((std::filesystem::path(file).parent_path() / original).string(), function_name);
            }
    return assets;
}
}

//--------------------------------------------------------------------------------------------------
// The assets of the library
//--------------------------------------------------------------------------------------------------

// Generated from the folder assets by mujoco_stage_embed_model (see CMakeLists.txt): all its files
namespace embedded_models
{
Model library_assets();
}

namespace
{
constexpr const char* asset_extension = ".xml";
constexpr const char* asset_body_name = "object";  // in the file of each asset

/**
 * @brief files_of_the_assets returns the files of the assets: an MJCF file for each one, and the meshes and textures.
 */
const std::map<std::string, std::vector<unsigned char>>& files_of_the_assets()
{
    static const std::map<std::string, std::vector<unsigned char>> files = [] {
        Model model = embedded_models::library_assets();
        model.assets.emplace(model.name, std::vector<unsigned char>(model.xml.begin(), model.xml.end()));
        return std::move(model.assets);
    }();
    return files;
}
}

//--------------------------------------------------------------------------------------------------
// Impl
//--------------------------------------------------------------------------------------------------

MaterialValues material_values(const SceneBuilder::MATERIAL& material)
{
    using MATERIAL = SceneBuilder::MATERIAL;
    switch (material)
    {
    case MATERIAL::POLISHED_METAL: return {1.0, 0.1};
    case MATERIAL::BRUSHED_METAL:  return {1.0, 0.4};
    case MATERIAL::METALLIC_PAINT: return {0.5, 0.3};
    case MATERIAL::GLOSSY_PLASTIC: return {0.0, 0.2};
    case MATERIAL::MATTE_PLASTIC:  return {0.0, 0.5};
    case MATERIAL::RUBBER:         return {0.0, 0.9};
    case MATERIAL::CRYSTAL:        return {0.0, 0.05, 0.25};  // Filament.cpp finds the glass with these values
    case MATERIAL::GOLD:           return {1.0, 0.2, 1.0, {{1.0f, 0.77f, 0.34f}}};
    }
    throw std::invalid_argument("Unknown material.");
}

std::string asset_description(const std::string& asset)
{
    const auto file = files_of_the_assets().find(asset + asset_extension);
    if (file == files_of_the_assets().end())
        return "";
    const std::string xml(file->second.begin(), file->second.end());
    const std::size_t start = xml.find("<!--"), end = xml.find("-->");
    if (start == std::string::npos || end == std::string::npos || end < start + 4 || start > xml.find("<mujoco"))
        return "";
    // In one line, without the spaces around it
    std::istringstream words(xml.substr(start + 4, end - start - 4));
    std::string text;
    for (std::string word; words >> word;)
        text += (text.empty() ? "" : " ") + word;
    return text;
}

mjtIntegrator to_mujoco(const SceneBuilder::INTEGRATOR& integrator)
{
    using INTEGRATOR = SceneBuilder::INTEGRATOR;
    switch (integrator)
    {
    case INTEGRATOR::EULER:        return mjINT_EULER;
    case INTEGRATOR::RK4:          return mjINT_RK4;
    case INTEGRATOR::IMPLICIT:     return mjINT_IMPLICIT;
    case INTEGRATOR::IMPLICITFAST: return mjINT_IMPLICITFAST;
    }
    throw std::invalid_argument("Unknown integrator.");
}

SceneBuilder::Impl::Impl(const std::string& name)
{
    spec_ = mj_makeSpec();
    if (!spec_)
        throw std::runtime_error("Failed to create the MuJoCo model specification");
    mjs_setString(spec_->modelname, name.c_str());

    // Radians, also in the saved XML (the robots are converted when their XML is parsed)
    spec_->compiler.degree = 0;
    spec_->option.integrator = mjINT_IMPLICITFAST;

    // The look of the examples: a gradient sky, a soft headlight and a bit of haze
    mjVisual& visual = spec_->visual;
    for (int k = 0; k < 3; k++)
    {
        visual.headlight.diffuse[k] = 0.6f;
        visual.headlight.ambient[k] = 0.3f;
        visual.headlight.specular[k] = 0.0f;
    }
    const float haze[4] = {0.15f, 0.25f, 0.35f, 1.0f};
    std::copy(haze, haze + 4, visual.rgba.haze);
    visual.global.azimuth = 135;
    visual.global.elevation = -25;

    mjsTexture* sky = mjs_addTexture(spec_, nullptr);
    mjs_setName(sky->element, "skybox");
    sky->type = mjTEXTURE_SKYBOX;
    sky->builtin = mjBUILTIN_GRADIENT;
    const double rgb1[3] = {0.3, 0.5, 0.7};
    std::copy(rgb1, rgb1 + 3, sky->rgb1);
    std::fill(sky->rgb2, sky->rgb2 + 3, 0.0);
    // A smooth gradient does not need a high resolution, and the texture is generated at each
    // compilation (also by edit_scene())
    sky->width = 256;
    sky->height = 1536;
}

SceneBuilder::Impl::Impl(mjSpec* spec, const mjModel* model)
    : spec_(spec), owns_spec_(false)
{
    const int keyframe_id = mj_name2id(model, mjOBJ_KEY, home_keyframe_name_);
    if (keyframe_id >= 0)
        read_home(model, keyframe_id);
}

SceneBuilder::Impl::~Impl()
{
    if (owns_spec_ && spec_)
        mj_deleteSpec(spec_);
}

mjsBody* SceneBuilder::Impl::world() const
{
    return mjs_findBody(spec_, "world");
}

mjsBody* SceneBuilder::Impl::body_or_world(const std::string& name, const std::string& function_name) const
{
    if (name.empty())
        return world();
    mjsBody* body = mjs_findBody(spec_, name.c_str());
    if (!body)
        throw std::invalid_argument(function_name + ". There is no body \"" + name + "\" in the scene.");
    return body;
}

void SceneBuilder::Impl::add_site(const std::string& name, const DQ& pose, const mjtGeom& type,
                                  const double size[3], const Vector4d& rgba, const std::string& parent_body)
{
    const std::string function_name = "Bad call in SceneBuilder::add_site";
    check_name_is_free(mjOBJ_SITE, name);
    const int sizes = type == mjGEOM_SPHERE ? 1 : type == mjGEOM_CAPSULE || type == mjGEOM_CYLINDER ? 2 : 3;
    for (int k = 0; k < sizes; k++)
        if (!(size[k] > 0))
            throw std::invalid_argument(function_name + ". The size must be positive.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    // With the default class of the scene, not that of the parent
    mjsSite* site = mjs_addSite(body_or_world(parent_body, function_name), mjs_getSpecDefault(spec_));
    mjs_setName(site->element, name.c_str());
    set_pose(site->pos, site->quat, pose, function_name);
    site->type = type;
    std::copy(size, size + sizes, site->size);
    for (int k = 0; k < 4; k++)
        site->rgba[k] = static_cast<float>(rgba(k));
}

void SceneBuilder::Impl::attach_site(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    const std::string function_name = "Bad call in SceneBuilder::attach_site";
    mjsElement* element = mjs_findElement(spec_, mjOBJ_SITE, name.c_str());
    if (!element)
        throw std::invalid_argument(function_name + ". There is no site \"" + name + "\" in the scene.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    mjsBody* parent = body_or_world(parent_body, function_name);
    if (parent == world() && (has_sensor(name, mjSENS_FORCE) || has_sensor(name, mjSENS_TORQUE)))
        throw std::invalid_argument(function_name + ". A force/torque sensor must be on a body other than the world.");
    attached_sites_.insert(name);
    if (mjsBody* old_body = own_body(name))
    {
        if (parent == world() || parent == old_body)
        {
            // It stays on its own body, which moves instead
            mjsSite* site = mjs_asSite(element);
            if (parent == world())
            {
                set_pose(old_body->pos, old_body->quat, pose, function_name);
                old_body->alt.type = mjORIENTATION_QUAT;
            }
            set_pose(site->pos, site->quat, parent == world() ? DQ(1) : pose, function_name);
            site->alt.type = mjORIENTATION_QUAT;
            return;
        }
    }
    const bool leaves_own_body = own_body(name) != nullptr;
    if (parent == world() && has_sensor(name, mjSENS_RANGEFINDER))
    {
        // As in add_rangefinder(): on a body of its own, it sees the floor
        check_name_is_free(mjOBJ_BODY, name);
        mjsBody* body = mjs_addBody(world(), nullptr);
        mjs_setName(body->element, name.c_str());
        set_pose(body->pos, body->quat, pose, function_name);
        move_site(element, name, DQ(1), body);
        return;
    }
    move_site(element, name, pose, parent);
    if (leaves_own_body)
        remove(mjOBJ_BODY, name);
    update_connection_excludes();
}

void SceneBuilder::Impl::move_site(mjsElement* element, const std::string& name, const DQ& pose, mjsBody* parent)
{
    const std::string function_name = "Bad call in SceneBuilder::attach_site";
    // MuJoCo cannot move a site to another body: a copy takes its place, and its name, by which its sensors find it
    mjsSite* site = mjs_addSite(parent, mjs_getSpecDefault(spec_));
    set_pose(site->pos, site->quat, pose, function_name);
    copy_site(mjs_asSite(element), site);
    mjs_delete(spec_, element);
    mjs_setName(site->element, name.c_str());
}

void SceneBuilder::Impl::copy_site(const mjsSite* old, mjsSite* site)
{
    site->type = old->type;
    std::copy(old->size, old->size + 3, site->size);
    if (std::isfinite(old->fromto[0]))
    {
        // Its ends give the length of its shape
        const double d[3] = {old->fromto[3] - old->fromto[0], old->fromto[4] - old->fromto[1],
                             old->fromto[5] - old->fromto[2]};
        site->size[old->type == mjGEOM_BOX || old->type == mjGEOM_ELLIPSOID ? 2 : 1] =
            0.5 * std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        if (old->type == mjGEOM_BOX || old->type == mjGEOM_ELLIPSOID)
            site->size[1] = old->size[0];
    }
    site->group = old->group;
    std::copy(old->rgba, old->rgba + 4, site->rgba);
    mjs_setString(site->material, mjs_getString(old->material));
    mjs_setString(site->meshname, mjs_getString(old->meshname));
    int size = 0;
    if (const double* userdata = mjs_getDouble(old->userdata, &size); userdata && size > 0)
        mjs_setDouble(site->userdata, userdata, size);
}

void SceneBuilder::Impl::attach_camera(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    const std::string function_name = "Bad call in SceneBuilder::attach_camera";
    mjsElement* element = mjs_findElement(spec_, mjOBJ_CAMERA, name.c_str());
    if (!element)
        throw std::invalid_argument(function_name + ". There is no camera \"" + name + "\" in the scene.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    // As in move_site(), a copy takes its place
    mjsCamera* camera = mjs_addCamera(body_or_world(parent_body, function_name), mjs_getSpecDefault(spec_));
    set_pose(camera->pos, camera->quat, pose, function_name);
    copy_camera(mjs_asCamera(element), camera);
    mjs_delete(spec_, element);
    mjs_setName(camera->element, name.c_str());
}

void SceneBuilder::Impl::copy_camera(const mjsCamera* old, mjsCamera* camera)
{
    camera->mode = old->mode;
    mjs_setString(camera->targetbody, mjs_getString(old->targetbody));
    camera->proj = old->proj;
    std::copy(old->resolution, old->resolution + 2, camera->resolution);
    camera->output = old->output;
    camera->fovy = old->fovy;
    camera->ipd = old->ipd;
    std::copy(old->intrinsic, old->intrinsic + 4, camera->intrinsic);
    std::copy(old->sensor_size, old->sensor_size + 2, camera->sensor_size);
    std::copy(old->focal_length, old->focal_length + 2, camera->focal_length);
    std::copy(old->focal_pixel, old->focal_pixel + 2, camera->focal_pixel);
    std::copy(old->principal_length, old->principal_length + 2, camera->principal_length);
    std::copy(old->principal_pixel, old->principal_pixel + 2, camera->principal_pixel);
    int size = 0;
    if (const double* userdata = mjs_getDouble(old->userdata, &size); userdata && size > 0)
        mjs_setDouble(camera->userdata, userdata, size);
}

void SceneBuilder::Impl::copy_light(const mjsLight* old, mjsLight* light)
{
    light->mode = old->mode;
    mjs_setString(light->targetbody, mjs_getString(old->targetbody));
    light->active = old->active;
    light->type = old->type;
    mjs_setString(light->texture, mjs_getString(old->texture));
    light->castshadow = old->castshadow;
    light->bulbradius = old->bulbradius;
    light->intensity = old->intensity;
    light->range = old->range;
    std::copy(old->attenuation, old->attenuation + 3, light->attenuation);
    light->cutoff = old->cutoff;
    light->softness = old->softness;
    light->exponent = old->exponent;
    std::copy(old->ambient, old->ambient + 3, light->ambient);
    std::copy(old->diffuse, old->diffuse + 3, light->diffuse);
    std::copy(old->specular, old->specular + 3, light->specular);
}

void SceneBuilder::Impl::set_light_pose(mjsLight* light, const DQ& position, const DQ& direction)
{
    const VectorXd p = position.vec3();
    const VectorXd d = direction.vec3();
    for (int k = 0; k < 3; k++)
    {
        light->pos[k] = p(k);
        light->dir[k] = d(k);
    }
}

void SceneBuilder::Impl::rename_light(const std::string& name, const std::string& new_name, const int& id)
{
    if (name == new_name)
        return;
    if (!new_name.empty())
        check_name_is_free(mjOBJ_LIGHT, new_name);
    mjsElement* element = name.empty() ? mjs_firstElement(spec_, mjOBJ_LIGHT)
                                       : mjs_findElement(spec_, mjOBJ_LIGHT, name.c_str());
    while (name.empty() && element && mjs_getId(element) != id)
        element = mjs_nextElement(spec_, element);
    if (!element)
        throw std::invalid_argument("There is no light \"" + name + "\" in the scene.");
    mjs_setName(element, new_name.c_str());
    if (!name.empty() && !new_name.empty())
        add_renamed_element(mjOBJ_LIGHT, name, new_name);
}

void SceneBuilder::Impl::rename_body(const std::string& name, const std::string& new_name)
{
    if (name == new_name)
        return;
    check_name_is_free(mjOBJ_BODY, new_name);
    mjsBody* body = name == "world" ? nullptr : mjs_findBody(spec_, name.c_str());
    if (!body)
        throw std::invalid_argument("There is no body \"" + name + "\" in the scene.");
    mjs_setName(body->element, new_name.c_str());

    // What refers to the body by its name
    auto rename = [&](mjString* text) {
        if (text && mjs_getString(text) == name)
            mjs_setString(text, new_name.c_str());
    };
    auto is_body = [](const mjtObj& type) { return type == mjOBJ_BODY || type == mjOBJ_XBODY; };
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_SENSOR); e; e = mjs_nextElement(spec_, e))
    {
        mjsSensor* sensor = mjs_asSensor(e);
        if (is_body(sensor->objtype))
            rename(sensor->objname);
        if (is_body(sensor->reftype))
            rename(sensor->refname);
    }
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_EQUALITY); e; e = mjs_nextElement(spec_, e))
        if (mjsEquality* equality = mjs_asEquality(e); equality->objtype == mjOBJ_BODY)
        {
            rename(equality->name1);
            rename(equality->name2);
        }
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_ACTUATOR); e; e = mjs_nextElement(spec_, e))
        if (mjsActuator* actuator = mjs_asActuator(e); actuator->trntype == mjTRN_BODY)
            rename(actuator->target);
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_CAMERA); e; e = mjs_nextElement(spec_, e))
        rename(mjs_asCamera(e)->targetbody);
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_LIGHT); e; e = mjs_nextElement(spec_, e))
        rename(mjs_asLight(e)->targetbody);
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_EXCLUDE); e; e = mjs_nextElement(spec_, e))
    {
        rename(mjs_asExclude(e)->bodyname1);
        rename(mjs_asExclude(e)->bodyname2);
    }

    // The builder gives the name of an object also to its geometry. MuJoCo cannot change the geometries of a tendon: they
    // keep their name.
    auto is_in_tendon = [this](const mjsElement* geom) {
        for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_TENDON); e; e = mjs_nextElement(spec_, e))
        {
            const mjsTendon* tendon = mjs_asTendon(e);
            for (int k = 0; k < mjs_getWrapNum(tendon); k++)
                if (const mjsWrap* wrap = mjs_getWrap(tendon, k);
                    (wrap->type == mjWRAP_SPHERE || wrap->type == mjWRAP_CYLINDER) && mjs_getWrapTarget(wrap) == geom)
                    return true;
        }
        return false;
    };
    if (mjsElement* geom = mjs_findElement(spec_, mjOBJ_GEOM, name.c_str());
        geom && mjs_getParent(geom) == body && !mjs_findElement(spec_, mjOBJ_GEOM, new_name.c_str()) && !is_in_tendon(geom))
    {
        mjs_setName(geom, new_name.c_str());
        for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_PAIR); e; e = mjs_nextElement(spec_, e))
        {
            rename(mjs_asPair(e)->geomname1);
            rename(mjs_asPair(e)->geomname2);
        }
        for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_SENSOR); e; e = mjs_nextElement(spec_, e))
        {
            mjsSensor* sensor = mjs_asSensor(e);
            if (sensor->objtype == mjOBJ_GEOM)
                rename(sensor->objname);
            if (sensor->reftype == mjOBJ_GEOM)
                rename(sensor->refname);
        }
    }

    if (auto home = home_free_pose_.extract(name))
    {
        home.key() = new_name;
        home_free_pose_.insert(std::move(home));
    }
    const auto old = renamed_bodies_.extract(name);
    renamed_bodies_[new_name] = old ? old.mapped() : name;
    if (auto copied = copied_bodies_.extract(name))
    {
        copied.key() = new_name;
        copied_bodies_.insert(std::move(copied));
    }
    for (std::set<std::string>* names : {&retyped_bodies_, &attached_bodies_})
        if (names->erase(name))
            names->insert(new_name);
}

void SceneBuilder::Impl::rename(const mjtObj& type, const std::string& name, const std::string& new_name)
{
    if (type == mjOBJ_BODY)
        rename_body(name, new_name);
    else if (type == mjOBJ_SITE)
        rename_site(name, new_name);
    else if (type == mjOBJ_CAMERA)
        rename_camera(name, new_name);
    else if (type == mjOBJ_JOINT)
        rename_joint(name, new_name);
    else if (type == mjOBJ_ACTUATOR)
        rename_actuator(name, new_name);
    else
        rename_light(name, new_name);
}

mjtObj SceneBuilder::Impl::to_mujoco(const ELEMENT& type)
{
    switch (type)
    {
    case ELEMENT::BODY:   return mjOBJ_BODY;
    case ELEMENT::SITE:   return mjOBJ_SITE;
    case ELEMENT::CAMERA: return mjOBJ_CAMERA;
    case ELEMENT::LIGHT:  return mjOBJ_LIGHT;
    case ELEMENT::JOINT:  return mjOBJ_JOINT;
    case ELEMENT::ACTUATOR: return mjOBJ_ACTUATOR;
    case ELEMENT::CONSTRAINT: return mjOBJ_EQUALITY;
    case ELEMENT::ANY:    break;
    }
    return mjOBJ_UNKNOWN;
}

mjtGeom SceneBuilder::Impl::to_mujoco(const SITE_SHAPE& shape)
{
    switch (shape)
    {
    case SITE_SHAPE::SPHERE:    return mjGEOM_SPHERE;
    case SITE_SHAPE::CAPSULE:   return mjGEOM_CAPSULE;
    case SITE_SHAPE::CYLINDER:  return mjGEOM_CYLINDER;
    case SITE_SHAPE::ELLIPSOID: return mjGEOM_ELLIPSOID;
    case SITE_SHAPE::BOX:       return mjGEOM_BOX;
    }
    return mjGEOM_SPHERE;
}

mjtObj SceneBuilder::Impl::find_type(const std::string& name, const ELEMENT& type,
                                     const std::string& function_name) const
{
    if (!name.empty() && name != "world")
        for (const mjtObj& found : {mjOBJ_BODY, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_JOINT, mjOBJ_ACTUATOR})
            if ((type == ELEMENT::ANY || to_mujoco(type) == found) && mjs_findElement(spec_, found, name.c_str()))
                return found;
    throw std::invalid_argument(function_name + ". There is no \"" + name + "\" in the scene.");
}

std::string SceneBuilder::Impl::duplicate(const mjtObj& type, const std::string& name, const DQ& pose)
{
    const std::string function_name = "Bad call in SceneBuilder::duplicate";
    mjsElement* element = name == "world" ? nullptr : mjs_findElement(spec_, type, name.c_str());
    if (!element)
        throw std::invalid_argument(function_name + ". There is no \"" + name + "\" in the scene.");
    if (type == mjOBJ_JOINT || type == mjOBJ_ACTUATOR)
        throw std::invalid_argument(function_name + ". \"" + name + "\" is a joint or an actuator, which are copied with their body.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");

    // The number of the copy goes after the name, or replaces the one that it has
    std::string base = name;
    if (const std::size_t end = base.find_last_not_of("0123456789");
        end != std::string::npos && end > 0 && end + 1 < base.size() && base[end] == '_')
        base.resize(end);
    std::string copy_name, suffix;
    auto exists = [this](const mjtObj& t, const std::string& n) { return mjs_findElement(spec_, t, n.c_str()) != nullptr; };

    if (type != mjOBJ_BODY)
    {
        std::vector<mjsElement*> sensors;
        for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_SENSOR); type == mjOBJ_SITE && e; e = mjs_nextElement(spec_, e))
            if (const mjsSensor* sensor = mjs_asSensor(e);
                sensor->objtype == mjOBJ_SITE && mjs_getString(sensor->objname) == name)
                sensors.push_back(e);
        // Those named after the site are named after the copy
        auto sensor_name = [&](mjsElement* e) -> std::string {
            const std::string old = mjs_getString(mjs_getName(e));
            if (old.empty())
                return old;
            return old.rfind(name + "_", 0) == 0 ? copy_name + old.substr(name.size()) : old + suffix;
        };
        auto is_used = [&]() {
            if (exists(type, copy_name) || (own_body(name) && exists(mjOBJ_BODY, copy_name)))
                return true;
            return std::any_of(sensors.begin(), sensors.end(), [&](mjsElement* e) {
                const std::string n = sensor_name(e);
                return !n.empty() && exists(mjOBJ_SENSOR, n);
            });
        };
        int k = 2;
        do
        {
            suffix = "_" + std::to_string(k++);
            copy_name = base + suffix;
        } while (is_used());

        mjsBody* parent = mjs_getParent(element);
        if (type == mjOBJ_CAMERA)
        {
            mjsCamera* camera = mjs_addCamera(parent, mjs_getSpecDefault(spec_));
            set_pose(camera->pos, camera->quat, pose, function_name);
            copy_camera(mjs_asCamera(element), camera);
            mjs_setName(camera->element, copy_name.c_str());
            add_copied_element(type, name, copy_name);
            return copy_name;
        }
        if (type == mjOBJ_LIGHT)
        {
            const DQ r = rotation(pose);
            mjsLight* light = mjs_addLight(parent, mjs_getSpecDefault(spec_));
            set_light_pose(light, translation(pose), r*(-1.0*k_)*conj(r));
            copy_light(mjs_asLight(element), light);
            mjs_setName(light->element, copy_name.c_str());
            add_copied_element(type, name, copy_name);
            return copy_name;
        }
        DQ site_pose = pose;
        if (mjsBody* old_body = own_body(name))
        {
            // On a body of its own too, which has the pose
            parent = mjs_addBody(world(), nullptr);
            mjs_setName(parent->element, copy_name.c_str());
            const DQ body_pose = [&] {
                const DQ r = normalize(DQ(old_body->quat[0], old_body->quat[1], old_body->quat[2], old_body->quat[3]));
                return r + 0.5*E_*DQ(0, old_body->pos[0], old_body->pos[1], old_body->pos[2])*r;
            }();
            set_pose(parent->pos, parent->quat, normalize(body_pose*pose), function_name);
            site_pose = DQ(1);
        }
        mjsSite* site = mjs_addSite(parent, mjs_getSpecDefault(spec_));
        set_pose(site->pos, site->quat, site_pose, function_name);
        copy_site(mjs_asSite(element), site);
        mjs_setName(site->element, copy_name.c_str());
        for (mjsElement* e : sensors)
        {
            const mjsSensor* old = mjs_asSensor(e);
            mjsSensor* sensor = add_site_sensor(sensor_name(e), old->type, copy_name);
            sensor->reftype = old->reftype;
            mjs_setString(sensor->refname, mjs_getString(old->refname));
            std::copy(old->intprm, old->intprm + mjNSENS, sensor->intprm);
            sensor->datatype = old->datatype;
            sensor->needstage = old->needstage;
            sensor->dim = old->dim;
            sensor->cutoff = old->cutoff;
            sensor->noise = old->noise;
            sensor->nsample = old->nsample;
            sensor->interp = old->interp;
            sensor->delay = old->delay;
            std::copy(old->interval, old->interval + 2, sensor->interval);
        }
        add_copied_element(mjOBJ_SITE, name, copy_name);
        return copy_name;
    }

    mjsBody* body = mjs_asBody(element);
    if (mjs_getParent(element) != world())
        throw std::invalid_argument(function_name + ". Only the bodies of the world can be copied.");
    // Everything on the body gets the same suffix, with which no name can be used
    const std::vector<mjtObj> types = {mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_JOINT, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT};
    std::map<mjtObj, std::set<std::string>> names;
    names[mjOBJ_BODY].insert(name);
    for (const mjtObj& t : types)
        for (mjsElement* e = mjs_firstChild(body, t, 1); e; e = mjs_nextChild(body, e, 1))
            names[t].insert(mjs_getString(mjs_getName(e)));
    // What can refer to them. Those that do not are not copied, so this can skip a number that was free.
    for (const mjtObj& t : {mjOBJ_SENSOR, mjOBJ_ACTUATOR, mjOBJ_TENDON, mjOBJ_EQUALITY, mjOBJ_PAIR, mjOBJ_EXCLUDE, mjOBJ_KEY})
        for (mjsElement* e = mjs_firstElement(spec_, t); e; e = mjs_nextElement(spec_, e))
        {
            std::string object;
            if (t == mjOBJ_SENSOR)
                object = mjs_getString(mjs_asSensor(e)->objname);
            else if (t == mjOBJ_ACTUATOR)
                object = mjs_getString(mjs_asActuator(e)->target);
            if (object.empty() || std::any_of(types.begin(), types.end(), [&](const mjtObj& o) { return names[o].count(object); }))
                names[t].insert(mjs_getString(mjs_getName(e)));
        }
    auto is_used = [&]() {
        if (exists(mjOBJ_BODY, copy_name) || exists(mjOBJ_GEOM, copy_name) || exists(mjOBJ_SITE, copy_name))
            return true;
        for (const auto& [t, all] : names)
            for (const std::string& n : all)
                if (t != mjOBJ_KEY && !n.empty() && exists(t, n + suffix))
                    return true;
        return false;
    };
    int k = 2;
    do
    {
        suffix = "_" + std::to_string(k++);
        copy_name = base + suffix;
    } while (is_used());

    std::set<std::string> old_actuators;
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_ACTUATOR); e; e = mjs_nextElement(spec_, e))
        old_actuators.insert(mjs_getString(mjs_getName(e)));
    const std::set<mjsElement*> old_keyframes = elements_of(spec_, mjOBJ_KEY);

    mjsFrame* frame = mjs_addFrame(world(), nullptr);  // at the origin
    // MuJoCo also copies what refers to other objects, if there are objects with those names and the suffix: e.g., after a copy
    // of a robot, robot_2, the copy box_2 would add its actuators again. Those objects have another name meanwhile.
    std::vector<std::pair<mjsElement*, std::string>> hidden;
    for (const mjtObj& t : {mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_JOINT, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_ACTUATOR, mjOBJ_SENSOR})
        for (mjsElement* e : elements_of(spec_, t))
        {
            const std::string n = mjs_getString(mjs_getName(e));
            if (n.size() > suffix.size() && n.compare(n.size() - suffix.size(), suffix.size(), suffix) == 0 && !names[t].count(n)
                && exists(t, n.substr(0, n.size() - suffix.size())))
                hidden.emplace_back(e, n);
        }
    // It copies the keyframes too, and their new names could be those of others, e.g., up_2 when there are up and up_2
    for (mjsElement* e : old_keyframes)
        hidden.emplace_back(e, mjs_getString(mjs_getName(e)));
    for (std::size_t i = 0; i < hidden.size(); i++)
        mjs_setName(hidden[i].first, ("mujoco_stage_hidden:" + std::to_string(i)).c_str());
    mjs_setDeepCopy(spec_, 1);
    mjsElement* copy = mjs_attach(frame->element, element, "", suffix.c_str());
    mjs_setDeepCopy(spec_, 0);
    for (mjsElement* e : elements_of(spec_, mjOBJ_KEY))
        if (!old_keyframes.count(e))
            mjs_delete(spec_, e);
    for (const auto& [e, n] : hidden)
        mjs_setName(e, n.c_str());
    if (!copy)
        throw std::runtime_error(function_name + ". Failed to copy \"" + name + "\": " + mjs_getError(spec_));
    mjsBody* new_body = mjs_asBody(copy);
    set_pose(new_body->pos, new_body->quat, pose, function_name);
    new_body->alt.type = mjORIENTATION_QUAT;

    // It starts at the same home configuration. The keyframes of the scene keep it at its initial one.
    for (const std::string& joint : names[mjOBJ_JOINT])
        if (const auto it = home_qpos_.find(joint); it != home_qpos_.end())
        {
            const std::vector<double> values = it->second;
            home_qpos_[joint + suffix] = values;
        }
    for (const std::string& actuator : old_actuators)
        if (const auto it = home_ctrl_.find(actuator);
            it != home_ctrl_.end() && !old_actuators.count(actuator + suffix) && exists(mjOBJ_ACTUATOR, actuator + suffix))
        {
            const double value = it->second;
            home_ctrl_[actuator + suffix] = value;
        }
    if (copy_name != name + suffix)
    {
        rename_body(name + suffix, copy_name);
        renamed_bodies_.erase(copy_name);  // it is new
    }
    for (const std::string& body : names[mjOBJ_BODY])
    {
        if (body.empty())
            continue;
        const auto copied = copied_bodies_.find(body);
        const auto renamed = renamed_bodies_.find(body);
        copied_bodies_[body == name ? copy_name : body + suffix] = copied != copied_bodies_.end()     ? copied->second
                                                                   : renamed != renamed_bodies_.end() ? renamed->second
                                                                                                      : body;
    }
    for (const mjtObj& t : {mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_SITE})
        for (const std::string& n : names[t])
            if (!n.empty())
                add_copied_element(t, n, n + suffix);
    return copy_name;
}

std::vector<mjsGeom*> SceneBuilder::Impl::geoms_of(const std::string& bodyname, const std::string& function_name) const
{
    if (bodyname.empty())
        throw std::invalid_argument(function_name + ". The name of the body is empty.");
    std::vector<mjsGeom*> geoms;
    if (mjsBody* body = mjs_findBody(spec_, bodyname.c_str()))
    {
        for (mjsElement* element = mjs_firstChild(body, mjOBJ_GEOM, 0); element;
             element = mjs_nextChild(body, element, 0))
            geoms.push_back(mjs_asGeom(element));
        if (geoms.empty())
            throw std::invalid_argument(function_name + ". The body \"" + bodyname + "\" has no geometries.");
    }
    else if (mjsElement* element = mjs_findElement(spec_, mjOBJ_GEOM, bodyname.c_str()))
        geoms.push_back(mjs_asGeom(element));  // the floor, which is a geometry of the world
    else
        throw std::invalid_argument(function_name + ". There is no body \"" + bodyname + "\" in the scene.");
    return geoms;
}

std::vector<SceneBuilder::Impl::Look> SceneBuilder::Impl::looks_of(const std::string& name,
                                                                                    const ELEMENT& type,
                                                                                    const std::string& function_name) const
{
    if (type == ELEMENT::CAMERA || type == ELEMENT::LIGHT)
        throw std::invalid_argument(function_name + ". The cameras and the lights have no material.");
    if (type == ELEMENT::JOINT || type == ELEMENT::ACTUATOR || type == ELEMENT::CONSTRAINT)
        throw std::invalid_argument(function_name + ". Only the bodies and the sites have a material.");
    mjsElement* element = name.empty() || type == ELEMENT::BODY ? nullptr
                                                                : mjs_findElement(spec_, mjOBJ_SITE, name.c_str());
    const bool other = type == ELEMENT::ANY
                       && (mjs_findBody(spec_, name.c_str()) || mjs_findElement(spec_, mjOBJ_GEOM, name.c_str()));
    if (element && !other)
    {
        mjsSite* site = mjs_asSite(element);
        return {{site->material, site->rgba}};
    }
    if (type == ELEMENT::SITE)
        throw std::invalid_argument(function_name + ". There is no site \"" + name + "\" in the scene.");
    std::vector<Look> looks;
    for (mjsGeom* geom : geoms_of(name, function_name))
        looks.push_back({geom->material, geom->rgba});
    return looks;
}

std::vector<std::string> SceneBuilder::Impl::materials_of(const std::string& name, const ELEMENT& type) const
{
    std::vector<std::string> materials;
    for (const Look& look : looks_of(name, type, "materials_of"))
        materials.push_back(*look.material);
    return materials;
}

void SceneBuilder::Impl::restore_materials(const std::string& name, const ELEMENT& type,
                                           const std::vector<std::string>& materials)
{
    const std::vector<Look> looks = looks_of(name, type, "restore_materials");
    if (looks.size() != materials.size())
        throw std::invalid_argument("\"" + name + "\" has other geometries now.");
    for (std::size_t i = 0; i < looks.size(); i++)
        mjs_setString(looks[i].material, materials[i].c_str());
}

std::vector<std::array<float, 4>> SceneBuilder::Impl::colors_of(const std::string& name, const ELEMENT& type) const
{
    std::vector<std::array<float, 4>> colors;
    for (const Look& look : looks_of(name, type, "colors_of"))
        colors.push_back({look.rgba[0], look.rgba[1], look.rgba[2], look.rgba[3]});
    return colors;
}

void SceneBuilder::Impl::restore_colors(const std::string& name, const ELEMENT& type,
                                        const std::vector<std::array<float, 4>>& colors)
{
    const std::vector<Look> looks = looks_of(name, type, "restore_colors");
    if (looks.size() != colors.size())
        throw std::invalid_argument("\"" + name + "\" has other geometries now.");
    for (std::size_t i = 0; i < looks.size(); i++)
        std::copy(colors[i].begin(), colors[i].end(), looks[i].rgba);
}

// MuJoCo replaces exactly this gray, its default color, with the color of the material
static bool is_default_color(const float rgba[4])
{
    return rgba[0] == 0.5f && rgba[1] == 0.5f && rgba[2] == 0.5f && rgba[3] == 1.0f;
}

void SceneBuilder::Impl::set_rgba(const Look& look, const float rgba[4])
{
    const bool is_default = is_default_color(rgba);
    std::copy(rgba, rgba + 4, look.rgba);
    if (!look.material->empty() && is_default)
        look.rgba[0] = 0.501f;
}

const mjsMaterial* SceneBuilder::Impl::find_material(const std::string& name) const
{
    mjsElement* element = name.empty() ? nullptr : mjs_findElement(spec_, mjOBJ_MATERIAL, name.c_str());
    return element ? mjs_asMaterial(element) : nullptr;
}

std::array<float, 4> SceneBuilder::Impl::drawn_color(const Look& look) const
{
    const mjsMaterial* material = is_default_color(look.rgba) ? find_material(*look.material) : nullptr;
    const float* rgba = material ? material->rgba : look.rgba;
    return {rgba[0], rgba[1], rgba[2], rgba[3]};
}

void SceneBuilder::Impl::change_material(const Look& look, const std::string& new_name,
                                         const std::function<void(mjsMaterial*)>& change)
{
    // The materials are shared (also by other bodies), so each combination is another one
    if (!find_material(new_name))
    {
        mjsMaterial* material = mjs_addMaterial(spec_, nullptr);
        mjs_setName(material->element, new_name.c_str());
        if (const mjsMaterial* old = find_material(*look.material))
        {
            *material->textures = *old->textures;
            material->texuniform = old->texuniform;
            std::copy(old->texrepeat, old->texrepeat + 2, material->texrepeat);
            material->emission = old->emission;
            material->specular = old->specular;
            material->shininess = old->shininess;
            material->reflectance = old->reflectance;
            material->metallic = old->metallic;
            material->roughness = old->roughness;
            std::copy(old->rgba, old->rgba + 4, material->rgba);
        }
        else  // the default color of the geometries and the sites, which MuJoCo replaces with that of the material
        {
            const float rgba[4] = {0.5f, 0.5f, 0.5f, 1.0f};
            std::copy(rgba, rgba + 4, material->rgba);
        }
        change(material);
    }
    mjs_setString(look.material, new_name.c_str());
}

mjsGeom* SceneBuilder::Impl::object_geom(const std::string& name) const
{
    mjsBody* body = name.empty() || name == "world" ? nullptr : mjs_findBody(spec_, name.c_str());
    if (!body)
        throw std::invalid_argument("There is no body \"" + name + "\" in the scene.");
    mjsElement* geom = mjs_firstChild(body, mjOBJ_GEOM, 0);
    return !geom || mjs_nextChild(body, geom, 0) ? nullptr : mjs_asGeom(geom);
}

bool SceneBuilder::Impl::has_joints(mjsBody* body)
{
    for (mjsElement* e = mjs_firstChild(body, mjOBJ_JOINT, 1); e; e = mjs_nextChild(body, e, 1))
        if (mjs_asJoint(e)->type != mjJNT_FREE)
            return true;
    return false;
}

double SceneBuilder::Impl::object_mass(const mjsGeom* geom, const mjsBody* body) const
{
    const bool has_inertia = body->explicitinertial && spec_->compiler.inertiafromgeom != mjINERTIAFROMGEOM_TRUE && body->mass > 0;
    return has_inertia ? body->mass : geom->mass;
}

// It keeps its center of mass
static void scale_inertia(mjsBody* body, const double& factor)
{
    body->mass *= factor;
    for (double& value : body->inertia)
        value *= factor;
    for (double& value : body->fullinertia)
        value *= factor;
}

void SceneBuilder::Impl::edit_object(const std::string& name, const ObjectEdit& edit)
{
    const std::string function_name = "Bad call in SceneBuilder::edit_object";
    mjsGeom* geom = object_geom(name);
    if (!geom)
        throw std::invalid_argument(function_name + ". \"" + name + "\" is not an object with only one geometry.");
    mjsBody* body = mjs_findBody(spec_, name.c_str());
    if (edit.new_shape)
    {
        const int sizes = edit.shape == mjGEOM_SPHERE ? 1 : edit.shape == mjGEOM_CAPSULE || edit.shape == mjGEOM_CYLINDER ? 2 : 3;
        for (int k = 0; k < sizes; k++)
            if (!(edit.size[k] > 0))
                throw std::invalid_argument(function_name + ". The size must be positive.");
        geom->type = edit.shape;
        std::copy(edit.size, edit.size + 3, geom->size);
        // Its ends (fromto), if it had them, are now its pose and its size
        geom->fromto[0] = std::numeric_limits<double>::quiet_NaN();
        std::copy(edit.geom_pos, edit.geom_pos + 3, geom->pos);
        std::copy(edit.geom_quat, edit.geom_quat + 4, geom->quat);
        geom->alt.type = mjORIENTATION_QUAT;
    }
    if (edit.new_color)
        set_rgba({geom->material, geom->rgba}, edit.rgba);
    if (edit.new_friction)
        geom->friction[0] = edit.friction;
    if (edit.new_collisions)
        geom->contype = geom->conaffinity = edit.collides ? 1 : 0;
    if (edit.new_body)
    {
        if (mjs_getParent(body->element) != world())
            throw std::invalid_argument(function_name + ". An object on a body must be FIXED.");
        if (mjsElement* joint = mjs_firstChild(body, mjOBJ_JOINT, 0))
        {
            if (mjs_asJoint(joint)->type != mjJNT_FREE)
                throw std::invalid_argument(function_name + ". \"" + name + "\" is moved by its joints.");
            mjs_delete(spec_, joint);
        }
        body->mocap = edit.body == BODY::KINEMATIC;
        if (edit.body == BODY::FREE)
            mjs_addFreeJoint(body);
        else
            home_free_pose_.erase(name);
        set_pose(body->pos, body->quat, edit.pose, function_name);
        body->alt.type = mjORIENTATION_QUAT;
        new_body_types_ = true;
    }
    if (edit.new_mass || edit.new_shape || (edit.new_body && edit.body == BODY::FREE))
    {
        // The mass is that of the geometry, and MuJoCo computes the inertia with its shape
        if (!edit.default_mass)
        {
            if (!(edit.mass >= 0) || (edit.body == BODY::FREE && !(edit.mass > 0)))
                throw std::invalid_argument(function_name + ". The mass must be positive.");
            geom->mass = edit.mass;
            // That of a file can have an inertia that is not that of its shape
            if (body->explicitinertial && !edit.new_shape && body->mass > 0 && edit.mass > 0)
            {
                scale_inertia(body, edit.mass/body->mass);
                return;
            }
        }
        set_automatic_inertia(body);
    }
}

void SceneBuilder::Impl::set_automatic_inertia(mjsBody* body)
{
    mjsBody automatic;
    mjs_defaultBody(&automatic);
    set_inertia(automatic, body);
}

void SceneBuilder::Impl::set_geom_pose(mjsGeom* geom, const DQ& pose, const std::string& function_name)
{
    // Some files have it in a frame, which is also in the body
    DQ local = pose;
    std::vector<const mjsFrame*> frames;
    for (const mjsFrame* frame = mjs_getFrame(geom->element); frame; frame = mjs_getFrame(frame->element))
        frames.insert(frames.begin(), frame);
    for (const mjsFrame* frame : frames)
    {
        mjtNum qpos[7] = {frame->pos[0], frame->pos[1], frame->pos[2], frame->quat[0], frame->quat[1], frame->quat[2], frame->quat[3]};
        const mjsCompiler* compiler = mjs_getCompiler(geom->element);
        if (const char* error = frame->alt.type == mjORIENTATION_QUAT
                                    ? nullptr : mjs_resolveOrientation(qpos + 3, compiler->degree, compiler->eulerseq, &frame->alt))
            throw std::runtime_error(function_name + ". " + error);
        local = conj(pose_from_qpos(qpos))*local;
    }
    set_pose(geom->pos, geom->quat, normalize(local), function_name);
    geom->alt.type = mjORIENTATION_QUAT;
}

void SceneBuilder::Impl::check_size(const SITE_SHAPE& shape, const Vector3d& size, const std::string& function_name)
{
    const int sizes = shape == SITE_SHAPE::SPHERE ? 1 : shape == SITE_SHAPE::CAPSULE || shape == SITE_SHAPE::CYLINDER ? 2 : 3;
    for (int k = 0; k < sizes; k++)
        if (!std::isfinite(size(k)) || !(size(k) > 0))
            throw std::invalid_argument(function_name + ". The size must be positive.");
}

std::vector<mjsBody*> SceneBuilder::Impl::bodies_of_object(const std::string& name, const std::string& function_name) const
{
    mjsBody* root = name.empty() || name == "world" ? nullptr : mjs_findBody(spec_, name.c_str());
    if (!root)
        throw std::invalid_argument(function_name + ". There is no body \"" + name + "\" in the scene.");
    std::vector<mjsBody*> bodies = {root};
    for (std::size_t i = 0; i < bodies.size(); i++)
    {
        mjsBody* body = bodies[i];
        for (mjsElement* e = mjs_firstChild(body, mjOBJ_BODY, 0); e; e = mjs_nextChild(body, e, 0))
            bodies.push_back(mjs_asBody(e));
        for (mjsElement* e = mjs_firstChild(body, mjOBJ_JOINT, 0); e; e = mjs_nextChild(body, e, 0))
            if (i > 0 || mjs_asJoint(e)->type != mjJNT_FREE)
                throw std::invalid_argument(function_name + ". \"" + name + "\" has joints. Only the objects can be changed, not the robots.");
        for (mjsElement* e = mjs_firstChild(body, mjOBJ_LIGHT, 0); e; e = mjs_nextChild(body, e, 0))
            if (mjs_asLight(e)->type == mjLIGHT_IMAGE)
                throw std::invalid_argument(function_name + ". \"" + name + "\" is an environment.");
    }
    return bodies;
}

void SceneBuilder::Impl::set_total_mass(const std::string& name, const double& mass, const std::string& function_name)
{
    mjsBody* root = name.empty() || name == "world" ? nullptr : mjs_findBody(spec_, name.c_str());
    const bool is_link = root && has_joints(root);
    const std::vector<mjsBody*> bodies = is_link ? std::vector<mjsBody*>{root} : bodies_of_object(name, function_name);
    const bool from_geoms = spec_->compiler.inertiafromgeom == mjINERTIAFROMGEOM_TRUE;
    // Its mass now. That of a geometry can be given by its density: then MuJoCo has to compute it
    double total = 0;
    for (mjsBody* body : bodies)
        if (body->explicitinertial && !from_geoms)
            total += body->mass;
        else
            for (mjsElement* e = mjs_firstChild(body, mjOBJ_GEOM, 0); e; e = mjs_nextChild(body, e, 0))
                total += mjs_asGeom(e)->mass;
    if (!std::isfinite(total))
    {
        ScopedModel copy;
        copy.spec = mj_copySpec(spec_);
        ScopedVFS vfs;
        for (const auto& [asset, content] : assets_)
            if (!vfs.add(asset, content.data(), content.size()))
                throw std::runtime_error(function_name + ". Failed to read the file \"" + asset + "\".");
        copy.model = copy.spec ? mj_compile(copy.spec, &vfs.vfs) : nullptr;
        if (!copy.model)
            throw std::runtime_error(function_name + ". Invalid scene: " + (copy.spec ? mjs_getError(copy.spec) : "it was not copied"));
        total = (is_link ? copy.model->body_mass : copy.model->body_subtreemass)[mj_name2id(copy.model, mjOBJ_BODY, name.c_str())];
    }
    if (!(total > 0))
        throw std::invalid_argument(function_name + ". None of the geometries of \"" + name + "\" has a mass.");
    const double factor = mass/total;
    for (mjsBody* body : bodies)
    {
        for (mjsElement* e = mjs_firstChild(body, mjOBJ_GEOM, 0); e; e = mjs_nextChild(body, e, 0))
        {
            mjs_asGeom(e)->mass *= factor;  // it is NaN if its density gives it
            mjs_asGeom(e)->density *= factor;
        }
        if (body->explicitinertial)
            scale_inertia(body, factor);
    }
}

std::string SceneBuilder::Impl::scaled_mesh(const std::string& name, const Vector3d& factors)
{
    const mjsMesh* old = mjs_asMesh(mjs_findElement(spec_, mjOBJ_MESH, name.c_str()));
    double scale[3];
    for (int k = 0; k < 3; k++)
        scale[k] = old->scale[k]*factors[k];
    // Its name has its scale, instead of that of the old one. The objects with the same mesh and scale share it
    static const std::regex suffix("_by(_[-+.e0-9]+){3}$");
    char text[96];
    std::snprintf(text, sizeof(text), "_by_%.6g_%.6g_%.6g", scale[0], scale[1], scale[2]);
    const std::string base = std::regex_replace(name, suffix, "") + text;
    std::string new_name = base;
    for (int i = 2; mjsElement* element = mjs_findElement(spec_, mjOBJ_MESH, new_name.c_str()); i++)
    {
        const mjsMesh* mesh = mjs_asMesh(element);
        if (*mesh->file == *old->file && *mesh->uservert == *old->uservert && std::equal(scale, scale + 3, mesh->scale))
            return new_name;
        new_name = base + "_" + std::to_string(i);
    }
    mjsMesh* mesh = mjs_addMesh(spec_, nullptr);
    mjs_setName(mesh->element, new_name.c_str());
    *mesh->content_type = *old->content_type;
    *mesh->file = *old->file;
    std::copy(old->refpos, old->refpos + 3, mesh->refpos);
    std::copy(old->refquat, old->refquat + 4, mesh->refquat);
    std::copy(scale, scale + 3, mesh->scale);
    mesh->inertia = old->inertia;
    mesh->smoothnormal = old->smoothnormal;
    mesh->needsdf = old->needsdf;
    mesh->needhull = old->needhull;
    mesh->maxhullvert = old->maxhullvert;
    *mesh->uservert = *old->uservert;
    *mesh->usernormal = *old->usernormal;
    *mesh->usertexcoord = *old->usertexcoord;
    *mesh->userface = *old->userface;
    *mesh->userfacenormal = *old->userfacenormal;
    *mesh->userfacetexcoord = *old->userfacetexcoord;
    *mesh->usernode = *old->usernode;
    *mesh->usertet = *old->usertet;
    *mesh->material = *old->material;
    mesh->octree_maxdepth = old->octree_maxdepth;
    return new_name;
}

void SceneBuilder::Impl::scale_object(const std::string& name, const Vector3d& factors, const std::string& function_name)
{
    using Matrix = Matrix<double, 3, 3, RowMajor>;
    mjsBody* root = mjs_findBody(spec_, name.c_str());
    auto refuse = [&](const std::string& reason) {
        throw std::invalid_argument(function_name + ". \"" + name + "\" cannot be scaled: " + reason);
    };
    auto children = [](mjsBody* body, const mjtObj& type) {
        std::vector<mjsElement*> elements;
        for (mjsElement* e = mjs_firstChild(body, type, 0); e; e = mjs_nextChild(body, e, 0))
            elements.push_back(e);
        return elements;
    };
    auto matrix_of = [this](const double quat[4], const mjsOrientation& alt) {
        double q[4];
        std::copy(quat, quat + 4, q);
        if (alt.type != mjORIENTATION_QUAT)
            mjs_resolveOrientation(q, spec_->compiler.degree, spec_->compiler.eulerseq, &alt);
        return Matrix(Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix());
    };
    // The axes of a shape, which can be given by its ends
    auto matrix_of_shape = [&](const double fromto[6], const double quat[4], const mjsOrientation& alt) {
        if (!std::isfinite(fromto[0]))
            return matrix_of(quat, alt);
        mjtNum axis[3], q[4];
        mju_sub3(axis, fromto, fromto + 3);
        mju_quatZ2Vec(q, axis);
        return Matrix(Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix());
    };

    std::vector<mjsGeom*> geoms;
    for (mjsBody* body : bodies_of_object(name, function_name))
        for (mjsElement* e : children(body, mjOBJ_GEOM))
            geoms.push_back(mjs_asGeom(e));
    if (geoms.empty())
        refuse("it has no geometries.");
    for (const mjsGeom* geom : geoms)
        if (geom->type == mjGEOM_PLANE || geom->type == mjGEOM_HFIELD || geom->type == mjGEOM_SDF)
            refuse("it has a plane, a terrain or an SDF.");

    // The change of the points of the object, in the frame of its body: a scale along the axes of its shape, if it has only one
    Matrix axes = Matrix::Identity();
    if (geoms.size() == 1 && geoms[0]->type != mjGEOM_MESH && mjs_getParent(geoms[0]->element) == root)
    {
        axes = matrix_of_shape(geoms[0]->fromto, geoms[0]->quat, geoms[0]->alt);
        for (const mjsFrame* f = mjs_getFrame(geoms[0]->element); f; f = mjs_getFrame(f->element))
            axes = matrix_of(f->quat, f->alt)*axes;
    }

    // The changes are made at the end, if all of them can be made
    AxisTies ties;
    std::vector<std::function<void()>> changes;
    std::set<mjsElement*> frames;
    auto move = [&changes](double* point, const Matrix& change) {
        changes.push_back([point, change] {
            const Vector3d p = change*Vector3d(point[0], point[1], point[2]);
            std::copy(p.data(), p.data() + 3, point);
        });
    };
    // to_axes: the axes of a body in those of the object
    std::function<void(mjsBody*, const Matrix&)> add_body = [&](mjsBody* body, const Matrix& to_axes) {
        // The axes of the frame (<frame>) of an element, whose position also changes, or those of the body
        std::function<Matrix(mjsElement*)> parent_axes = [&](mjsElement* element) -> Matrix {
            mjsFrame* frame = mjs_getFrame(element);
            if (!frame)
                return to_axes;
            const Matrix parent = parent_axes(frame->element);
            if (frames.insert(frame->element).second)
                move(frame->pos, parent.transpose()*factors.asDiagonal()*parent);
            return parent*matrix_of(frame->quat, frame->alt);
        };
        auto change_in = [&](const Matrix& parent) { return Matrix(parent.transpose()*factors.asDiagonal()*parent); };
        // The position and the size of a geometry or a site
        auto add_shape = [&](auto* shape, const bool& is_mark) {
            const Matrix parent = parent_axes(shape->element), mat = parent*matrix_of_shape(shape->fromto, shape->quat, shape->alt);
            Vector3d own;
            factors_of_shape(mat.data(), factors.data(), own.data());
            if (is_mark)  // a site: it does not limit how the object is scaled
            {
                AxisTies of_site;
                of_site.add(mat.data(), shape->type);
                if (!of_site.allow(factors.data()))
                    own.fill(std::cbrt(factors.prod()));
            }
            else
                ties.add(mat.data(), shape->type);
            move(shape->pos, change_in(parent));
            if (std::isfinite(shape->fromto[0]))
            {
                move(shape->fromto, change_in(parent));
                move(shape->fromto + 3, change_in(parent));
            }
            changes.push_back([this, shape, own] {
                scale_size(shape->type, own.data(), shape->size);
                if (!shape->meshname->empty())
                    mjs_setString(shape->meshname, scaled_mesh(*shape->meshname, own).c_str());
            });
            return own;
        };
        for (mjsElement* e : children(body, mjOBJ_GEOM))
        {
            mjsGeom* geom = mjs_asGeom(e);
            double size[3] = {geom->size[0], geom->size[1], geom->size[2]};
            if (std::isfinite(geom->fromto[0]))
                size[1] = 0.5*mju_dist3(geom->fromto, geom->fromto + 3);
            const Vector3d own = add_shape(geom, false);
            const double volume = volume_factor(geom->type, size, own.data());
            changes.push_back([geom, volume] { geom->mass *= volume; });  // it is NaN if its density gives it
        }
        for (mjsElement* e : children(body, mjOBJ_SITE))
            add_shape(mjs_asSite(e), true);
        for (mjsElement* e : children(body, mjOBJ_CAMERA))
            move(mjs_asCamera(e)->pos, change_in(parent_axes(e)));
        for (mjsElement* e : children(body, mjOBJ_LIGHT))
            move(mjs_asLight(e)->pos, change_in(parent_axes(e)));
        if (body->explicitinertial)
        {
            // From the inertia to the second moments of the mass, which change as the points
            const bool is_full = std::isfinite(body->fullinertia[0]);
            const double* f = body->fullinertia;
            Matrix inertia;
            if (is_full)
                inertia << f[0], f[3], f[4], f[3], f[1], f[5], f[4], f[5], f[2];
            else
            {
                const Matrix r = matrix_of(body->iquat, body->ialt);
                inertia = r*Vector3d(body->inertia[0], body->inertia[1], body->inertia[2]).asDiagonal()*r.transpose();
            }
            const Matrix change = change_in(to_axes);
            const double volume = factors.prod();
            const Matrix moments = volume*change*(0.5*inertia.trace()*Matrix::Identity() - inertia)*change.transpose();
            const SelfAdjointEigenSolver<Matrix3d> solver(Matrix3d(moments.trace()*Matrix::Identity() - moments));
            Matrix3d r = solver.eigenvectors();
            if (r.determinant() < 0)
                r.col(0) *= -1;
            const Quaterniond q(r);
            const Vector3d values = solver.eigenvalues();
            move(body->ipos, change);
            changes.push_back([body, volume, q, values] {
                body->mass *= volume;
                std::copy(values.data(), values.data() + 3, body->inertia);
                body->fullinertia[0] = std::numeric_limits<double>::quiet_NaN();
                body->ialt.type = mjORIENTATION_QUAT;
                const double quat[4] = {q.w(), q.x(), q.y(), q.z()};
                std::copy(quat, quat + 4, body->iquat);
            });
        }
        for (mjsElement* e : children(body, mjOBJ_BODY))
        {
            mjsBody* child = mjs_asBody(e);
            const Matrix parent = parent_axes(e);
            move(child->pos, change_in(parent));
            add_body(child, parent*matrix_of(child->quat, child->alt));
        }
    };
    add_body(root, axes.transpose());
    if (!ties.allow(factors.data()))
        refuse("its shapes do not allow a different factor for each of these axes. Use the same one.");

    const std::set<mjsElement*> assets_before = used_assets(spec_);
    for (const auto& change : changes)
        change();
    // The meshes that only this object used are not needed any more
    const std::set<mjsElement*> assets_after = used_assets(spec_);
    for (mjsElement* e : assets_before)
        if (!assets_after.count(e))
            mjs_delete(spec_, e);
}

void SceneBuilder::Impl::set_inertia(const mjsBody& from, mjsBody* to)
{
    to->mass = from.mass;
    std::copy(from.ipos, from.ipos + 3, to->ipos);
    std::copy(from.iquat, from.iquat + 4, to->iquat);
    std::copy(from.inertia, from.inertia + 3, to->inertia);
    to->ialt = from.ialt;
    std::copy(from.fullinertia, from.fullinertia + 6, to->fullinertia);
    to->explicitinertial = from.explicitinertial;
}

SceneBuilder::Impl::ObjectValues SceneBuilder::Impl::object_values(const std::string& name) const
{
    const mjsGeom* geom = object_geom(name);
    if (!geom)
        throw std::invalid_argument("\"" + name + "\" is not an object with only one geometry.");
    return {*geom, *mjs_findBody(spec_, name.c_str())};
}

void SceneBuilder::Impl::set_object_values(const std::string& name, const ObjectValues& values)
{
    mjsGeom* geom = object_geom(name);
    if (!geom)
        throw std::invalid_argument("\"" + name + "\" is not an object with only one geometry.");
    // What edit_object() does not change stays, and also what belongs to this geometry (the texts)
    geom->type = values.geom.type;
    std::copy(values.geom.pos, values.geom.pos + 3, geom->pos);
    std::copy(values.geom.quat, values.geom.quat + 4, geom->quat);
    geom->alt = values.geom.alt;
    std::copy(values.geom.fromto, values.geom.fromto + 6, geom->fromto);
    std::copy(values.geom.size, values.geom.size + 3, geom->size);
    geom->contype = values.geom.contype;
    geom->conaffinity = values.geom.conaffinity;
    std::copy(values.geom.friction, values.geom.friction + 3, geom->friction);
    geom->mass = values.geom.mass;
    std::copy(values.geom.rgba, values.geom.rgba + 4, geom->rgba);
    set_inertia(values.body, mjs_findBody(spec_, name.c_str()));
}

void SceneBuilder::Impl::rename_camera(const std::string& name, const std::string& new_name)
{
    if (name == new_name)
        return;
    check_name_is_free(mjOBJ_CAMERA, new_name);
    mjsElement* element = mjs_findElement(spec_, mjOBJ_CAMERA, name.c_str());
    if (!element)
        throw std::invalid_argument("There is no camera \"" + name + "\" in the scene.");
    mjs_setName(element, new_name.c_str());
    add_renamed_element(mjOBJ_CAMERA, name, new_name);
}

std::vector<std::pair<std::string, double>> SceneBuilder::Impl::take_keyframes()
{
    std::vector<std::pair<std::string, double>> keyframes;
    while (mjsElement* e = mjs_firstElement(spec_, mjOBJ_KEY))
    {
        keyframes.emplace_back(mjs_getString(mjs_getName(e)), mjs_asKey(e)->time);
        if (mjs_delete(spec_, e) != 0)
            throw std::runtime_error(std::string("Failed to remove a keyframe: ") + mjs_getError(spec_));
    }
    return keyframes;
}

void SceneBuilder::Impl::add_empty_keyframes(const std::vector<std::pair<std::string, double>>& keyframes)
{
    for (const auto& [name, time] : keyframes)
    {
        mjsKey* key = mjs_addKey(spec_);
        if (!name.empty())
            mjs_setName(key->element, name.c_str());
        key->time = time;
    }
}

void SceneBuilder::Impl::attach_body(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    const std::string function_name = "Bad call in SceneBuilder::attach_body";
    mjsBody* body = name.empty() || name == "world" ? nullptr : mjs_findBody(spec_, name.c_str());
    if (!body)
        throw std::invalid_argument(function_name + ". There is no body \"" + name + "\" in the scene.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    mjsBody* parent = body_or_world(parent_body, function_name);
    for (mjsBody* b = parent; b != world(); b = mjs_getParent(b->element))
        if (b == body)
            throw std::invalid_argument(function_name + ". \"" + parent_body + "\" is on the body \"" + name + "\", so it cannot "
                                        "carry it.");
    auto free_joint_of = [](mjsBody* b) -> mjsElement* {
        mjsElement* joint = mjs_firstChild(b, mjOBJ_JOINT, 0);
        return joint && mjs_asJoint(joint)->type == mjJNT_FREE ? joint : nullptr;
    };
    if (parent == world() && (body->mocap || free_joint_of(body)))
        throw std::invalid_argument(function_name + ". \"" + name + "\" is already in the world. Its pose is that of "
                                    "Simulator::set_initial_pose().");

    // MuJoCo cannot move a body: a copy takes its place, and its names, by which what refers to it (sensors, actuators, tendons,
    // welds, ...) finds it when the original one is deleted
    const auto keyframes = take_keyframes();
    const std::vector<mjtObj> users = {mjOBJ_SENSOR, mjOBJ_ACTUATOR, mjOBJ_TENDON, mjOBJ_EQUALITY, mjOBJ_PAIR, mjOBJ_EXCLUDE,
                                       mjOBJ_TUPLE, mjOBJ_SKIN, mjOBJ_FLEX};
    std::map<mjtObj, std::set<mjsElement*>> users_before;
    for (const mjtObj& type : users)
        users_before[type] = elements_of(spec_, type);
    const std::string suffix = ":mujoco_stage_moved";
    mjsFrame* frame = mjs_addFrame(parent, nullptr);  // at the origin
    mjs_setDeepCopy(spec_, 1);
    mjsElement* copy = mjs_attach(frame->element, body->element, "", suffix.c_str());
    mjs_setDeepCopy(spec_, 0);
    if (!copy)
    {
        const std::string message = mjs_getError(spec_);
        mjs_delete(spec_, frame->element);
        add_empty_keyframes(keyframes);
        throw std::runtime_error(function_name + ". Failed to move \"" + name + "\": " + message);
    }
    for (const mjtObj& type : users)
        for (mjsElement* e : elements_of(spec_, type))
            if (!users_before[type].count(e))
                mjs_delete(spec_, e);

    auto for_each_element = [](mjsBody* b, const std::function<void(mjsElement*)>& f) {
        std::vector<mjsElement*> elements = {b->element};
        for (const mjtObj& type : {mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_JOINT, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT})
            for (mjsElement* e = mjs_firstChild(b, type, 1); e; e = mjs_nextChild(b, e, 1))
                elements.push_back(e);
        for (mjsElement* e : elements)
            f(e);
    };
    int count = 0;
    for_each_element(body, [&](mjsElement* e) {
        if (!mjs_getName(e)->empty())
            mjs_setName(e, ("mujoco_stage_hidden:" + std::to_string(count++)).c_str());
    });
    auto without_suffix = [&suffix](const std::string& text) {
        const bool has_it = text.size() > suffix.size() && text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
        return has_it ? text.substr(0, text.size() - suffix.size()) : text;
    };
    mjsBody* moved = mjs_asBody(copy);
    for_each_element(moved, [&](mjsElement* e) {
        if (!mjs_getName(e)->empty())
            mjs_setName(e, without_suffix(*mjs_getName(e)).c_str());
        mjString* target = e->elemtype == mjOBJ_CAMERA  ? mjs_asCamera(e)->targetbody
                           : e->elemtype == mjOBJ_LIGHT ? mjs_asLight(e)->targetbody
                                                        : nullptr;
        if (target && !target->empty())
            mjs_setString(target, without_suffix(*target).c_str());
    });
    if (mjs_delete(spec_, body->element) != 0)
        throw std::runtime_error(function_name + ". Failed to move \"" + name + "\": " + mjs_getError(spec_));

    // Only the bodies of the world can be FREE or KINEMATIC
    if (mjsElement* joint = free_joint_of(moved))
    {
        if (const std::string joint_name = *mjs_getName(joint); !joint_name.empty())
            remove_users(mjOBJ_JOINT, joint_name, function_name);
        mjs_delete(spec_, joint);
    }
    moved->mocap = 0;
    home_free_pose_.erase(name);
    set_pose(moved->pos, moved->quat, pose, function_name);
    moved->alt.type = mjORIENTATION_QUAT;
    update_joint_exclude(moved);
    add_empty_keyframes(keyframes);
    attached_bodies_.insert(name);
    retyped_bodies_.erase(name);
    new_body_types_ = true;
}

void SceneBuilder::Impl::update_joint_exclude(mjsBody* body)
{
    const std::string name = *mjs_getName(body->element);
    for (mjsElement* e : elements_of(spec_, mjOBJ_EXCLUDE))
    {
        const mjsExclude* exclude = mjs_asExclude(e);
        if (mjs_getName(e)->find(joint_exclude_) == std::string::npos || (*exclude->bodyname1 != name && *exclude->bodyname2 != name))
            continue;
        // MuJoCo writes them in the order of their bodies. Those of what it carries are not its own
        const mjsBody* other = mjs_findBody(spec_, (*exclude->bodyname1 == name ? exclude->bodyname2 : exclude->bodyname1)->c_str());
        if (!other || mjs_getParent(other->element) != body)
            mjs_delete(spec_, e);
    }
    mjsBody* parent = mjs_getParent(body->element);
    const mjsElement* joint = mjs_firstChild(body, mjOBJ_JOINT, 0);
    if (!joint || name.empty() || parent == world() || mjs_getName(parent->element)->empty())
        return;
    std::string exclude_name = joint_exclude_ + name;
    for (int k = 2; mjs_findElement(spec_, mjOBJ_EXCLUDE, exclude_name.c_str()); k++)
        exclude_name = joint_exclude_ + name + "_" + std::to_string(k);
    mjsExclude* exclude = mjs_addExclude(spec_);
    mjs_setName(exclude->element, exclude_name.c_str());
    mjs_setString(exclude->bodyname1, name.c_str());
    mjs_setString(exclude->bodyname2, mjs_getName(parent->element)->c_str());
}

void SceneBuilder::Impl::update_connection_excludes()
{
    const std::string text = connection_exclude_;
    for (mjsElement* e : elements_of(spec_, mjOBJ_EXCLUDE))
    {
        std::string name = *mjs_getName(e);
        const std::size_t at = name.find(text);
        if (at == std::string::npos)
            continue;
        name.erase(at, text.size());
        mjsElement* connection = mjs_findElement(spec_, mjOBJ_EQUALITY, name.c_str());
        const mjsEquality* equality = connection ? mjs_asEquality(connection) : nullptr;
        mjsElement *site = nullptr, *other_site = nullptr;
        if (equality && equality->objtype == mjOBJ_SITE)
        {
            site = mjs_findElement(spec_, mjOBJ_SITE, equality->name1->c_str());
            other_site = mjs_findElement(spec_, mjOBJ_SITE, equality->name2->c_str());
        }
        if (!site || !other_site)
        {
            mjs_delete(spec_, e);
            continue;
        }
        mjsExclude* exclude = mjs_asExclude(e);
        mjs_setString(exclude->bodyname1, mjs_getName(mjs_getParent(site)->element)->c_str());
        mjs_setString(exclude->bodyname2, mjs_getName(mjs_getParent(other_site)->element)->c_str());
    }
}

mjsGeom* SceneBuilder::Impl::geometry_of(const std::string& bodyname, const int& geometry, const std::string& function_name) const
{
    const std::vector<mjsGeom*> geoms = geoms_of(bodyname, function_name);
    if (geometry < 0 || geometry >= static_cast<int>(geoms.size()))
        throw std::invalid_argument(function_name + ". \"" + bodyname + "\" has no geometry " + std::to_string(geometry)
                                    + ": it has " + std::to_string(geoms.size()) + ".");
    return geoms[static_cast<std::size_t>(geometry)];
}

void SceneBuilder::Impl::replace_ends(mjsGeom* geom)
{
    if (!std::isfinite(geom->fromto[0]))
        return;
    mjtNum axis[3];
    mju_sub3(axis, geom->fromto, geom->fromto + 3);
    for (int k = 0; k < 3; k++)
        geom->pos[k] = 0.5*(geom->fromto[k] + geom->fromto[3 + k]);
    const bool is_round = geom->type == mjGEOM_CAPSULE || geom->type == mjGEOM_CYLINDER;
    if (!is_round)
        geom->size[1] = geom->size[0];
    geom->size[is_round ? 1 : 2] = 0.5*mju_norm3(axis);
    mju_quatZ2Vec(geom->quat, axis);
    geom->alt.type = mjORIENTATION_QUAT;
    geom->fromto[0] = std::numeric_limits<double>::quiet_NaN();
}

bool SceneBuilder::Impl::has_inertia_of_geoms(mjsBody* body) const
{
    if (!body->explicitinertial)
        return true;
    // Both are compiled in another scene, with the geometries that have a mass
    ScopedModel both;
    both.spec = mj_makeSpec();
    if (!both.spec)
        return false;
    std::copy(spec_->compiler.inertiagrouprange, spec_->compiler.inertiagrouprange + 2, both.spec->compiler.inertiagrouprange);
    both.spec->compiler.degree = mjs_getCompiler(body->element)->degree;
    mjsBody* other_world = mjs_findBody(both.spec, "world");
    mjsBody *from_geoms = mjs_addBody(other_world, nullptr), *given = mjs_addBody(other_world, nullptr);
    set_inertia(*body, given);
    for (mjsElement* e = mjs_firstChild(body, mjOBJ_GEOM, 0); e; e = mjs_nextChild(body, e, 0))
    {
        const mjsGeom* geom = mjs_asGeom(e);
        if (geom->mass == 0 || (std::isnan(geom->mass) && geom->density == 0))
            continue;
        if (!geom->meshname->empty() || !geom->hfieldname->empty() || geom->type == mjGEOM_PLANE)
            return false;  // that of a mesh is not compared
        mjsGeom* copy = mjs_addGeom(from_geoms, nullptr);
        copy->type = geom->type;
        std::copy(geom->size, geom->size + 3, copy->size);
        std::copy(geom->fromto, geom->fromto + 6, copy->fromto);
        std::copy(geom->pos, geom->pos + 3, copy->pos);
        std::copy(geom->quat, geom->quat + 4, copy->quat);
        copy->alt = geom->alt;
        copy->mass = geom->mass;
        copy->density = geom->density;
        copy->typeinertia = geom->typeinertia;
        copy->group = geom->group;
    }
    both.model = mj_compile(both.spec, nullptr);
    if (!both.model)
        return false;
    const mjModel* m = both.model;
    mjtNum tensors[2][9], size = 0;
    for (int b = 1; b < 3; b++)
    {
        mjtNum mat[9], scaled[9];
        mju_quat2Mat(mat, m->body_iquat + 4*b);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                scaled[3*i + j] = mat[3*i + j]*m->body_inertia[3*b + j];
        mju_mulMatMatT(tensors[b - 1], scaled, mat, 3, 3, 3);
        size = std::max(size, m->body_inertia[3*b] + m->body_inertia[3*b + 1] + m->body_inertia[3*b + 2]);
    }
    const double tolerance = 1e-6;
    bool same = std::abs(m->body_mass[1] - m->body_mass[2]) <= tolerance*m->body_mass[2];
    for (int k = 0; k < 9; k++)
        same &= std::abs(tensors[0][k] - tensors[1][k]) <= tolerance*size;
    for (int k = 0; k < 3; k++)
        same &= std::abs(m->body_ipos[3 + k] - m->body_ipos[6 + k]) <= tolerance;
    return same;
}

void SceneBuilder::Impl::remove_geometry(const std::string& bodyname, const int& geometry, const std::string& function_name)
{
    mjsGeom* geom = geometry_of(bodyname, geometry, function_name);
    for (mjsElement* e : elements_of(spec_, mjOBJ_TENDON))
    {
        const mjsTendon* tendon = mjs_asTendon(e);
        for (int k = 0; k < mjs_getWrapNum(tendon); k++)
            if (const mjsWrap* wrap = mjs_getWrap(tendon, k);
                (wrap->type == mjWRAP_SPHERE || wrap->type == mjWRAP_CYLINDER) && mjs_getWrapTarget(wrap) == geom->element)
                throw std::invalid_argument(function_name + ". The geometry cannot be removed: the tendon \""
                                            + mjs_getString(mjs_getName(e)) + "\" uses it.");
    }
    // What uses it by its name
    if (const std::string name = *mjs_getName(geom->element); !name.empty())
    {
        for (mjsElement* e : elements_of(spec_, mjOBJ_PAIR))
            if (*mjs_asPair(e)->geomname1 == name || *mjs_asPair(e)->geomname2 == name)
                mjs_delete(spec_, e);
        for (mjsElement* e : elements_of(spec_, mjOBJ_SENSOR))
            if (const mjsSensor* sensor = mjs_asSensor(e);
                (sensor->objtype == mjOBJ_GEOM && *sensor->objname == name) || (sensor->reftype == mjOBJ_GEOM && *sensor->refname == name))
                mjs_delete(spec_, e);
    }
    mjsBody* body = mjs_getParent(geom->element);
    const bool automatic = body != world() && has_inertia_of_geoms(body);
    const std::set<mjsElement*> assets_before = used_assets(spec_);
    if (mjs_delete(spec_, geom->element) != 0)
        throw std::runtime_error(function_name + ". Failed to remove the geometry: " + mjs_getError(spec_));
    if (automatic)
        set_automatic_inertia(body);
    const std::set<mjsElement*> assets_after = used_assets(spec_);
    for (mjsElement* e : assets_before)
        if (!assets_after.count(e))
            mjs_delete(spec_, e);
    remove_unused_files();
}

mjSpec* SceneBuilder::Impl::only_robot(const mjSpec* spec, const mjModel* model, const mjVFS* vfs, const std::string& bodyname,
                                       const std::string& function_name)
{
    ScopedModel copy;
    copy.spec = mj_copySpec(spec);
    if (!copy.spec)
        throw std::runtime_error(function_name + ". Failed to copy the scene.");
    Impl scene(copy.spec, model);  // with the "home" keyframe of the scene
    mjsBody* body = bodyname.empty() || bodyname == "world" ? nullptr : mjs_findBody(copy.spec, bodyname.c_str());
    if (!body)
        throw std::invalid_argument(function_name + ". There is no body \"" + bodyname + "\" in the scene.");
    if (mjs_getParent(body->element) != scene.world())
        throw std::invalid_argument(function_name + ". \"" + bodyname + "\" is not in the world, but on another body.");

    // What is on the robot, and the names by which the rest finds it
    std::set<mjsElement*> elements = {body->element};
    for (const mjtObj& type : {mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_JOINT, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT})
        for (mjsElement* e = mjs_firstChild(body, type, 1); e; e = mjs_nextChild(body, e, 1))
            elements.insert(e);
    std::map<mjtObj, std::set<std::string>> names;
    auto add_name = [&names](mjsElement* e) {
        if (const std::string name = *mjs_getName(e); !name.empty())
            names[e->elemtype].insert(name);
    };
    for (mjsElement* e : elements)
        add_name(e);
    auto has = [&names](const mjtObj& type, const mjString* name) {
        return names[type == mjOBJ_XBODY ? mjOBJ_BODY : type].count(*name) > 0;
    };
    auto has_or_empty = [&](const mjtObj& type, const mjString* name) { return name->empty() || has(type, name); };

    // What uses something else goes away. Each type is after those that it can use
    auto keep = [&](const mjtObj& type, const std::function<bool(mjsElement*)>& is_of_robot) {
        for (mjsElement* e : elements_of(copy.spec, type))
            if (is_of_robot(e))
                add_name(e);
            else if (mjs_delete(copy.spec, e) != 0)
                throw std::runtime_error(function_name + ". Failed to leave out the rest of the scene: " + mjs_getError(copy.spec));
    };
    auto none = [](mjsElement*) { return false; };
    keep(mjOBJ_KEY, none);
    keep(mjOBJ_TUPLE, none);
    keep(mjOBJ_TEXT, none);
    keep(mjOBJ_NUMERIC, none);
    keep(mjOBJ_TENDON, [&](mjsElement* e) {
        const mjsTendon* tendon = mjs_asTendon(e);
        for (int k = 0; k < mjs_getWrapNum(tendon); k++)
        {
            const mjsWrap* wrap = mjs_getWrap(tendon, k);
            const mjsSite* side = wrap->type == mjWRAP_SPHERE || wrap->type == mjWRAP_CYLINDER ? mjs_getWrapSideSite(wrap) : nullptr;
            if (mjsElement* target = wrap->type == mjWRAP_PULLEY ? nullptr : mjs_getWrapTarget(wrap); target && !elements.count(target))
                return false;
            if (side && !elements.count(side->element))
                return false;
        }
        return true;
    });
    keep(mjOBJ_ACTUATOR, [&](mjsElement* e) {
        const mjsActuator* actuator = mjs_asActuator(e);
        const mjtTrn type = actuator->trntype;
        const mjtObj target = type == mjTRN_JOINT || type == mjTRN_JOINTINPARENT ? mjOBJ_JOINT
                              : type == mjTRN_TENDON                            ? mjOBJ_TENDON
                              : type == mjTRN_BODY                              ? mjOBJ_BODY
                                                                                : mjOBJ_SITE;
        return has(target, actuator->target) && has_or_empty(mjOBJ_SITE, actuator->refsite)
               && has_or_empty(mjOBJ_SITE, actuator->slidersite);
    });
    keep(mjOBJ_SENSOR, [&](mjsElement* e) {
        const mjsSensor* sensor = mjs_asSensor(e);
        return has(sensor->objtype, sensor->objname) && (sensor->refname->empty() || has(sensor->reftype, sensor->refname));
    });
    keep(mjOBJ_EQUALITY, [&](mjsElement* e) {
        const mjsEquality* equality = mjs_asEquality(e);
        const mjtObj type = equality->type == mjEQ_JOINT    ? mjOBJ_JOINT
                            : equality->type == mjEQ_TENDON ? mjOBJ_TENDON
                                                            : equality->objtype;
        const bool is_pair = equality->type == mjEQ_CONNECT || equality->type == mjEQ_WELD;
        return (is_pair || type == mjOBJ_JOINT || type == mjOBJ_TENDON) && has(type, equality->name1)
               && (is_pair ? has(type, equality->name2) : has_or_empty(type, equality->name2));
    });
    keep(mjOBJ_PAIR, [&](mjsElement* e) {
        return has(mjOBJ_GEOM, mjs_asPair(e)->geomname1) && has(mjOBJ_GEOM, mjs_asPair(e)->geomname2);
    });
    keep(mjOBJ_EXCLUDE, [&](mjsElement* e) {
        return has(mjOBJ_BODY, mjs_asExclude(e)->bodyname1) && has(mjOBJ_BODY, mjs_asExclude(e)->bodyname2);
    });
    auto has_all = [&](const mjStringVec& bodies) {
        return !bodies.empty() && std::all_of(bodies.begin(), bodies.end(), [&](const std::string& name) { return has(mjOBJ_BODY, &name); });
    };
    keep(mjOBJ_SKIN, [&](mjsElement* e) { return has_all(*mjs_asSkin(e)->bodyname); });
    keep(mjOBJ_FLEX, [&](mjsElement* e) {
        const mjsFlex* flex = mjs_asFlex(e);
        return (!flex->vertbody->empty() || !flex->nodebody->empty()) && (flex->vertbody->empty() || has_all(*flex->vertbody))
               && (flex->nodebody->empty() || has_all(*flex->nodebody));
    });
    // All of them are found before deleting any: a body is deleted with those on it, which cannot be read after that
    std::vector<mjsElement*> others;
    for (const mjtObj& type : {mjOBJ_GEOM, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_BODY})
        for (mjsElement* e : elements_of(copy.spec, type))
            if (!elements.count(e) && e != scene.world()->element && mjs_getParent(e) == scene.world())
                others.push_back(e);
    for (mjsElement* e : others)
        if (mjs_delete(copy.spec, e) != 0)
            throw std::runtime_error(function_name + ". Failed to leave out the rest of the scene: " + mjs_getError(copy.spec));
    // Its cameras and its lights do not look at another body
    for (mjsElement* e : elements_of(copy.spec, mjOBJ_CAMERA))
        if (mjsCamera* camera = mjs_asCamera(e); !has_or_empty(mjOBJ_BODY, camera->targetbody))
        {
            mjs_setString(camera->targetbody, "");
            camera->mode = mjCAMLIGHT_FIXED;
        }
    for (mjsElement* e : elements_of(copy.spec, mjOBJ_LIGHT))
        if (mjsLight* light = mjs_asLight(e); !has_or_empty(mjOBJ_BODY, light->targetbody))
        {
            mjs_setString(light->targetbody, "");
            light->mode = mjCAMLIGHT_FIXED;
        }
    const std::set<mjsElement*> used = used_assets(copy.spec);
    for (const mjtObj& type : asset_types)
        for (mjsElement* e : elements_of(copy.spec, type))
            if (!used.count(e))
                mjs_delete(copy.spec, e);
    mjs_setString(copy.spec->modelname, bodyname.c_str());

    // At the vertical axis of the world, with its height and its orientation
    const int id = mj_name2id(model, mjOBJ_BODY, bodyname.c_str());
    for (mjsFrame* frame = mjs_getFrame(body->element); frame; frame = mjs_getFrame(frame->element))
    {
        std::fill(frame->pos, frame->pos + 3, 0.0);
        mju_unit4(frame->quat);
        frame->alt.type = mjORIENTATION_QUAT;
    }
    const mjtNum* pos = model->body_pos + 3*id;
    body->pos[0] = body->pos[1] = 0;
    body->pos[2] = pos[2];
    mju_copy4(body->quat, model->body_quat + 4*id);
    body->alt.type = mjORIENTATION_QUAT;
    if (const auto home = scene.home_free_pose_.find(bodyname); home != scene.home_free_pose_.end())
        for (int k = 0; k < 2; k++)
            home->second[static_cast<std::size_t>(k)] -= pos[k];

    copy.model = mj_compile(copy.spec, vfs);
    if (!copy.model)
        throw std::runtime_error(function_name + ". Invalid robot: " + mjs_getError(copy.spec));
    const std::string xml = write_xml(copy.spec, function_name);  // before it changes
    keep(mjOBJ_KEY, none);  // those of the robots that were attached to the scene, which MuJoCo adds when it compiles
    if (mj_name2id(model, mjOBJ_KEY, home_keyframe_name_) >= 0)
        scene.add_home(copy.spec, copy.model);

    // The default classes of the other robots. MuJoCo does not list them: they are in what it writes, each one before those inside it
    const std::regex class_name("<default class=\"([^\"]*)\"");
    for (std::sregex_iterator i(xml.begin(), xml.end(), class_name), end; i != end; ++i)
        if ((*i)[1].str() != "main")
            delete_unused_default_class(copy.spec, (*i)[1].str());
    return std::exchange(copy.spec, nullptr);
}

mjsJoint* SceneBuilder::Impl::joint_of(const std::string& name, const std::string& function_name) const
{
    mjsElement* element = name.empty() ? nullptr : mjs_findElement(spec_, mjOBJ_JOINT, name.c_str());
    if (!element)
        throw std::invalid_argument(function_name + ". There is no joint \"" + name + "\" in the scene.");
    mjsJoint* joint = mjs_asJoint(element);
    if (joint->type == mjJNT_FREE)
        throw std::invalid_argument(function_name + ". \"" + name + "\" is the joint of a FREE body: see set_body() and "
                                    "attach_body().");
    return joint;
}

void SceneBuilder::Impl::set_axis(mjsJoint* joint, const DQ& position, const DQ& axis, const std::string& function_name)
{
    if (!is_pure_quaternion(position) || !position.q.allFinite())
        throw std::invalid_argument(function_name + ". The position must be a pure quaternion.");
    if (!is_pure_quaternion(axis) || !axis.q.allFinite() || !(axis.q.norm() > 1e-9))
        throw std::invalid_argument(function_name + ". The axis must be a pure quaternion other than 0.");
    const double norm = axis.q.norm();
    for (int k = 0; k < 3; k++)
    {
        joint->pos[k] = position.q(1 + k);
        joint->axis[k] = axis.q(1 + k)/norm;
    }
}

void SceneBuilder::Impl::add_joint(const std::string& name, const std::string& bodyname, const JOINT& type,
                                   const DQ& position, const DQ& axis)
{
    const std::string function_name = "Bad call in SceneBuilder::add_joint";
    check_name_is_free(mjOBJ_JOINT, name);
    mjsBody* body = bodyname.empty() || bodyname == "world" ? nullptr : mjs_findBody(spec_, bodyname.c_str());
    if (!body)
        throw std::invalid_argument(function_name + ". There is no body \"" + bodyname + "\" in the scene.");
    mjsElement* other = mjs_firstChild(body, mjOBJ_JOINT, 0);
    if (body->mocap || (other && mjs_asJoint(other)->type == mjJNT_FREE))
        throw std::invalid_argument(function_name + ". The body \"" + bodyname + "\" is not FIXED. Put it on another body with "
                                    "attach_body(), or use set_body().");
    mjsJoint values;  // checked before the scene changes
    set_axis(&values, position, axis, function_name);

    // With the default class of the scene, not that of the body: the class of a robot can, e.g., have limits
    mjsJoint* joint = mjs_addJoint(body, mjs_getSpecDefault(spec_));
    mjs_setName(joint->element, name.c_str());
    joint->type = type == JOINT::HINGE ? mjJNT_HINGE : type == JOINT::SLIDE ? mjJNT_SLIDE : mjJNT_BALL;
    std::copy(values.pos, values.pos + 3, joint->pos);
    std::copy(values.axis, values.axis + 3, joint->axis);
    update_joint_exclude(body);
    new_body_types_ = true;
}

void SceneBuilder::Impl::check_gains(const ACTUATOR& type, const double& gain, const double& damping, const std::string& function_name)
{
    if (!std::isfinite(gain) || !(gain > 0))
        throw std::invalid_argument(function_name + ". The gain must be positive.");
    if (!std::isfinite(damping) || damping < 0)
        throw std::invalid_argument(function_name + ". The damping must not be negative.");
    if (damping > 0 && type != ACTUATOR::POSITION)
        throw std::invalid_argument(function_name + ". Only the POSITION actuators have damping. See set_joint_damping().");
}

void SceneBuilder::Impl::add_actuator(const std::string& name, const std::string& joint, const ACTUATOR& type,
                                      const double& gain, const double& damping)
{
    const std::string function_name = "Bad call in SceneBuilder::add_actuator";
    check_name_is_free(mjOBJ_ACTUATOR, name);
    if (joint_of(joint, function_name)->type == mjJNT_BALL)
        throw std::invalid_argument(function_name + ". The joint \"" + joint + "\" must be a HINGE or a SLIDE.");
    check_gains(type, gain, damping, function_name);

    mjsActuator* actuator = mjs_addActuator(spec_, mjs_getSpecDefault(spec_));
    mjs_setName(actuator->element, name.c_str());
    actuator->trntype = mjTRN_JOINT;
    mjs_setString(actuator->target, joint.c_str());
    const char* error = "";
    if (type == ACTUATOR::MOTOR)
    {
        error = mjs_setToMotor(actuator);
        actuator->gear[0] = gain;  // <motor> has no gain
    }
    else if (type == ACTUATOR::POSITION)
    {
        double kv = damping;
        error = mjs_setToPosition(actuator, gain, &kv, nullptr, nullptr, 0);
        // At home it holds its joint there
        if (const auto home = home_qpos_.find(joint); home != home_qpos_.end() && home->second.size() == 1)
            home_ctrl_[name] = home->second[0];
    }
    else
        error = mjs_setToVelocity(actuator, gain);
    if (error && *error)
    {
        const std::string message = error;
        mjs_delete(spec_, actuator->element);
        throw std::runtime_error(function_name + ". " + message);
    }
    new_body_types_ = true;
}

void SceneBuilder::Impl::set_home_positions(const std::vector<std::string>& joints, const VectorXd& positions)
{
    const std::string function_name = "Bad call in SceneBuilder::set_home_positions";
    if (static_cast<std::size_t>(positions.size()) != joints.size())
        throw std::invalid_argument(function_name + ". There are " + std::to_string(joints.size()) + " joints and "
                                    + std::to_string(positions.size()) + " positions.");
    if (!positions.allFinite())
        throw std::invalid_argument(function_name + ". The positions must be finite.");
    for (const std::string& joint : joints)  // all of them before the first change
        if (const mjtJoint type = joint_of(joint, function_name)->type; type != mjJNT_HINGE && type != mjJNT_SLIDE)
            throw std::invalid_argument(function_name + ". The joint \"" + joint + "\" must be a HINGE or a SLIDE.");
    std::map<std::string, double> values;
    for (std::size_t i = 0; i < joints.size(); i++)
    {
        values[joints[i]] = positions(static_cast<Eigen::Index>(i));
        home_qpos_[joints[i]] = {values[joints[i]]};
    }
    // Their actuators of position hold them there
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_ACTUATOR); e; e = mjs_nextElement(spec_, e))
    {
        const mjsActuator* actuator = mjs_asActuator(e);
        const std::string name = mjs_getString(mjs_getName(e));
        const auto joint = values.find(mjs_getString(actuator->target));
        const bool of_joint = actuator->trntype == mjTRN_JOINT || actuator->trntype == mjTRN_JOINTINPARENT;
        const bool of_position = actuator->gaintype == mjGAIN_FIXED && actuator->biastype == mjBIAS_AFFINE && actuator->gainprm[0] > 0
                                 && actuator->biasprm[1] == -actuator->gainprm[0];
        if (!name.empty() && of_joint && of_position && joint != values.end())
            home_ctrl_[name] = actuator->gear[0]*joint->second;
    }
}

void SceneBuilder::Impl::remove_users(const mjtObj& type, const std::string& name, const std::string& function_name)
{
    if (type == mjOBJ_JOINT)
    {
        for (mjsElement* e : elements_of(spec_, mjOBJ_TENDON))
        {
            const mjsTendon* tendon = mjs_asTendon(e);
            for (int k = 0; k < mjs_getWrapNum(tendon); k++)
                if (const mjsWrap* wrap = mjs_getWrap(tendon, k); wrap->type == mjWRAP_JOINT)
                    if (mjsElement* target = mjs_getWrapTarget(wrap); target && *mjs_getName(target) == name)
                        throw std::invalid_argument(function_name + ". The joint \"" + name + "\" cannot be removed: the tendon \""
                                                    + mjs_getString(mjs_getName(e)) + "\" uses it.");
        }
        for (mjsElement* e : elements_of(spec_, mjOBJ_EQUALITY))
            if (const mjsEquality* equality = mjs_asEquality(e);
                equality->type == mjEQ_JOINT && (*equality->name1 == name || *equality->name2 == name))
                mjs_delete(spec_, e);
        for (mjsElement* e : elements_of(spec_, mjOBJ_ACTUATOR))
            if (const mjsActuator* actuator = mjs_asActuator(e);
                (actuator->trntype == mjTRN_JOINT || actuator->trntype == mjTRN_JOINTINPARENT) && *actuator->target == name)
            {
                if (const std::string actuator_name = *mjs_getName(e); !actuator_name.empty())
                    remove_users(mjOBJ_ACTUATOR, actuator_name, function_name);
                mjs_delete(spec_, e);
            }
    }
    for (mjsElement* e : elements_of(spec_, mjOBJ_SENSOR))
        if (const mjsSensor* sensor = mjs_asSensor(e); sensor->objtype == type && *sensor->objname == name)
            mjs_delete(spec_, e);
}

void SceneBuilder::Impl::rename_joint(const std::string& name, const std::string& new_name)
{
    if (name == new_name)
        return;
    check_name_is_free(mjOBJ_JOINT, new_name);
    mjsElement* element = mjs_findElement(spec_, mjOBJ_JOINT, name.c_str());
    if (!element)
        throw std::invalid_argument("There is no joint \"" + name + "\" in the scene.");
    // MuJoCo cannot change the joints of a tendon
    for (mjsElement* e : elements_of(spec_, mjOBJ_TENDON))
    {
        const mjsTendon* tendon = mjs_asTendon(e);
        for (int k = 0; k < mjs_getWrapNum(tendon); k++)
            if (const mjsWrap* wrap = mjs_getWrap(tendon, k); wrap->type == mjWRAP_JOINT && mjs_getWrapTarget(wrap) == element)
                throw std::invalid_argument("The joint \"" + name + "\" cannot be renamed: the tendon \""
                                            + mjs_getString(mjs_getName(e)) + "\" uses it.");
    }
    mjs_setName(element, new_name.c_str());
    auto rename = [&](mjString* text) {
        if (text && *text == name)
            mjs_setString(text, new_name.c_str());
    };
    for (mjsElement* e : elements_of(spec_, mjOBJ_ACTUATOR))
        if (mjsActuator* actuator = mjs_asActuator(e);
            actuator->trntype == mjTRN_JOINT || actuator->trntype == mjTRN_JOINTINPARENT)
            rename(actuator->target);
    for (mjsElement* e : elements_of(spec_, mjOBJ_SENSOR))
        if (mjsSensor* sensor = mjs_asSensor(e); sensor->objtype == mjOBJ_JOINT)
            rename(sensor->objname);
    for (mjsElement* e : elements_of(spec_, mjOBJ_EQUALITY))
        if (mjsEquality* equality = mjs_asEquality(e); equality->type == mjEQ_JOINT)
        {
            rename(equality->name1);
            rename(equality->name2);
        }
    if (auto home = home_qpos_.extract(name))
    {
        home.key() = new_name;
        home_qpos_.insert(std::move(home));
    }
    add_renamed_element(mjOBJ_JOINT, name, new_name);
}

void SceneBuilder::Impl::rename_actuator(const std::string& name, const std::string& new_name)
{
    if (name == new_name)
        return;
    check_name_is_free(mjOBJ_ACTUATOR, new_name);
    mjsElement* element = mjs_findElement(spec_, mjOBJ_ACTUATOR, name.c_str());
    if (!element)
        throw std::invalid_argument("There is no actuator \"" + name + "\" in the scene.");
    mjs_setName(element, new_name.c_str());
    for (mjsElement* e : elements_of(spec_, mjOBJ_SENSOR))
        if (mjsSensor* sensor = mjs_asSensor(e); sensor->objtype == mjOBJ_ACTUATOR && *sensor->objname == name)
            mjs_setString(sensor->objname, new_name.c_str());
    if (auto home = home_ctrl_.extract(name))
    {
        home.key() = new_name;
        home_ctrl_.insert(std::move(home));
    }
    add_renamed_element(mjOBJ_ACTUATOR, name, new_name);
}

void SceneBuilder::Impl::add_renamed_element(const mjtObj& type, const std::string& name, const std::string& new_name)
{
    auto &renamed = renamed_elements_[type], &copies = copied_elements_[type];
    const auto old = renamed.extract(name);
    renamed[new_name] = old ? old.mapped() : name;
    if (auto copied = copies.extract(name))
    {
        copied.key() = new_name;
        copies.insert(std::move(copied));
    }
}

void SceneBuilder::Impl::add_copied_element(const mjtObj& type, const std::string& name, const std::string& copy_name)
{
    const auto &renamed = renamed_elements_[type];
    auto& copies = copied_elements_[type];
    const auto copied = copies.find(name);
    const auto old = renamed.find(name);
    const std::string original = copied != copies.end() ? copied->second : old != renamed.end() ? old->second : name;
    copies[copy_name] = original;
}

void SceneBuilder::Impl::rename_site(const std::string& name, const std::string& new_name)
{
    if (name == new_name)
        return;
    check_name_is_free(mjOBJ_SITE, new_name);
    mjsElement* element = mjs_findElement(spec_, mjOBJ_SITE, name.c_str());
    if (!element)
        throw std::invalid_argument("There is no site \"" + name + "\" in the scene.");
    // MuJoCo cannot change the sites of a tendon
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_TENDON); e; e = mjs_nextElement(spec_, e))
    {
        const mjsTendon* tendon = mjs_asTendon(e);
        for (int k = 0; k < mjs_getWrapNum(tendon); k++)
        {
            const mjsWrap* wrap = mjs_getWrap(tendon, k);
            const mjsSite* side = wrap->type == mjWRAP_SPHERE || wrap->type == mjWRAP_CYLINDER ? mjs_getWrapSideSite(wrap)
                                                                                              : nullptr;
            if ((wrap->type == mjWRAP_SITE && mjs_getWrapTarget(wrap) == element) || (side && side->element == element))
                throw std::invalid_argument("The site \"" + name + "\" cannot be renamed: the tendon \""
                                            + mjs_getString(mjs_getName(e)) + "\" uses it.");
        }
    }
    if (mjsBody* body = own_body(name))
    {
        check_name_is_free(mjOBJ_BODY, new_name);
        mjs_setName(body->element, new_name.c_str());
    }
    mjs_setName(element, new_name.c_str());
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_SENSOR); e; e = mjs_nextElement(spec_, e))
    {
        mjsSensor* sensor = mjs_asSensor(e);
        if (sensor->objtype == mjOBJ_SITE && mjs_getString(sensor->objname) == name)
        {
            mjs_setString(sensor->objname, new_name.c_str());
            for (const char* suffix : sensor_suffixes_)
                if (mjs_getString(mjs_getName(e)) == name + suffix)
                {
                    check_name_is_free(mjOBJ_SENSOR, new_name + suffix);
                    mjs_setName(e, (new_name + suffix).c_str());
                    break;
                }
        }
        if (sensor->reftype == mjOBJ_SITE && mjs_getString(sensor->refname) == name)
            mjs_setString(sensor->refname, new_name.c_str());
    }
    auto rename = [&](mjString* site) {
        if (mjs_getString(site) == name)
            mjs_setString(site, new_name.c_str());
    };
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_EQUALITY); e; e = mjs_nextElement(spec_, e))
        if (mjsEquality* equality = mjs_asEquality(e); equality->objtype == mjOBJ_SITE)
        {
            rename(equality->name1);
            rename(equality->name2);
        }
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_ACTUATOR); e; e = mjs_nextElement(spec_, e))
    {
        mjsActuator* actuator = mjs_asActuator(e);
        if (actuator->trntype == mjTRN_SITE || actuator->trntype == mjTRN_SLIDERCRANK)
            rename(actuator->target);
        rename(actuator->refsite);
        rename(actuator->slidersite);
    }
    const auto old = renamed_sites_.extract(name);
    renamed_sites_[new_name] = old ? old.mapped() : name;
    add_renamed_element(mjOBJ_SITE, name, new_name);
}

mjsSite* SceneBuilder::Impl::add_sensor_site(const std::string& name, const DQ& pose,
                                                     const std::string& parent_body,
                                                     const std::vector<std::string>& sensor_suffixes,
                                                     const std::string& function_name)
{
    check_name_is_free(mjOBJ_SITE, name);
    for (const auto& suffix : sensor_suffixes)
        check_name_is_free(mjOBJ_SENSOR, name + suffix);
    mjsBody* parent = body_or_world(parent_body, function_name);
    mjsSite* site = mjs_addSite(parent, nullptr);
    mjs_setName(site->element, name.c_str());
    set_pose(site->pos, site->quat, pose, function_name);
    return site;
}

mjsSensor* SceneBuilder::Impl::add_site_sensor(const std::string& name, const mjtSensor& type,
                                               const std::string& site_name)
{
    mjsSensor* sensor = mjs_addSensor(spec_);
    mjs_setName(sensor->element, name.c_str());
    sensor->type = type;
    sensor->objtype = mjOBJ_SITE;
    mjs_setString(sensor->objname, site_name.c_str());
    return sensor;
}

void SceneBuilder::Impl::check_name_is_free(const mjtObj& type, const std::string& name) const
{
    if (name.empty())
        throw std::invalid_argument("The name cannot be empty.");
    if (mjs_findElement(spec_, type, name.c_str()))
        throw std::invalid_argument("The name \"" + name + "\" is already used in the scene.");
}

void SceneBuilder::Impl::add_primitive(const std::string& name, const DQ& pose, const mjtGeom& type,
                                       const double size[3], const BODY& body,
                                       const Vector4d& rgba, const double& mass,
                                       const std::string& parent_body, const std::string& mesh)
{
    const std::string function_name = "Bad call in SceneBuilder::add_primitive";
    check_name_is_free(mjOBJ_BODY, name);
    check_name_is_free(mjOBJ_GEOM, name);
    for (int k = 0; k < 3; k++)
        if (size[k] < 0)
            throw std::invalid_argument(function_name + ". The sizes must be positive.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    if (body == BODY::FREE && !(mass > 0))
        throw std::invalid_argument(function_name + ". The mass of a FREE object must be positive.");
    mjsBody* parent = body_or_world(parent_body, function_name);
    const bool on_a_body = parent != world();
    if (on_a_body && body != BODY::FIXED)
        throw std::invalid_argument(function_name + ". An object on the body \"" + parent_body + "\" must be FIXED: "
                                    "MuJoCo only allows FREE and KINEMATIC objects in the world.");
    if (on_a_body && !(mass >= 0))
        throw std::invalid_argument(function_name + ". The mass must be non-negative.");

    // With the default class of the scene, not that of the parent: the class of a robot can, e.g., disable
    // the collisions
    mjsBody* b = mjs_addBody(parent, mjs_getSpecDefault(spec_));
    mjs_setName(b->element, name.c_str());
    set_pose(b->pos, b->quat, pose, function_name);
    if (body == BODY::FREE)
        mjs_addFreeJoint(b);  // unnamed: the object is addressed by its body name
    if (body == BODY::KINEMATIC)
        b->mocap = 1;  // its pose is part of the state (mjData::mocap_pos/mocap_quat)

    mjsGeom* geom = mjs_addGeom(b, nullptr);
    mjs_setName(geom->element, name.c_str());
    geom->type = type;
    std::copy(size, size + 3, geom->size);
    if (!mesh.empty())
        mjs_setString(geom->meshname, mesh.c_str());
    for (int k = 0; k < 4; k++)
        geom->rgba[k] = static_cast<float>(rgba(k));
    if (body == BODY::FREE || on_a_body)
        geom->mass = mass;
}

void SceneBuilder::Impl::check_is_png(const std::string& file, const std::string& function_name)
{
    std::string extension = std::filesystem::path(file).extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](const unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (extension != ".png")
        throw std::invalid_argument(function_name + ". The image \"" + file + "\" must be a PNG file, the only format of "
                                    "MuJoCo.");
}

void SceneBuilder::Impl::remove_unused_files()
{
    std::set<std::string> files;
    for (const mjtObj& type : file_types)
        for (mjsElement* e : elements_of(spec_, type))
            for (const std::string* file : files_of(e))
                files.insert(*file);
    for (auto it = assets_.begin(); it != assets_.end();)
        it = files.count(it->first) ? std::next(it) : assets_.erase(it);
}

void SceneBuilder::Impl::set_sky(const SkyImages& images, const std::string& function_name)
{
    // In the order of MuJoCo: right, left, up, down, front and back. It draws the images as in a mirror, as if they were seen
    // from outside of the cube. Flipped, and with right and left exchanged, they are seen as in their files, without seams.
    const std::string* const files[6] = {&images.left, &images.right, &images.up, &images.down, &images.front, &images.back};
    std::array<std::string, 6> paths;
    std::map<std::string, std::vector<unsigned char>> contents;
    for (std::size_t i = 0; i < paths.size(); i++)
    {
        if (files[i]->empty())
            throw std::invalid_argument(function_name + ". The six images of the sky are needed.");
        check_is_png(*files[i], function_name);
        std::vector<unsigned char> content = read_file(*files[i], function_name);
        paths[i] = scene_path(*files[i], content);
        contents[paths[i]] = std::move(content);
    }
    auto add_to = [&](mjSpec* spec, const std::string& name) {
        mjsTexture* texture = mjs_addTexture(spec, nullptr);
        mjs_setName(texture->element, name.c_str());
        texture->type = mjTEXTURE_SKYBOX;
        texture->colorspace = mjCOLORSPACE_SRGB;
        texture->hflip = 1;
        mjs_setString(texture->content_type, "image/png");  // also with other extension, e.g., .PNG
        for (std::size_t i = 0; i < paths.size(); i++)
            mjs_setInStringVec(texture->cubefiles, static_cast<int>(i), paths[i].c_str());
    };

    // Compile it alone first, to tell now if the files are not valid
    ScopedVFS vfs;
    for (const auto& [path, content] : contents)
        if (!vfs.add(path, content.data(), content.size()))
            throw std::runtime_error(function_name + ". Failed to read the file \"" + path + "\".");
    const std::unique_ptr<mjSpec, void (*)(mjSpec*)> spec(mj_makeSpec(), mj_deleteSpec);
    add_to(spec.get(), "skybox");
    const std::unique_ptr<mjModel, void (*)(mjModel*)> model(mj_compile(spec.get(), &vfs.vfs), mj_deleteModel);
    if (!model)
        throw std::runtime_error(function_name + ". The images of the sky are not valid (they must be square, and of the same "
                                 "size): " + mjs_getError(spec.get()));

    // Instead of the previous one, with its name, since a light can use it
    std::string name;
    for (mjsElement* e : elements_of(spec_, mjOBJ_TEXTURE))
        if (mjs_asTexture(e)->type == mjTEXTURE_SKYBOX)
        {
            if (name.empty())
                name = mjs_getString(mjs_getName(e));
            mjs_delete(spec_, e);
        }
    if (name.empty())
        name = "skybox";
    while (mjs_findElement(spec_, mjOBJ_TEXTURE, name.c_str()))
        name += "_";
    add_to(spec_, name);
    for (auto& [path, content] : contents)
        assets_[path] = std::move(content);
    remove_unused_files();
}

std::string SceneBuilder::Impl::add_texture_asset(const std::string& file, const std::string& function_name)
{
    check_is_png(file, function_name);
    const std::vector<unsigned char> content = read_file(file, function_name);
    const std::string path = scene_path(file, content);
    const std::string name = image_prefix + std::filesystem::path(path).stem().string();
    if (mjs_findElement(spec_, mjOBJ_TEXTURE, name.c_str()))
        return name;
    auto add_to = [&](mjSpec* spec) {
        mjsTexture* texture = mjs_addTexture(spec, nullptr);
        mjs_setName(texture->element, name.c_str());
        mjs_setString(texture->file, path.c_str());
        mjs_setString(texture->content_type, "image/png");  // also with other extension, e.g., .PNG
        texture->type = mjTEXTURE_2D;
        // The colors of the image are used as those of the bodies: otherwise, the classic renderer draws it too dark
        texture->colorspace = mjCOLORSPACE_LINEAR;
    };

    // Compile it alone first, to tell now if the file is not valid
    ScopedVFS vfs;
    if (!vfs.add(path, content.data(), content.size()))
        throw std::runtime_error(function_name + ". Failed to read the file \"" + file + "\".");
    const std::unique_ptr<mjSpec, void (*)(mjSpec*)> spec(mj_makeSpec(), mj_deleteSpec);
    add_to(spec.get());
    const std::unique_ptr<mjModel, void (*)(mjModel*)> model(mj_compile(spec.get(), &vfs.vfs), mj_deleteModel);
    if (!model)
        throw std::runtime_error(function_name + ". The file \"" + file + "\" is not a valid image: "
                                 + mjs_getError(spec.get()));
    add_to(spec_);
    assets_[path] = content;
    return name;
}

std::string SceneBuilder::Impl::add_mesh_asset(const std::string& file, const double& scale,
                                               const mjtNum origin[3], const std::string& function_name)
{
    const std::vector<unsigned char> content = read_file(file, function_name);

    // The name of the mesh has the hash of the file, the scale and the origin, so the objects with the same ones share it
    const std::string path = scene_path(file, content);
    std::string name = strip_path(path);
    if (scale != 1)
    {
        char scale_text[32];
        std::snprintf(scale_text, sizeof(scale_text), "_x%.17g", scale);
        name += scale_text;
    }
    if (origin[0] != 0 || origin[1] != 0 || origin[2] != 0)
    {
        char origin_text[96];
        std::snprintf(origin_text, sizeof(origin_text), "_o%.17g_%.17g_%.17g", origin[0], origin[1], origin[2]);
        name += origin_text;
    }
    auto add_to = [&](mjSpec* spec) {
        mjsMesh* mesh = mjs_addMesh(spec, nullptr);
        mjs_setName(mesh->element, name.c_str());
        mjs_setString(mesh->file, path.c_str());
        std::fill(mesh->scale, mesh->scale + 3, scale);
        std::copy(origin, origin + 3, mesh->refpos);
        // The convex hull is what collides, and it has a volume also if the mesh is not closed
        mesh->inertia = mjMESH_INERTIA_CONVEX;
    };

    // Compile it alone first, to tell now if the file is not valid
    if (!mjs_findElement(spec_, mjOBJ_MESH, name.c_str()))
    {
        ScopedVFS vfs;
        if (!vfs.add(path, content.data(), content.size()))
            throw std::runtime_error(function_name + ". Failed to read the file \"" + file + "\".");
        struct Check
        {
            mjSpec* spec = mj_makeSpec();
            mjModel* model = nullptr;
            ~Check()
            {
                if (model) mj_deleteModel(model);
                mj_deleteSpec(spec);
            }
        } check;
        add_to(check.spec);
        mjsGeom* geom = mjs_addGeom(mjs_findBody(check.spec, "world"), nullptr);
        geom->type = mjGEOM_MESH;
        mjs_setString(geom->meshname, name.c_str());
        check.model = mj_compile(check.spec, &vfs.vfs);
        if (!check.model)
            throw std::runtime_error(function_name + ". The file \"" + file + "\" is not a valid mesh: "
                                     + mjs_getError(check.spec));
        add_to(spec_);
    }
    assets_.emplace(path, content);
    return name;
}

RobotDescription SceneBuilder::Impl::add_robot(const RobotDescription& robot,
                                               const std::string& prefix, const DQ& pose,
                                               const std::string& parent_body)
{
    const std::string function_name = "Bad call in SceneBuilder::add_robot";
    if (robot.model.xml.empty())
        throw std::invalid_argument(function_name + ". The model of the robot is empty.");

    // Parse the robot into its own specification (the attach moves its elements into the scene)
    const std::string file_name = robot.model.name.empty() ? "robot.xml" : robot.model.name;
    ScopedVFS vfs;
    ScopedModel parsed;
    if (!vfs.add(file_name, robot.model.xml.data(), robot.model.xml.size()))
        throw std::runtime_error(function_name + ". Failed to read the model of the robot.");
    for (const auto& [name, content] : robot.model.assets)
        if (!vfs.add(name, content.data(), content.size()))
            throw std::runtime_error(function_name + ". Failed to read the file \"" + name + "\" of the robot.");
    char error[1000] = "";
    parsed.spec = parse_xml(file_name.c_str(), &vfs.vfs, error, sizeof(error));
    if (!parsed.spec)
        throw std::runtime_error(function_name + ". Failed to parse the model of the robot: " + error);
    take_scene_texts(parsed.spec);  // they are of another scene

    // Compile the robot alone, to read its home keyframe by name
    parsed.model = mj_compile(parsed.spec, &vfs.vfs);
    if (!parsed.model)
        throw std::runtime_error(function_name + ". Failed to compile the model of the robot: "
                                 + mjs_getError(parsed.spec));
    const std::vector<int> roots = root_bodies(parsed.model);
    if (roots.size() != 1)
        throw std::invalid_argument(function_name + ". The robot must have exactly one body attached to the "
                                    "world, but it has " + std::to_string(roots.size()) + ".");
    return place_robot(parsed.spec, parsed.model, roots.at(0), robot, prefix, pose, parent_body, function_name);
}

RobotDescription SceneBuilder::Impl::add_robot_from_file(const std::string& file,
                                                         const std::string& prefix, const DQ& pose,
                                                         const std::string& parent_body,
                                                         const std::string& root_body)
{
    const std::string function_name = "Bad call in SceneBuilder::add_robot_from_file";
    ScopedModel parsed;
    parse_file(file, parsed, function_name);
    compile_file(file, parsed, function_name);
    const mjModel* model = parsed.model;

    // The root body: the given one, or the only one attached to the world
    const std::vector<int> roots = root_bodies(model);
    int root_id = roots.size() == 1 && root_body.empty() ? roots.at(0) : -1;
    std::string root_names;
    for (const int& b : roots)
    {
        const std::string name = name_of(model, mjOBJ_BODY, b);
        root_names += (root_names.empty() ? "\"" : ", \"") + name + "\"";
        if (!root_body.empty() && name == root_body)
            root_id = b;
    }
    if (root_id < 0 && !root_body.empty())
        throw std::invalid_argument(function_name + ". The file \"" + file + "\" has no body \"" + root_body
                                    + "\" attached to its world. It has " + root_names + ".");
    if (root_id < 0)
        throw std::invalid_argument(function_name + ". The file \"" + file + "\" has more than one body attached to "
                                    "its world: choose the robot with root_body, among " + root_names + ".");

    // What the model tells about the robot
    RobotDescription robot;
    auto is_of_the_robot = [&](const int& joint) { return model->body_rootid[model->jnt_bodyid[joint]] == root_id; };
    auto add_joint = [&](const int& joint) {
        const std::string name = name_of(model, mjOBJ_JOINT, joint);
        const bool single_dof = model->jnt_type[joint] == mjJNT_HINGE || model->jnt_type[joint] == mjJNT_SLIDE;
        if (single_dof && !name.empty() && is_of_the_robot(joint)
            && std::find(robot.joint_names.begin(), robot.joint_names.end(), name) == robot.joint_names.end())
            robot.joint_names.push_back(name);
    };
    for (int a = 0; a < model->nu; a++)
        if (model->actuator_trntype[a] == mjTRN_JOINT || model->actuator_trntype[a] == mjTRN_JOINTINPARENT)
            add_joint(model->actuator_trnid[2*a]);
    if (robot.joint_names.empty())  // e.g., a robot without actuators
        for (int j = 0; j < model->njnt; j++)
            add_joint(j);
    for (int j = 0; j < model->njnt; j++)
        if (model->jnt_type[j] == mjJNT_FREE && model->jnt_bodyid[j] == root_id)
            robot.floating_base = name_of(model, mjOBJ_BODY, root_id);
    if (mj_name2id(model, mjOBJ_KEY, home_keyframe_name_) >= 0)
        robot.home_keyframe = home_keyframe_name_;

    robot.model.assets = read_assets(file, parsed.spec, function_name);
    return place_robot(parsed.spec, model, root_id, robot, prefix, pose, parent_body, function_name);
}

std::vector<std::string> SceneBuilder::Impl::add_model_from_file(const std::string& file, const std::string& prefix,
                                                                 const DQ& pose)
{
    const std::string function_name = "Bad call in SceneBuilder::add_model_from_file";
    ScopedModel parsed;
    parse_file(file, parsed, function_name);
    // Its bodies are found by their names
    mjsBody* child_world = mjs_findBody(parsed.spec, "world");
    for (mjsElement* e = mjs_firstChild(child_world, mjOBJ_BODY, 0); e; e = mjs_nextChild(child_world, e, 0))
        if (mjs_getName(e)->empty())
        {
            std::string name = "body";
            for (int k = 2; mjs_findElement(parsed.spec, mjOBJ_BODY, name.c_str()); k++)
                name = "body_" + std::to_string(k);
            mjs_setName(e, name.c_str());
        }
    compile_file(file, parsed, function_name);

    RobotDescription model;
    if (mj_name2id(parsed.model, mjOBJ_KEY, home_keyframe_name_) >= 0)
        model.home_keyframe = home_keyframe_name_;
    model.model.assets = read_assets(file, parsed.spec, function_name);
    place_robot(parsed.spec, parsed.model, all_bodies_, model, prefix, pose, "", function_name);
    std::vector<std::string> names;
    for (const int& b : root_bodies(parsed.model))
        names.push_back(prefix + name_of(parsed.model, mjOBJ_BODY, b));
    return names;
}

void SceneBuilder::Impl::add_asset(const std::string& name, const std::string& asset, const DQ& pose,
                                   const std::optional<BODY>& body)
{
    const std::string function_name = "Bad call in SceneBuilder::add_asset";
    if (name.empty())
        throw std::invalid_argument(function_name + ". The name is empty.");
    check_name_is_free(mjOBJ_BODY, name);
    const std::map<std::string, std::vector<unsigned char>>& files = files_of_the_assets();
    const auto xml = files.find(asset + asset_extension);
    if (xml == files.end())
    {
        std::string names;
        for (const std::string& known : SceneBuilder::get_asset_names())
            names += (names.empty() ? "" : ", ") + known;
        throw std::invalid_argument(function_name + ". There is no asset \"" + asset + "\". They are: " + names + ".");
    }

    RobotDescription object;
    object.model.name = xml->first;
    object.model.xml.assign(xml->second.begin(), xml->second.end());
    const bool is_floor = asset.rfind("floor_", 0) == 0;
    if ((is_floor || asset.rfind("environment_", 0) == 0) && body && *body != BODY::FIXED)
        throw std::invalid_argument(function_name + ". A floor or an environment can only be FIXED.");
    if (is_floor)
        check_name_is_free(mjOBJ_GEOM, name);
    // Only its files, of those of all the assets
    const std::regex file_attribute("file=\"([^\"]*)\"");
    for (std::sregex_iterator i(object.model.xml.begin(), object.model.xml.end(), file_attribute), end; i != end; ++i)
        object.model.assets.emplace((*i)[1].str(), files.at((*i)[1].str()));
    const std::string prefix = name + "_";
    add_robot(object, prefix, pose, "");

    // The body of the asset is its only one, and has the name of the object
    rename_body(prefix + asset_body_name, name);
    if (is_floor)
    {
        // A geometry of the world, as that of add_floor(): MuJoCo would take the size of the scene from its body, which has none
        mjsBody* carrier = mjs_findBody(spec_, name.c_str());
        const mjsGeom* original = mjs_asGeom(mjs_firstChild(carrier, mjOBJ_GEOM, 0));
        mjsGeom* floor = mjs_addGeom(world(), mjs_getSpecDefault(spec_));
        mjs_setName(floor->element, name.c_str());
        floor->type = mjGEOM_PLANE;
        std::copy(original->size, original->size + 3, floor->size);
        mjs_setString(floor->material, mjs_getString(original->material));
        set_pose(floor->pos, floor->quat, pose, function_name);
        mjs_delete(spec_, carrier->element);
        return;
    }
    if (!body)
        return;
    mjsBody* added = mjs_findBody(spec_, name.c_str());
    if (mjsElement* joint = mjs_firstChild(added, mjOBJ_JOINT, 0); joint && *body != BODY::FREE)
        mjs_delete(spec_, joint);
    else if (!joint && *body == BODY::FREE)
        mjs_addFreeJoint(added);
    added->mocap = *body == BODY::KINEMATIC;
}

RobotDescription SceneBuilder::Impl::place_robot(mjSpec* child, const mjModel* model,
                                                 const int& root_id,
                                                 const RobotDescription& robot,
                                                 const std::string& prefix, const DQ& pose,
                                                 const std::string& parent_body,
                                                 const std::string& function_name)
{
    // MuJoCo names the default classes of an attached model after the prefix
    if (prefix.empty())
        throw std::invalid_argument(function_name + ". The prefix cannot be empty.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    mjsBody* parent = body_or_world(parent_body, function_name);
    const bool in_the_world = parent == world();
    int keyframe_id = -1;
    if (!robot.home_keyframe.empty())
    {
        keyframe_id = mj_name2id(model, mjOBJ_KEY, robot.home_keyframe.c_str());
        if (keyframe_id < 0)
            throw std::invalid_argument(function_name + ". The robot has no keyframe \""
                                        + robot.home_keyframe + "\".");
    }

    // The robot is attached by its root body (the robot's floor, lights, etc. are left out)
    const bool all_bodies = root_id == all_bodies_;
    for (const int& b : all_bodies ? root_bodies(model) : std::vector<int>{root_id})
    {
        const std::string name = name_of(model, mjOBJ_BODY, b);
        if (name.empty())
            throw std::invalid_argument(function_name + ". The root body of the robot must have a name.");
        check_name_is_free(mjOBJ_BODY, prefix + name);
    }
    // MuJoCo only allows free joints in bodies attached to the world
    if (!in_the_world)
        for (int j = 0; j < model->njnt; j++)
            if (model->jnt_type[j] == mjJNT_FREE && model->body_rootid[model->jnt_bodyid[j]] == root_id)
                throw std::invalid_argument(function_name + ". A robot with a floating base can only be "
                                            "added to the world, not to the body \"" + parent_body + "\".");

    // The "home" keyframe of the scene finds the joints and the actuators by their names. The ones without a
    // name are named: an actuator, after its joint (e.g., "joint1"), and a joint, "joint" and its number
    std::map<mjtObj, std::vector<std::string>> names;
    for (const mjtObj& type : {mjOBJ_JOINT, mjOBJ_ACTUATOR})
        for (mjsElement* e = mjs_firstElement(child, type); e; e = mjs_nextElement(child, e))
        {
            std::string name = mjs_getString(mjs_getName(e));
            const int id = mjs_getId(e);
            if (name.empty() && !(type == mjOBJ_JOINT && model->jnt_type[id] == mjJNT_FREE))
            {
                std::string base = (type == mjOBJ_JOINT ? "joint" : "actuator") + std::to_string(id);
                if (type == mjOBJ_ACTUATOR && (model->actuator_trntype[id] == mjTRN_JOINT
                                               || model->actuator_trntype[id] == mjTRN_JOINTINPARENT))
                    if (const std::string& joint = names[mjOBJ_JOINT].at(model->actuator_trnid[2*id]); !joint.empty())
                        base = joint;
                name = base;
                for (int k = 2; mjs_findElement(child, type, name.c_str()); k++)
                    name = base + "_" + std::to_string(k);
                mjs_setName(e, name.c_str());
            }
            names[type].resize(type == mjOBJ_JOINT ? model->njnt : model->nu);
            names[type].at(id) = name;
        }

    const std::map<std::string, const std::vector<unsigned char>*> files
        = relocate_files(child, robot.model, function_name);
    remove_unused(child);
    std::map<mjtObj, std::set<mjsElement*>> file_elements_before;
    for (const mjtObj& type : file_types)
        file_elements_before[type] = elements_of(spec_, type);
    std::set<mjsElement*> assets_before;
    for (const mjtObj& type : asset_types)
        assets_before.merge(elements_of(spec_, type));
    // MuJoCo keeps the keyframes and the default classes of a removed robot (see remove()). Delete
    // those that this one brings again, since a scene cannot have two with the same name.
    for (int k = 0; k < model->nkey; k++)
        if (mjsElement* key = mjs_findElement(spec_, mjOBJ_KEY, (prefix + name_of(model, mjOBJ_KEY, k)).c_str()))
            mjs_delete(spec_, key);
    delete_unused_default_class(spec_, prefix + "main");
    // The scene keeps its own options. MuJoCo warns about each one that is different, but these are chosen with the methods
    // of the builder
    child->option.timestep = spec_->option.timestep;
    child->option.integrator = spec_->option.integrator;
    mju_copy3(child->option.gravity, spec_->option.gravity);
    mjsFrame* frame = mjs_addFrame(parent, nullptr);
    set_pose(frame->pos, frame->quat, pose, function_name);
    mjsElement* attached = child->element;
    if (!all_bodies)
        attached = mjs_findBody(child, name_of(model, mjOBJ_BODY, root_id).c_str())->element;
    else
    {
        // All the world of the file, only with its bodies
        mjsBody* child_world = mjs_findBody(child, "world");
        for (const mjtObj& type : {mjOBJ_GEOM, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT})
            while (mjsElement* e = mjs_firstChild(child_world, type, 0))
                if (mjs_delete(child, e) != 0)
                    throw std::runtime_error(function_name + ". Failed to remove what is in the world of the file: "
                                             + mjs_getError(child));
    }
    if (!mjs_attach(frame->element, attached, prefix.c_str(), ""))
    {
        const std::string message = mjs_getError(spec_);
        mjs_delete(spec_, frame->element);
        throw std::runtime_error(function_name + ". Failed to attach the robot: " + message);
    }

    // The attach brings all the assets of the robot's model (see remove_unused()). Only those used by the robot are kept,
    // e.g., not those of the other bodies of its model
    const std::set<mjsElement*> used = used_assets(spec_);
    for (const mjtObj& type : asset_types)
        for (mjsElement* e : elements_of(spec_, type))
            if (!assets_before.count(e) && !used.count(e))
                mjs_delete(spec_, e);

    // The files of the robot that the scene uses
    for (const mjtObj& type : file_types)
        for (mjsElement* e : elements_of(spec_, type))
            if (!file_elements_before[type].count(e))
                for (const std::string* file : files_of(e))
                {
                    const auto it = files.find(*file);
                    if (it != files.end())
                        assets_.emplace(it->first, *it->second);
                }

    // The keyframes of the robot are replaced by the "home" keyframe of the scene. Its free bodies
    // keep their keyframe poses in the robot's frame, so they are moved to where it was placed.
    if (keyframe_id >= 0)
    {
        const mjtNum* key_qpos = model->key_qpos + keyframe_id * model->nq;
        const mjtNum* key_ctrl = model->key_ctrl + keyframe_id * model->nu;
        for (int j = 0; j < model->njnt; j++)
        {
            if (!all_bodies && model->body_rootid[model->jnt_bodyid[j]] != root_id)
                continue;  // of another robot, or an object, of the same file
            const int adr = model->jnt_qposadr[j];
            if (model->jnt_type[j] == mjJNT_FREE)
            {
                const std::string body_name = name_of(model, mjOBJ_BODY, model->jnt_bodyid[j]);
                if (!body_name.empty())
                    home_free_pose_[prefix + body_name] = qpos_from_pose(pose*pose_from_qpos(key_qpos + adr));
            }
            else
            {
                const std::string joint_name = names[mjOBJ_JOINT].at(j);
                const int size = model->jnt_type[j] == mjJNT_BALL ? 4 : 1;
                if (!joint_name.empty())
                    home_qpos_[prefix + joint_name] = std::vector<double>(key_qpos + adr, key_qpos + adr + size);
            }
        }
        for (int a = 0; a < model->nu; a++)
        {
            const std::string actuator_name = names[mjOBJ_ACTUATOR].at(a);
            if (!actuator_name.empty() && mjs_findElement(spec_, mjOBJ_ACTUATOR, (prefix + actuator_name).c_str()))
                home_ctrl_[prefix + actuator_name] = key_ctrl[a];
        }
    }

    // The names of the robot in the scene
    RobotDescription placed;
    placed.floating_base = robot.floating_base.empty() ? "" : prefix + robot.floating_base;
    for (const auto& name : robot.joint_names)
        placed.joint_names.push_back(prefix + name);
    for (const auto& name : robot.gripper_joint_names)
        placed.gripper_joint_names.push_back(prefix + name);
    placed.home_keyframe = home_keyframe_name_;
    for (const auto& name : robot.end_effector_sites)
        placed.end_effector_sites.push_back(prefix + name);
    placed.imu_site = robot.imu_site.empty() ? "" : prefix + robot.imu_site;
    return placed;
}

void SceneBuilder::Impl::remove(const std::string& name)
{
    if (name.empty() || name == "world")
        throw std::invalid_argument("Bad call in SceneBuilder::remove. Invalid name \"" + name + "\".");
    for (const mjtObj& type : {mjOBJ_BODY, mjOBJ_SITE, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_GEOM, mjOBJ_EQUALITY, mjOBJ_JOINT,
                               mjOBJ_ACTUATOR})
        if (remove(type, name))
            return;
    throw std::invalid_argument("Bad call in SceneBuilder::remove. There is no object, site, "
                                "light, weld, joint or actuator \"" + name + "\" in the scene.");
}

bool SceneBuilder::Impl::remove(const mjtObj& type, const std::string& name)
{
    {
        if (mjsElement* element = mjs_findElement(spec_, type, name.c_str()))
        {
            const std::set<mjsElement*> assets_before = used_assets(spec_);
            std::map<mjtObj, std::set<std::string>> names_before;
            for (const mjtObj& named_type : {mjOBJ_BODY, mjOBJ_JOINT, mjOBJ_SITE, mjOBJ_ACTUATOR, mjOBJ_EQUALITY})
                names_before[named_type] = names_of(spec_, named_type);

            // The sensors of a site go with it (those of the sites of a body are removed with it)
            if (type == mjOBJ_SITE)
            {
                std::vector<mjsElement*> sensors;
                for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_SENSOR); e; e = mjs_nextElement(spec_, e))
                {
                    const mjsSensor* sensor = mjs_asSensor(e);
                    if (sensor->objtype == mjOBJ_SITE && mjs_getString(sensor->objname) == name)
                        sensors.push_back(e);
                }
                for (mjsElement* e : sensors)
                    mjs_delete(spec_, e);
                for (mjsElement* e : elements_of(spec_, mjOBJ_EQUALITY))
                    if (const mjsEquality* equality = mjs_asEquality(e);
                        equality->objtype == mjOBJ_SITE && (*equality->name1 == name || *equality->name2 == name))
                        mjs_delete(spec_, e);
            }
            // MuJoCo keeps what uses a joint or an actuator
            mjsBody* body_of_joint = nullptr;
            if (type == mjOBJ_JOINT || type == mjOBJ_ACTUATOR)
            {
                const std::string function_name = "Bad call in SceneBuilder::remove";
                if (type == mjOBJ_JOINT)
                {
                    joint_of(name, function_name);
                    body_of_joint = mjs_getParent(element);
                }
                remove_users(type, name, function_name);
                new_body_types_ = true;
            }
            mjs_delete(spec_, element);
            if (body_of_joint)
                update_joint_exclude(body_of_joint);
            update_connection_excludes();

            // The assets that only the removed element used go with it (MuJoCo keeps them, so their
            // names could not be used again). Those that nothing used before are kept.
            const std::set<mjsElement*> assets_after = used_assets(spec_);
            for (mjsElement* e : assets_before)
                if (!assets_after.count(e))
                    mjs_delete(spec_, e);
            remove_unused_files();

            // The names that are gone, and their home values
            for (const auto& [named_type, names] : names_before)
            {
                const std::set<std::string> names_after = names_of(spec_, named_type);
                for (const std::string& old_name : names)
                {
                    if (old_name.empty() || names_after.count(old_name))
                        continue;
                    removed_[named_type].insert(old_name);
                    if (named_type == mjOBJ_BODY)
                        home_free_pose_.erase(old_name);
                    else if (named_type == mjOBJ_JOINT)
                        home_qpos_.erase(old_name);
                    else if (named_type == mjOBJ_ACTUATOR)
                        home_ctrl_.erase(old_name);
                }
            }
            return true;
        }
    }
    return false;
}

void SceneBuilder::Impl::remove_site(const std::string& name)
{
    if (own_body(name))
        remove(mjOBJ_BODY, name);
    else if (!remove(mjOBJ_SITE, name))
        throw std::invalid_argument("There is no site \"" + name + "\" in the scene.");
}

bool SceneBuilder::Impl::has_sensor(const std::string& site, const mjtSensor& type) const
{
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_SENSOR); e; e = mjs_nextElement(spec_, e))
    {
        const mjsSensor* sensor = mjs_asSensor(e);
        if (sensor->type == type && sensor->objtype == mjOBJ_SITE && mjs_getString(sensor->objname) == site)
            return true;
    }
    return false;
}

mjsBody* SceneBuilder::Impl::own_body(const std::string& site) const
{
    mjsBody* body = mjs_findBody(spec_, site.c_str());
    mjsElement* element = mjs_findElement(spec_, mjOBJ_SITE, site.c_str());
    if (!body || !element || mjs_getParent(element) != body || mjs_getParent(body->element) != world()
        || !has_sensor(site, mjSENS_RANGEFINDER))
        return nullptr;
    // It has nothing else
    for (const mjtObj& type : {mjOBJ_BODY, mjOBJ_GEOM, mjOBJ_JOINT, mjOBJ_CAMERA, mjOBJ_LIGHT})
        if (mjs_firstChild(body, type, 0))
            return nullptr;
    return mjs_nextChild(body, element, 0) || mjs_firstChild(body, mjOBJ_SITE, 0) != element ? nullptr : body;
}

bool SceneBuilder::Impl::was_removed(const mjtObj& type, const std::string& name) const
{
    const auto it = removed_.find(type);
    return it != removed_.end() && it->second.count(name) > 0;
}

void SceneBuilder::Impl::read_home(const mjModel* model, const int& keyframe_id)
{
    const mjtNum* key_qpos = model->key_qpos + keyframe_id * model->nq;
    const mjtNum* key_ctrl = model->key_ctrl + keyframe_id * model->nu;
    for (int j = 0; j < model->njnt; j++)
    {
        const int adr = model->jnt_qposadr[j];
        if (model->jnt_type[j] == mjJNT_FREE)
        {
            const std::string body_name = name_of(model, mjOBJ_BODY, model->jnt_bodyid[j]);
            if (!body_name.empty())
                home_free_pose_[body_name] = std::vector<double>(key_qpos + adr, key_qpos + adr + 7);
        }
        else
        {
            const std::string joint_name = name_of(model, mjOBJ_JOINT, j);
            const int size = model->jnt_type[j] == mjJNT_BALL ? 4 : 1;
            if (!joint_name.empty())
                home_qpos_[joint_name] = std::vector<double>(key_qpos + adr, key_qpos + adr + size);
        }
    }
    for (int a = 0; a < model->nu; a++)
    {
        const std::string actuator_name = name_of(model, mjOBJ_ACTUATOR, a);
        if (!actuator_name.empty())
            home_ctrl_[actuator_name] = key_ctrl[a];
    }
}

void SceneBuilder::Impl::fix_keyframes(mjSpec* spec, const mjModel* model) const
{
    if (mjsElement* key = mjs_findElement(spec, mjOBJ_KEY, home_keyframe_name_))
        mjs_delete(spec, key);
    add_home(spec, model);
}

void SceneBuilder::Impl::add_home(mjSpec* spec, const mjModel* model) const
{
    std::vector<double> qpos(model->qpos0, model->qpos0 + model->nq);
    std::vector<double> ctrl(model->nu, 0.0);
    for (int j = 0; j < model->njnt; j++)
    {
        const int adr = model->jnt_qposadr[j];
        if (model->jnt_type[j] == mjJNT_FREE)
        {
            auto it = home_free_pose_.find(name_of(model, mjOBJ_BODY, model->jnt_bodyid[j]));
            if (it != home_free_pose_.end())
                std::copy(it->second.begin(), it->second.end(), qpos.begin() + adr);
        }
        else
        {
            auto it = home_qpos_.find(name_of(model, mjOBJ_JOINT, j));
            const std::size_t size = model->jnt_type[j] == mjJNT_BALL ? 4 : 1;
            if (it != home_qpos_.end() && it->second.size() == size)
                std::copy(it->second.begin(), it->second.end(), qpos.begin() + adr);
        }
    }
    for (int a = 0; a < model->nu; a++)
    {
        auto it = home_ctrl_.find(name_of(model, mjOBJ_ACTUATOR, a));
        if (it != home_ctrl_.end())
            ctrl[a] = it->second;
    }

    mjsKey* key = mjs_addKey(spec);
    mjs_setName(key->element, home_keyframe_name_);
    mjs_setDouble(key->qpos, qpos.data(), static_cast<int>(qpos.size()));
    if (!ctrl.empty())
        mjs_setDouble(key->ctrl, ctrl.data(), static_cast<int>(ctrl.size()));
}

std::string SceneBuilder::Impl::to_xml() const
{
    const std::string function_name = "Bad call in SceneBuilder::build";
    // A copy, so that the builder can still be changed and built again
    struct SpecCopy
    {
        mjSpec* spec;
        ~SpecCopy() { if (spec) mj_deleteSpec(spec); }
    } copy{mj_copySpec(spec_)};
    if (!copy.spec)
        throw std::runtime_error(function_name + ". Failed to copy the scene.");
    // Write the inertia of every body: MuJoCo does not write a zero mass of a default class of geometries (e.g.,
    // that of the collision geometries of many robots), so their bodies would be heavier in the XML
    copy.spec->compiler.saveinertial = 1;
    remove_unused_materials(copy.spec);

    ScopedVFS vfs;
    for (const auto& [name, content] : assets_)
        if (!vfs.add(name, content.data(), content.size()))
            throw std::runtime_error(function_name + ". Failed to read the file \"" + name + "\".");

    mjModel* model = mj_compile(copy.spec, &vfs.vfs);
    if (!model)
        throw std::runtime_error(function_name + ". Invalid scene: " + mjs_getError(copy.spec));
    fix_keyframes(copy.spec, model);
    mj_deleteModel(model);
    model = mj_compile(copy.spec, &vfs.vfs);
    if (!model)
        throw std::runtime_error(function_name + ". Invalid scene: " + mjs_getError(copy.spec));
    mj_deleteModel(model);
    return write_xml(copy.spec, function_name);
}

std::string SceneBuilder::Impl::write_xml(const mjSpec* spec, const std::string& function_name)
{
    // Written with exact numbers: with the default 6 significant digits, the poses, inertias and
    // keyframes of the scene would change (e.g., a joint at pi/2 would be at 1.5708). The precision
    // is global in MuJoCo, so this is done by one thread at a time, and restored afterwards.
    static std::mutex precision_mutex;
    const std::lock_guard<std::mutex> lock(precision_mutex);
    struct ExactPrecision
    {
        const int previous = _mjPRIVATE__get_xml_precision();
        ExactPrecision() { _mjPRIVATE__set_xml_precision(0); }
        ~ExactPrecision() { _mjPRIVATE__set_xml_precision(previous); }
    } exact_precision;

    char error[1000] = "";
    const int size = mj_saveXMLString(spec, nullptr, 0, error, sizeof(error));
    if (size < 0)
        throw std::runtime_error(function_name + ". Failed to write the scene: " + error);
    std::vector<char> xml(size + 1, '\0');
    if (mj_saveXMLString(spec, xml.data(), static_cast<int>(xml.size()), error, sizeof(error)) != 0)
        throw std::runtime_error(function_name + ". Failed to write the scene: " + error);
    return std::string(xml.data());
}

SceneBuilder::Impl::SavedScene SceneBuilder::Impl::save(const mjSpec* spec, const Files& memory_files,
                                                        const std::filesystem::path& model_folder,
                                                        const std::filesystem::path& folder, const SceneTexts& texts)
{
    namespace fs = std::filesystem;
    const std::string function_name = "Bad call in Simulator::save_model";
    struct SpecCopy
    {
        mjSpec* spec;
        ~SpecCopy() { if (spec) mj_deleteSpec(spec); }
    } copy{mj_copySpec(spec)};
    if (!copy.spec)
        throw std::runtime_error(function_name + ". Failed to copy the scene.");
    copy.spec->compiler.saveinertial = 1;  // as in to_xml()
    remove_unused_materials(copy.spec);
    add_scene_texts(copy.spec, texts);

    // MuJoCo does not write the folders of the attached models (their meshdir, texturedir and own folder), so
    // their files would be lost, or worse, replaced by others with the same name: all the paths are written again,
    // relative to the folder of the saved file.
    SavedScene scene;
    Files all_files;                           // to compile it, by their new path
    std::map<std::string, std::string> paths;  // original path -> new one
    std::set<mjSpec*> origins = {copy.spec};
    auto new_path = [&](const std::string& original) {
        // In memory, or in the disk. A file of add_mesh() is not in the meshdir of the model: it is found by its name.
        auto memory = memory_files.find(original);
        const fs::path file = model_folder / original;
        std::error_code error;
        const bool on_disk = memory == memory_files.end() && !model_folder.empty() && fs::is_regular_file(file, error);
        for (auto it = memory_files.begin(); memory == memory_files.end() && !on_disk && it != memory_files.end(); ++it)
            if (strip_path(it->first) == strip_path(original))
                memory = it;
        if (!on_disk && memory == memory_files.end())
            throw std::runtime_error(function_name + ". Failed to find the file \"" + original + "\" of the model.");
        const std::vector<unsigned char> content = on_disk ? read_file(file.string(), function_name) : memory->second;

        // Already in the folder of the saved file: used where it is
        if (on_disk)
        {
            const fs::path relative = fs::weakly_canonical(file).lexically_relative(fs::weakly_canonical(folder));
            if (!relative.empty() && *relative.begin() != "..")
            {
                all_files[relative.generic_string()] = content;
                return relative.generic_string();
            }
        }
        // Otherwise it is copied. Files of the same name can be different, also one that is already there.
        const fs::path in_memory = on_disk ? fs::path() : fs::path(memory->first).lexically_normal();
        const bool keep_path = !in_memory.empty() && in_memory.is_relative() && *in_memory.begin() != "..";
        std::string path = keep_path ? in_memory.generic_string() : "assets/" + strip_path(original);
        auto is_another = [&](const std::string& p) {
            const auto it = all_files.find(p);
            if (it != all_files.end())
                return it->second != content;
            return fs::exists(folder / p) && read_file((folder / p).string(), function_name) != content;
        };
        if (is_another(path))
            path = (fs::path(path).parent_path() / strip_path(scene_path(original, content))).generic_string();
        all_files[path] = content;
        scene.files[path] = content;
        return path;
    };
    for (const mjtObj& type : file_types)
    {
        mjsElement* e = mjs_firstElement(copy.spec, type);
        for (; e; e = mjs_nextElement(copy.spec, e))
        {
            if (mjSpec* origin = mjs_getOriginSpec(e))
                origins.insert(origin);
            for (std::string* name : files_of(e))
            {
                if (name->empty())
                    continue;
                const std::string original = original_path(copy.spec, e, *name);
                const auto it = paths.find(original);
                *name = it != paths.end() ? it->second : paths.emplace(original, new_path(original)).first->second;
            }
        }
    }

    // The paths are now relative to the new folder. The attached models are shared with the scene, which goes on:
    // they get their folders back.
    struct Folders
    {
        struct Values { mjSpec* spec; std::string meshdir, texturedir, folder; mjtBool strippath; };
        std::vector<Values> values;
        explicit Folders(const std::set<mjSpec*>& specs)
        {
            for (mjSpec* s : specs)
            {
                values.push_back({s, mjs_getString(s->compiler.meshdir), mjs_getString(s->compiler.texturedir),
                                  mjs_getString(s->modelfiledir), s->strippath});
                set(s, "", "", "", 0);
            }
        }
        ~Folders()
        {
            for (const Values& v : values)
                set(v.spec, v.meshdir, v.texturedir, v.folder, v.strippath);
        }
        static void set(mjSpec* s, const std::string& meshdir, const std::string& texturedir, const std::string& folder,
                        const mjtBool& strippath)
        {
            mjs_setString(s->compiler.meshdir, meshdir.c_str());
            mjs_setString(s->compiler.texturedir, texturedir.c_str());
            mjs_setString(s->modelfiledir, folder.c_str());
            s->strippath = strippath;
        }
    } folders(origins);

    ScopedVFS vfs;
    for (const auto& [name, content] : all_files)
        if (!vfs.add(name, content.data(), content.size()))
            throw std::runtime_error(function_name + ". Failed to read the file \"" + name + "\".");
    mjModel* model = mj_compile(copy.spec, &vfs.vfs);
    if (!model)
        throw std::runtime_error(function_name + ". Invalid scene: " + mjs_getError(copy.spec));
    mj_deleteModel(model);
    scene.xml = write_xml(copy.spec, function_name);
    // MuJoCo writes how many keyframes there are, which the keyframes already say, and then warns when this model is added to a scene
    std::smatch number;
    if (std::regex_search(scene.xml, number, std::regex("\n *<size nkey=\"([0-9]+)\"/>\n\n?")))
    {
        const std::regex key("<key[ />]");
        if (std::distance(std::sregex_iterator(scene.xml.begin(), scene.xml.end(), key), std::sregex_iterator()) == std::stoi(number[1].str()))
            scene.xml.erase(static_cast<std::size_t>(number.position(0)), static_cast<std::size_t>(number.length(0)) - 1);
    }
    return scene;
}

/// @endcond

//--------------------------------------------------------------------------------------------------
// SceneBuilder
//--------------------------------------------------------------------------------------------------

/**
 * @brief Start an empty scene, with a sky and a headlight, and the default physics options of the
 *        builder (timestep 0.002 s, IMPLICITFAST integrator, gravity -9.81 m/s^2 along z).
 * @param name Name of the model (shown as the title of the window).
 */
SceneBuilder::SceneBuilder(const std::string& name)
    : impl_(std::make_unique<Impl>(name))
{
}

SceneBuilder::SceneBuilder(std::unique_ptr<Impl> impl)
    : impl_(std::move(impl))
{
}

SceneBuilder::~SceneBuilder() = default;
SceneBuilder::SceneBuilder(SceneBuilder&&) noexcept = default;
SceneBuilder& SceneBuilder::operator=(SceneBuilder&&) noexcept = default;

/**
 * @brief Set the timestep of the simulation
 * @param timestep Timestep in seconds (default: 0.002).
 */
void SceneBuilder::set_timestep(const double& timestep)
{
    if (!std::isfinite(timestep) || timestep <= 0)
        throw std::invalid_argument(error_msg_layout_ + "set_timestep. The timestep must be positive.");
    impl_->spec_->option.timestep = timestep;
}

/**
 * @brief Set the numerical integrator (default: IMPLICITFAST)
 */
void SceneBuilder::set_integrator(const INTEGRATOR& integrator)
{
    impl_->spec_->option.integrator = to_mujoco(integrator);
}

/**
 * @brief Set the gravity
 * @param gravity Gravity in the world frame, in m/s^2, as a pure quaternion. The scenes have -9.81*k_ if it is not set.
 *
 * @code
 * scene.set_gravity(DQ(0));     // without gravity, e.g., in space
 * scene.set_gravity(-1.62*k_);  // on the Moon
 * @endcode
 *
 * @throws std::invalid_argument If it is not a pure quaternion
 */
void SceneBuilder::set_gravity(const DQ_robotics::DQ& gravity)
{
    if (!is_pure_quaternion(gravity) || !gravity.q.allFinite())
        throw std::invalid_argument(error_msg_layout_ + "set_gravity. The gravity must be a pure quaternion.");
    set_gravity(Vector3d(gravity.q(1), gravity.q(2), gravity.q(3)));
}

/**
 * @brief Set the gravity
 * @param gravity Its three components in the world frame, in m/s^2.
 * @throws std::invalid_argument If they are not three
 */
void SceneBuilder::set_gravity(std::initializer_list<double> gravity)
{
    if (gravity.size() != 3)
        throw std::invalid_argument(error_msg_layout_ + "set_gravity. The gravity must have three components.");
    set_gravity(Vector3d(*gravity.begin(), *(gravity.begin() + 1), *(gravity.begin() + 2)));
}

/**
 * @brief Set the gravity
 * @param gravity Gravity in the world frame, in m/s^2.
 */
void SceneBuilder::set_gravity(const Eigen::Vector3d& gravity)
{
    for (int k = 0; k < 3; k++)
        impl_->spec_->option.gravity[k] = gravity(k);
}

/**
 * @brief Add an infinite floor (a plane at z = 0) with a checker pattern
 * @param name Name of the floor geometry.
 */
void SceneBuilder::add_floor(const std::string& name)
{
    impl_->check_name_is_free(mjOBJ_GEOM, name);
    mjSpec* spec = impl_->spec_;
    const std::string texture_name = name + "_texture";
    const std::string material_name = name + "_material";

    mjsTexture* texture = mjs_addTexture(spec, nullptr);
    mjs_setName(texture->element, texture_name.c_str());
    texture->type = mjTEXTURE_2D;
    texture->builtin = mjBUILTIN_CHECKER;
    texture->mark = mjMARK_EDGE;
    const double rgb1[3] = {0.2, 0.3, 0.4};
    const double rgb2[3] = {0.1, 0.2, 0.3};
    std::copy(rgb1, rgb1 + 3, texture->rgb1);
    std::copy(rgb2, rgb2 + 3, texture->rgb2);
    std::fill(texture->markrgb, texture->markrgb + 3, 0.8);
    texture->width = 300;
    texture->height = 300;

    mjsMaterial* material = mjs_addMaterial(spec, nullptr);
    mjs_setName(material->element, material_name.c_str());
    mjs_setInStringVec(material->textures, mjTEXROLE_RGB, texture_name.c_str());
    material->texuniform = 1;
    material->texrepeat[0] = 5;
    material->texrepeat[1] = 5;
    material->reflectance = 0.2f;

    mjsGeom* floor = mjs_addGeom(impl_->world(), nullptr);
    mjs_setName(floor->element, name.c_str());
    floor->type = mjGEOM_PLANE;
    floor->size[0] = 0;  // infinite
    floor->size[1] = 0;
    floor->size[2] = 0.05;
    mjs_setString(floor->material, material_name.c_str());
}

/**
 * @brief Set the sky: six images around the scene, always far away, instead of the blue gradient of the scene (or of the sky
 *        that it has)
 * @param images A PNG file for each side of a cube (a sky box, or cube map), as it is seen from its center. The front is
 *        towards -y, and then the right is towards -x. The lower side of the image up is next to the image front, and also the
 *        upper side of the image down. They must be square, and of the same size. They are read now and stored in the scene.
 *
 * It is only what is seen behind the scene: it does not light the objects. With Filament, the light of a sky, which is also
 * reflected in the metals, needs a light of MuJoCo of the type "image", in the XML of the model.
 *
 * MuJoCo draws the images of a sky box as in a mirror. Here, they are seen as in their files.
 *
 * Example usage:
 * @code
 * SceneBuilder::SkyImages images;
 * images.right = "right.png";
 * images.left = "left.png";
 * images.up = "up.png";
 * images.down = "down.png";
 * images.front = "front.png";
 * images.back = "back.png";
 * scene.set_sky(images);
 * @endcode
 *
 * @throws std::invalid_argument If one of the files is missing in images, or is not a PNG
 * @throws std::runtime_error If a file cannot be read, or the images are not valid (e.g., of different sizes)
 */
void SceneBuilder::set_sky(const SkyImages& images)
{
    impl_->set_sky(images, error_msg_layout_ + "set_sky");
}

/**
 * @brief Add a light
 * @param name Name of the light.
 * @param position Position of the light in the frame of parent_body (in the world if it is empty), as a pure quaternion.
 * @param direction Direction of the light in the same frame, as a pure quaternion (default: down).
 * @param directional If true, a directional light (like the sun, from far away); otherwise a spot
 *        light at the position.
 * @param parent_body The body that carries the light (e.g., the head of a robot, with its prefixed name).
 *
 * To tilt a directional light, tilt it along x or along y, e.g., DQ(0, 0.36, 0, -1), but not along both.
 * Otherwise, MuJoCo may draw black dots on a part of the floor: the shadow map is shifted by up to one
 * pixel, so the floor casts shadows on itself. They do not affect the simulation.
 */
void SceneBuilder::add_light(const std::string& name, const DQ& position, const DQ& direction,
                             const bool& directional, const std::string& parent_body)
{
    const std::string function_name = error_msg_layout_ + "add_light";
    impl_->check_name_is_free(mjOBJ_LIGHT, name);
    mjsBody* parent = impl_->body_or_world(parent_body, function_name);
    if (direction.vec3().norm() == 0)
        throw std::invalid_argument(function_name + ". The direction cannot be zero.");
    mjsLight* light = mjs_addLight(parent, nullptr);
    mjs_setName(light->element, name.c_str());
    Impl::set_light_pose(light, position, direction);
    light->type = directional ? mjLIGHT_DIRECTIONAL : mjLIGHT_SPOT;
    light->castshadow = 1;
}

/**
 * @brief Move a light to another body, which carries it from then on. It keeps its name and its properties.
 * @param name Name of the light.
 * @param position,direction Its new position and direction, in the frame of parent_body, as in add_light().
 * @param parent_body The body that carries it (the world if it is empty).
 * @throws std::invalid_argument If there is no such light or body, or the direction is zero.
 */
void SceneBuilder::attach_light(const std::string& name, const DQ& position, const DQ& direction,
                                const std::string& parent_body)
{
    const std::string function_name = error_msg_layout_ + "attach_light";
    mjsElement* element = mjs_findElement(impl_->spec_, mjOBJ_LIGHT, name.c_str());
    if (!element)
        throw std::invalid_argument(function_name + ". There is no light \"" + name + "\" in the scene.");
    mjsBody* parent = impl_->body_or_world(parent_body, function_name);
    if (direction.vec3().norm() == 0)
        throw std::invalid_argument(function_name + ". The direction cannot be zero.");
    // As with the sites, a copy takes its place
    mjsLight* light = mjs_addLight(parent, mjs_getSpecDefault(impl_->spec_));
    Impl::set_light_pose(light, position, direction);
    Impl::copy_light(mjs_asLight(element), light);
    mjs_delete(impl_->spec_, element);
    mjs_setName(light->element, name.c_str());
}

/**
 * @brief Add a box
 * @param name Name of the object (its body and its geometry).
 * @param pose Pose of the center of the box in the world, or in the frame of parent_body.
 * @param half_sizes Half of the size of the box along its x, y and z axes, in meters.
 * @param body FIXED (welded to the world or to parent_body, the default), KINEMATIC (moved by the
 *        program with Simulator::set_body_pose()) or FREE (a floating base that falls,
 *        collides and can be pushed).
 * @param rgba Color, with each component between 0 and 1.
 * @param mass Mass in kg (only used by FREE objects, and by those on a parent_body).
 * @param parent_body The body that carries the object, which must then be FIXED: a body of the scene
 *        or of a robot (with its prefixed name). Empty (the default): the object is in the world.
 *
 * With a parent_body, the object moves with that body as a single rigid body, and does not collide with
 * it. E.g., a tool on the last link of an arm, or an object made of several shapes:
 * @code
 * scene.add_box("bin", x_bin, {0.1, 0.1, 0.005}, BODY::FREE, gray, 0.2);
 * scene.add_box("bin_left", 1 + 0.5*E_*(0.1*j_ + 0.05*k_), {0.1, 0.005, 0.05}, BODY::FIXED, gray, 0.1, "bin");
 * @endcode
 * Removing the parent_body removes the object too.
 *
 * @throws std::invalid_argument If the name is in use, there is no parent_body, the pose is not a unit
 *         dual quaternion, a size is negative, the mass is invalid, or an object on a parent_body is
 *         not FIXED
 */
void SceneBuilder::add_box(const std::string& name, const DQ& pose, const Vector3d& half_sizes,
                           const BODY& body, const Vector4d& rgba, const double& mass,
                           const std::string& parent_body)
{
    const double size[3] = {half_sizes(0), half_sizes(1), half_sizes(2)};
    impl_->add_primitive(name, pose, mjGEOM_BOX, size, body, rgba, mass, parent_body);
}

/**
 * @brief Add a sphere
 * @param radius Radius in meters.
 * @param name,pose,body,rgba,mass,parent_body See add_box().
 */
void SceneBuilder::add_sphere(const std::string& name, const DQ& pose, const double& radius,
                              const BODY& body, const Vector4d& rgba, const double& mass,
                              const std::string& parent_body)
{
    const double size[3] = {radius, 0, 0};
    impl_->add_primitive(name, pose, mjGEOM_SPHERE, size, body, rgba, mass, parent_body);
}

/**
 * @brief Add a cylinder along the z axis of its pose
 * @param radius Radius in meters.
 * @param half_length Half of the length in meters.
 * @param name,pose,body,rgba,mass,parent_body See add_box().
 */
void SceneBuilder::add_cylinder(const std::string& name, const DQ& pose, const double& radius,
                                const double& half_length, const BODY& body, const Vector4d& rgba,
                                const double& mass, const std::string& parent_body)
{
    const double size[3] = {radius, half_length, 0};
    impl_->add_primitive(name, pose, mjGEOM_CYLINDER, size, body, rgba, mass, parent_body);
}

/**
 * @brief Add a capsule along the z axis of its pose
 * @param radius Radius in meters.
 * @param half_length Half of the length of the cylindrical part, in meters.
 * @param name,pose,body,rgba,mass,parent_body See add_box().
 */
void SceneBuilder::add_capsule(const std::string& name, const DQ& pose, const double& radius,
                               const double& half_length, const BODY& body, const Vector4d& rgba,
                               const double& mass, const std::string& parent_body)
{
    const double size[3] = {radius, half_length, 0};
    impl_->add_primitive(name, pose, mjGEOM_CAPSULE, size, body, rgba, mass, parent_body);
}

/**
 * @brief Add a mesh, from a file
 * @param pose Pose of the frame of the file (its origin and axes) in the world, or in the frame of
 *        parent_body.
 * @param file Path of an STL (binary), OBJ or MSH file. It is read now, and stored in the scene: it is not
 *        needed later. The colors and textures of the file are not used.
 * @param scale Factor that turns the units of the file into meters, e.g., 0.001 for a file in millimeters.
 * @param origin The point of the file, as a pure quaternion in its units, that is placed at the pose, instead of the origin of
 *        the file. It is useful for a part of an assembly, which can be far from it.
 * @param name,body,rgba,mass,parent_body See add_box().
 *
 * @code
 * scene.add_mesh("mug", x_mug, "mug.stl", BODY::FREE, {0.9, 0.9, 0.9, 1}, 0.3, 0.001);
 * @endcode
 *
 * @note MuJoCo uses the convex hull of the mesh in the contacts: a mug collides as if it were full, although
 *       it is drawn hollow. Its center of mass and its inertia are those of the convex hull too. For a
 *       hollow object, disable the collisions of the mesh with set_collisions(), and put simple objects
 *       on it (or several convex meshes) with parent_body.
 * @note The objects with the same file and scale share the mesh. Large meshes make build() and
 *       Simulator::edit_scene() slower.
 * @throws std::invalid_argument If the scale is not positive, the origin is not a pure quaternion, or as add_box()
 * @throws std::runtime_error If the file cannot be read, or is not a valid mesh (with MuJoCo's message)
 */
void SceneBuilder::add_mesh(const std::string& name, const DQ& pose, const std::string& file,
                            const BODY& body, const Vector4d& rgba, const double& mass,
                            const double& scale, const std::string& parent_body, const DQ& origin)
{
    const std::string function_name = error_msg_layout_ + "add_mesh";
    if (!is_pure_quaternion(origin) || !vec4(origin).allFinite())
        throw std::invalid_argument(function_name + ". The origin must be a pure quaternion.");
    const Vector3d point = vec3(origin);
    if (!std::isfinite(scale) || scale <= 0)
        throw std::invalid_argument(function_name + ". The scale must be positive.");
    const std::set<mjsElement*> meshes_before = elements_of(impl_->spec_, mjOBJ_MESH);
    const auto assets_before = impl_->assets_;
    const std::string mesh = impl_->add_mesh_asset(file, scale, point.data(), function_name);
    try
    {
        const double size[3] = {0, 0, 0};
        impl_->add_primitive(name, pose, mjGEOM_MESH, size, body, rgba, mass, parent_body, mesh);
    }
    catch (...)
    {
        // Without the object, its mesh is not needed
        for (mjsElement* e : elements_of(impl_->spec_, mjOBJ_MESH))
            if (!meshes_before.count(e))
                mjs_delete(impl_->spec_, e);
        impl_->assets_ = assets_before;
        throw;
    }
}

/**
 * @brief Add a plane, e.g., a wall, a ceiling or a slope
 * @param name Name of the object (its body and its geometry).
 * @param pose Pose of the center of the plane in the world. The z axis is its normal: the plane is solid
 *        below it.
 * @param half_sizes Half of the size of the drawn plane along its x and y axes, in meters. 0 (the
 *        default): it is drawn as infinite along that axis.
 * @param body FIXED (the default) or KINEMATIC (moved by the program with
 *        Simulator::set_body_pose()). A plane cannot be FREE.
 * @param rgba Color, with each component between 0 and 1.
 *
 * @note In MuJoCo the contacts of a plane are always infinite: half_sizes only changes how it is drawn (and
 *       what the rangefinders see). For a surface that ends, e.g., a ramp or a platform, use a thin box.
 * @note Everything behind the plane is inside it, and is pushed out.
 * @throws std::invalid_argument If the name is in use, the pose is not a unit dual quaternion, a size is
 *         negative, or body is FREE
 */
void SceneBuilder::add_plane(const std::string& name, const DQ& pose, const Vector2d& half_sizes,
                             const BODY& body, const Vector4d& rgba)
{
    if (body == BODY::FREE)
        throw std::invalid_argument(error_msg_layout_ + "add_plane. A plane cannot be FREE: use a thin box.");
    // The third size is the distance between the lines of its grid
    const double size[3] = {half_sizes(0), half_sizes(1), 0.05};
    impl_->add_primitive(name, pose, mjGEOM_PLANE, size, body, rgba, 0, "");
}

/**
 * @brief Add an uneven terrain, given by its heights on a grid (a MuJoCo height field)
 * @param name Name of the object (its body and its geometry).
 * @param pose Pose in the world of the center of the grid, at height zero. The heights are along its z axis.
 * @param heights The heights, in meters: heights(i, j) is that of the point i of the grid along the x axis and j
 *        along the y axis, both growing with the axes. At least 2x2.
 * @param resolution Distance between two consecutive points of the grid, in meters. The terrain measures
 *        (heights.rows() - 1)*resolution along x and (heights.cols() - 1)*resolution along y.
 * @param rgba Color, with each component between 0 and 1.
 *
 * Between the points, the surface is made of triangles. It is solid down to 0.1 m below its lowest point, so an
 * object that goes further inside falls through.
 *
 * Example, waves of 5 cm in a terrain of 4x4 m:
 * @code
 * MatrixXd heights(81, 81);
 * for (int i = 0; i < 81; i++)
 *     for (int j = 0; j < 81; j++)
 *         heights(i, j) = 0.05*sin(0.05*i*M_PI)*sin(0.05*j*M_PI);
 * scene.add_terrain("terrain", DQ(1), heights, 0.05);
 * @endcode
 *
 * @note A terrain is FIXED. It does not collide with the planes nor with other terrains, which never move by
 *       themselves. Simulator::get_distance() does not support it.
 * @throws std::invalid_argument If the name is in use, the pose is not a unit dual quaternion, there are
 *         fewer than 2x2 heights, one is not finite, or the resolution is not positive
 */
void SceneBuilder::add_terrain(const std::string& name, const DQ& pose, const MatrixXd& heights,
                               const double& resolution, const Vector4d& rgba)
{
    const std::string function_name = error_msg_layout_ + "add_terrain";
    if (heights.rows() < 2 || heights.cols() < 2)
        throw std::invalid_argument(function_name + ". At least 2x2 heights are needed.");
    if (!heights.allFinite())
        throw std::invalid_argument(function_name + ". The heights must be finite.");
    if (!std::isfinite(resolution) || resolution <= 0)
        throw std::invalid_argument(function_name + ". The resolution must be positive.");
    impl_->check_name_is_free(mjOBJ_HFIELD, name);
    const double size[3] = {0, 0, 0};  // that of the height field
    impl_->add_primitive(name, pose, mjGEOM_HFIELD, size, BODY::FIXED, rgba, 0, "");

    // MuJoCo stores the heights from 0 (the lowest point) to 1 (the highest one). In its files: the number of rows
    // (along y) and of columns (along x), and the heights by rows, which is the order of Eigen (by columns) here.
    const double lowest = heights.minCoeff();
    const double range = heights.maxCoeff() - lowest;
    const MatrixXf elevation = ((heights.array() - lowest)/(range > 0 ? range : 1.0)).cast<float>();
    const std::int32_t dimensions[2] = {static_cast<std::int32_t>(heights.cols()),
                                        static_cast<std::int32_t>(heights.rows())};
    std::vector<unsigned char> content(sizeof(dimensions) + elevation.size()*sizeof(float));
    std::memcpy(content.data(), dimensions, sizeof(dimensions));
    std::memcpy(content.data() + sizeof(dimensions), elevation.data(), elevation.size()*sizeof(float));
    const std::string path = scene_path("terrain.hfield", content);
    impl_->assets_.emplace(path, content);

    mjsHField* hfield = mjs_addHField(impl_->spec_);
    mjs_setName(hfield->element, name.c_str());
    mjs_setString(hfield->file, path.c_str());
    hfield->size[0] = 0.5*resolution*static_cast<double>(heights.rows() - 1);
    hfield->size[1] = 0.5*resolution*static_cast<double>(heights.cols() - 1);
    hfield->size[2] = range > 0 ? range : 0.001;  // it must be positive, also if the terrain is flat
    hfield->size[3] = 0.1;                        // below the lowest point

    mjsGeom* geom = mjs_asGeom(mjs_findElement(impl_->spec_, mjOBJ_GEOM, name.c_str()));
    mjs_setString(geom->hfieldname, name.c_str());
    geom->pos[2] = lowest;
}

/**
 * @brief Add a site: a frame without physics (it has no mass and collides with nothing), e.g., a visual target to
 *        move with Simulator::set_site_pose(), or a marker on a link of a robot
 * @param name Name of the site.
 * @param pose Pose of the site in the frame of parent_body (in the world if it is empty).
 * @param size Radius of the sphere that shows the site, in meters.
 * @param rgba Color of the sphere.
 * @param parent_body The body that carries the site (e.g., a link of a robot, with its prefixed name).
 * @throws std::invalid_argument If the name is in use, there is no parent_body, the pose is not a unit dual
 *         quaternion, or a size is not positive
 */
void SceneBuilder::add_site(const std::string& name, const DQ_robotics::DQ& pose, const double& size,
                            const Eigen::Vector4d& rgba, const std::string& parent_body)
{
    add_site(name, pose, SITE_SHAPE::SPHERE, Vector3d(size, size, size), rgba, parent_body);
}

/**
 * @brief Add a site with another shape. E.g., a capsule around a link, that the robot carries but does not feel:
 * @code
 * scene.add_site("forearm", 1 + 0.5*E_*(0.15*k_), SceneBuilder::SITE_SHAPE::CAPSULE,
 *                {0.08, 0.15, 0}, {0.2, 0.6, 1, 0.4}, "arm_link4");
 * @endcode
 * @param shape,size The shape, and its size in meters (see SITE_SHAPE).
 * @param name,pose,rgba,parent_body See the add_site() above.
 */
void SceneBuilder::add_site(const std::string& name, const DQ_robotics::DQ& pose, const SITE_SHAPE& shape,
                            const Eigen::Vector3d& size, const Eigen::Vector4d& rgba, const std::string& parent_body)
{
    impl_->add_site(name, pose, Impl::to_mujoco(shape), size.data(), rgba, parent_body);
}

/**
 * @brief Move a site to another body, which carries it from then on. It keeps its name, shape and sensors.
 * @param name Name of the site.
 * @param pose Its new pose, in the frame of parent_body (in the world if it is empty).
 * @param parent_body The new body.
 * @throws std::invalid_argument If there is no such site or body, or the pose is not a unit dual quaternion
 */
void SceneBuilder::attach_site(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    impl_->attach_site(name, pose, parent_body);
}

/**
 * @brief Add an IMU: a site with an orientation sensor, a gyroscope and an accelerometer (MuJoCo
 *        framequat, gyro and accelerometer sensors, named name + "_orientation",
 *        "_angular_velocity" and "_linear_acceleration")
 * @param name Name of the IMU (its site), to read it with Simulator::get_imu_orientation(),
 *        get_imu_angular_velocity() and get_imu_linear_acceleration().
 * @param pose Pose of the IMU in the frame of parent_body (in the world if it is empty).
 * @param parent_body The body that carries the IMU (e.g., the floating base of a robot, with its
 *        prefixed name).
 * @throws std::invalid_argument If a name is in use, or there is no parent_body
 */
void SceneBuilder::add_imu(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    const std::string function_name = error_msg_layout_ + "add_imu";
    mjsSite* site = impl_->add_sensor_site(name, pose, parent_body,
                                           {"_orientation", "_angular_velocity", "_linear_acceleration"},
                                           function_name);
    site->type = mjGEOM_BOX;
    std::fill(site->size, site->size + 3, 0.01);
    const float rgba[4] = {0.2f, 0.3f, 0.9f, 0.8f};
    std::copy(rgba, rgba + 4, site->rgba);
    impl_->add_site_sensor(name + "_orientation", mjSENS_FRAMEQUAT, name);
    impl_->add_site_sensor(name + "_angular_velocity", mjSENS_GYRO, name);
    impl_->add_site_sensor(name + "_linear_acceleration", mjSENS_ACCELEROMETER, name);
}

/**
 * @brief Add a force/torque sensor: a site with MuJoCo force and torque sensors (named name +
 *        "_force" and "_torque"), which measure the interaction between a body and its parent body
 * @param name Name of the sensor (its site), to read it with Simulator::get_wrench().
 * @param pose Pose of the sensor in the frame of body: the frame of the measured wrench.
 * @param body The measured body (e.g., the last link of an arm, "z1_link06", for a wrist sensor):
 *        the sensor measures the wrench that its parent body exerts on it, so it holds what hangs
 *        from it (the hand, and what it grasps).
 * @throws std::invalid_argument If a name is in use, or there is no body with that name (the world
 *         has no parent, so it is not valid)
 */
void SceneBuilder::add_force_torque_sensor(const std::string& name, const DQ& pose, const std::string& body)
{
    const std::string function_name = error_msg_layout_ + "add_force_torque_sensor";
    if (body.empty() || body == "world")
        throw std::invalid_argument(function_name + ". The sensor must be on a body other than the world.");
    mjsSite* site = impl_->add_sensor_site(name, pose, body, {"_force", "_torque"}, function_name);
    site->type = mjGEOM_CYLINDER;
    site->size[0] = 0.015;
    site->size[1] = 0.005;
    const float rgba[4] = {0.9f, 0.5f, 0.1f, 0.8f};
    std::copy(rgba, rgba + 4, site->rgba);
    impl_->add_site_sensor(name + "_force", mjSENS_FORCE, name);
    impl_->add_site_sensor(name + "_torque", mjSENS_TORQUE, name);
}

/**
 * @brief Add a touch sensor: a box-shaped site with a MuJoCo touch sensor (named name + "_touch"),
 *        which measures the normal force of the contacts inside the box
 * @param name Name of the sensor (its site), to read it with Simulator::get_touch().
 * @param pose Pose of the center of the box in the frame of parent_body (in the world if it is
 *        empty).
 * @param half_sizes Half of the size of the box along its x, y and z axes, in meters. The box must
 *        contain the contact points: e.g., around a foot, larger than the foot.
 * @param parent_body The body whose contacts are measured (e.g., the foot of a robot). Only the
 *        contacts of the geometries of that body count.
 * @throws std::invalid_argument If a name is in use, a size is not positive, or there is no
 *         parent_body
 */
void SceneBuilder::add_touch_sensor(const std::string& name, const DQ& pose, const Vector3d& half_sizes,
                                    const std::string& parent_body)
{
    const std::string function_name = error_msg_layout_ + "add_touch_sensor";
    if ((half_sizes.array() <= 0).any())
        throw std::invalid_argument(function_name + ". The sizes must be positive.");
    mjsSite* site = impl_->add_sensor_site(name, pose, parent_body, {"_touch"}, function_name);
    site->type = mjGEOM_BOX;
    for (int k = 0; k < 3; k++)
        site->size[k] = half_sizes(k);
    const float rgba[4] = {0.2f, 0.9f, 0.2f, 0.15f};
    std::copy(rgba, rgba + 4, site->rgba);
    impl_->add_site_sensor(name + "_touch", mjSENS_TOUCH, name);
}

/**
 * @brief Add a rangefinder: a site with a MuJoCo rangefinder (named name + "_range"), which measures
 *        the distance to the first geometry along the z axis of the site
 * @param name Name of the rangefinder (its site), to read it with Simulator::get_range().
 * @param pose Pose of the rangefinder in the frame of parent_body (in the world if it is empty): it
 *        measures along its z axis.
 * @param parent_body The body that carries it (e.g., the base of a robot). The geometries of that
 *        body are not seen. In the world, the rangefinder gets its own fixed body (named name), so
 *        that it sees the floor and the other geometries of the world.
 * @throws std::invalid_argument If a name is in use, or there is no parent_body
 */
void SceneBuilder::add_rangefinder(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    const std::string function_name = error_msg_layout_ + "add_rangefinder";
    std::string body = parent_body;
    DQ site_pose = pose;
    if (parent_body.empty())
    {
        impl_->check_name_is_free(mjOBJ_SITE, name);  // before adding its body
        impl_->check_name_is_free(mjOBJ_SENSOR, name + "_range");
        impl_->check_name_is_free(mjOBJ_BODY, name);
        mjsBody* own_body = mjs_addBody(impl_->world(), nullptr);
        mjs_setName(own_body->element, name.c_str());
        set_pose(own_body->pos, own_body->quat, pose, function_name);
        body = name;
        site_pose = DQ(1);
    }
    mjsSite* site = impl_->add_sensor_site(name, site_pose, body, {"_range"}, function_name);
    site->type = mjGEOM_SPHERE;
    site->size[0] = 0.01;
    const float rgba[4] = {0.9f, 0.1f, 0.1f, 0.8f};
    std::copy(rgba, rgba + 4, site->rgba);
    mjsSensor* sensor = impl_->add_site_sensor(name + "_range", mjSENS_RANGEFINDER, name);
    sensor->intprm[0] = 1 << mjRAYDATA_DIST;  // the distance only (as the XML does by default)
}

/**
 * @brief Add a camera, rendered with Simulator::start_camera() (also in HEADLESS mode)
 * @param name Name of the camera.
 * @param pose Pose of the camera in the frame of parent_body (in the world if it is empty). The camera
 *        looks along the -z axis of its pose, with x to the right of the image and y up (MuJoCo's
 *        convention; look_at() gives such a pose). For ROS, the optical frame (z forward, x right,
 *        y down) is pose*i_ (a rotation of 180 degrees about x).
 * @param parent_body The body that carries the camera (e.g., the head of a robot, with its prefixed
 *        name).
 * @param fovy Vertical field of view, in degrees, in (0, 180).
 * @param width, height Resolution of the images, in pixels.
 * @throws std::invalid_argument If the name is in use, there is no parent_body, or a value is invalid
 */
void SceneBuilder::add_camera(const std::string& name, const DQ& pose, const std::string& parent_body,
                              const double& fovy, const int& width, const int& height)
{
    const std::string function_name = error_msg_layout_ + "add_camera";
    impl_->check_name_is_free(mjOBJ_CAMERA, name);
    if (!(fovy > 0 && fovy < 180))
        throw std::invalid_argument(function_name + ". The field of view must be in (0, 180) degrees.");
    if (width < 2 || height < 2)
        throw std::invalid_argument(function_name + ". The resolution must be at least 2x2 pixels.");
    mjsCamera* camera = mjs_addCamera(impl_->body_or_world(parent_body, function_name), nullptr);
    mjs_setName(camera->element, name.c_str());
    set_pose(camera->pos, camera->quat, pose, function_name);
    camera->fovy = fovy;
    camera->resolution[0] = width;
    camera->resolution[1] = height;
}

/**
 * @brief Move a camera to another body, which carries it from then on. It keeps its name and its images.
 * @param name Name of the camera.
 * @param pose Its new pose, in the frame of parent_body (in the world if it is empty), as in add_camera().
 * @param parent_body The new body.
 * @throws std::invalid_argument If there is no such camera or body, or the pose is not a unit dual quaternion
 */
void SceneBuilder::attach_camera(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    impl_->attach_camera(name, pose, parent_body);
}

/**
 * @brief The pose of a camera that looks at a point
 * @param position Position of the camera, as a pure quaternion.
 * @param target The point it looks at, as a pure quaternion (different from position).
 * @param up The direction towards the top of the image, as a pure quaternion (default: the z axis of
 *        the world). It must not be parallel to target - position.
 * @return The pose, in MuJoCo's convention for cameras: the camera looks along the -z axis of the pose,
 *         with x to the right of the image and y up.
 * @throws std::invalid_argument If target equals position, or up is parallel to the line of sight
 */
DQ SceneBuilder::look_at(const DQ& position, const DQ& target, const DQ& up)
{
    const Vector3d p = position.vec3();
    Vector3d forward = target.vec3() - p;
    if (forward.norm() < 1e-12)
        throw std::invalid_argument("Bad call in SceneBuilder::look_at. The target equals the position.");
    forward.normalize();
    Vector3d right = forward.cross(up.vec3());
    if (right.norm() < 1e-9)
        throw std::invalid_argument("Bad call in SceneBuilder::look_at. The up direction is parallel to "
                                    "the line of sight.");
    right.normalize();
    Matrix3d rotation;
    rotation.col(0) = right;                      // x: to the right of the image
    rotation.col(1) = right.cross(forward);       // y: up in the image
    rotation.col(2) = -forward;                   // z: backwards (the camera looks along -z)
    const Quaterniond q(rotation);
    const DQ r = DQ(q.w(), q.x(), q.y(), q.z()).normalize();
    const DQ t = p(0)*i_ + p(1)*j_ + p(2)*k_;
    return r + 0.5*E_*t*r;
}

/**
 * @brief Add a robot, e.g., one of the robots library
 * @param robot The robot (GenericQuadrupedRobot::description(), ...).
 * @param prefix Prefix added to every name of the robot, so that several robots can be added (e.g.,
 *        "arm_" turns the joint "joint1" into "arm_joint1"). It cannot be empty.
 * @param pose Where the robot is placed: the pose of the robot's world frame in the scene, or in the
 *        frame of parent_body. For a floating-base robot, its home configuration is moved there too.
 * @param parent_body The body that the robot is mounted on (e.g., the floating base of a
 *        quadruped, "dog_trunk", for an arm on its back), which then carries it. Empty (the
 *        default): the robot is placed in the world. Only robots without a floating base can be
 *        mounted on a body.
 * @return The description of the robot in the scene: its prefixed names, and "home" as its home
 *         keyframe (the keyframe of the scene, which also has the other robots at home). Its model
 *         is empty: load the scene with build().
 *
 * Only the root body of the robot (and what hangs from it, its actuators, etc.) is added: the
 * floor, lights and world sites of the robot's model are not. The physics options of the scene are
 * used, not those of the robot.
 *
 * To use the kinematics of a robot placed at pose x, move its reference frame, e.g.,
 * @code
 * auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", x);
 * DQ_SerialManipulatorDH kinematics = GenericManipulatorRobot::kinematics();
 * kinematics.set_reference_frame(x*kinematics.get_reference_frame());
 * @endcode
 * For a robot mounted at pose x on a body, its reference frame moves with the body: use
 * x_body*x*kinematics.get_reference_frame(), with x_body = Simulator::get_body_pose() of the
 * body (or get_base_pose(), for a floating base), updated as the body moves.
 *
 * The files of the robot (meshes, textures) must be in the assets of its model, as in the robots of
 * the robots library. They are added to the scene under robot_assets/, once even if the robot is
 * added several times.
 *
 * The actuators without a name are named after their joint, and the joints without a name, "joint" and
 * their number, since the "home" keyframe of the scene finds them by their names.
 *
 * @throws std::invalid_argument If the prefix is empty, there is no parent_body, the robot does not
 *         have exactly one body attached to its world, has a floating base and a parent_body, has
 *         no keyframe named home_keyframe, uses a file that is not in its assets, or if its names
 *         clash with the scene
 */
RobotDescription SceneBuilder::add_robot(const RobotDescription& robot,
                                         const std::string& prefix, const DQ& pose,
                                         const std::string& parent_body)
{
    return impl_->add_robot(robot, prefix, pose, parent_body);
}

/**
 * @brief Add a robot from an MJCF (XML) file, e.g., of MuJoCo Menagerie
 * @param file Path of the file, which can include others. It is read now, with its meshes and textures,
 *        which are stored in the scene as in add_robot().
 * @param prefix Prefix added to every name of the robot, which cannot be empty (see add_robot()).
 * @param pose Where the robot is placed (see add_robot()).
 * @param parent_body The body that the robot is mounted on, or empty for the world (see add_robot()).
 * @param root_body The body of the robot attached to the world of the file. Only needed if there are more
 *        bodies attached to it, e.g., an object, or another robot.
 * @return The description of the robot in the scene, with what the file tells, all with the prefix:
 *         - joint_names: the hinge and slide joints with an actuator, in the order of the actuators (or all of
 *           them, in the order of the file, if none has one). The joints of a gripper are among them.
 *         - floating_base: the root body, if it has a free joint.
 *         - home_keyframe: "home", the keyframe of the scene. It has the robot as in the "home" keyframe of
 *           the file, or, if there is none, at its initial configuration.
 *
 *         gripper_joint_names, end_effector_sites and imu_site are empty.
 *
 * As in add_robot(), only the root body (and what hangs from it, its actuators, etc.) is added. What is
 * directly in the world of the file (e.g., the floor, or the geometries of a base without a body) is not,
 * nor the sensors and the contact pairs that use it, and the physics options are those of the scene.
 *
 * Example:
 * @code
 * const auto left  = scene.add_robot_from_file("universal_robots_ur5e/ur5e.xml", "left_", x_left);
 * const auto right = scene.add_robot_from_file("universal_robots_ur5e/ur5e.xml", "right_", x_right);
 * sim.load_model(scene.build());
 * sim.reset_simulation("home");
 * VectorXd q = sim.get_joint_positions(left.joint_names);
 * @endcode
 *
 * @throws std::runtime_error If the file, or one that it uses, cannot be read or is not valid
 * @throws std::invalid_argument If the file is a URDF, there are several bodies attached to its world and no
 *         root_body, there is no root_body, or for the same reasons as add_robot()
 */
RobotDescription SceneBuilder::add_robot_from_file(const std::string& file,
                                                   const std::string& prefix, const DQ& pose,
                                                   const std::string& parent_body,
                                                   const std::string& root_body)
{
    return impl_->add_robot_from_file(file, prefix, pose, parent_body, root_body);
}

/**
 * @brief Add all the bodies of an MJCF (XML) file, e.g., a robot, or a table with some objects
 * @param file Path of the file, which can include others. It is read now, with its meshes and textures, which are stored
 *        in the scene as in add_robot().
 * @param prefix Prefix added to every name of the file, which cannot be empty.
 * @param pose Where the world frame of the file is placed in the scene. The bodies keep their poses with respect to it.
 * @return The names of the bodies attached to the world, with the prefix. Those that have no name in the file are named
 *         "body", "body_2", etc.
 *
 * What the file has directly in its world (the floor, the lights, the cameras, etc.) is not added, nor the sensors and the
 * contact pairs that use it, and the physics options are those of the scene. The "home" keyframe of the file, if it has
 * one, goes to that of the scene.
 *
 * To control a robot, add_robot_from_file() also returns the names of its joints.
 *
 * Example:
 * @code
 * scene.add_model_from_file("kitchen/table.xml", "table_", 1 + 0.5*E_*(1.5*i_));
 * @endcode
 *
 * @throws std::runtime_error If the file, or one that it uses, cannot be read or is not valid
 * @throws std::invalid_argument If the file is a URDF or has no bodies, the prefix is empty, or its names clash with the
 *         scene
 */
std::vector<std::string> SceneBuilder::add_model_from_file(const std::string& file, const std::string& prefix,
                                                           const DQ& pose)
{
    return impl_->add_model_from_file(file, prefix, pose);
}

/**
 * @brief Add an object of the library: furniture, a cardboard box, glassware, a floor, Suzanne (the monkey of Blender), or an environment
 * @param name Name of the object: its body, for Simulator::get_body_pose(), remove(), etc.
 * @param asset One of get_asset_names(), e.g., "table", "chair", "beaker", "suzanne_gold", "floor_concrete" or
 *        "environment_laboratory".
 * @param pose Pose of the object in the world. Its origin is at the center of its base, with z up, so that at z = 0 it is on
 *        the floor.
 * @param body See BODY. By default, what is light (chairs, stools, cardboard boxes, glassware and Suzanne) is FREE, and the rest is
 *        FIXED. A floor or an environment can only be FIXED.
 *
 * The assets are in the library, so no files are needed. Their materials have what the realistic images use: relief and
 * roughness maps, and metals (see Simulator::set_image_renderer()). Their contacts use simple shapes, which are in the
 * group 3 of geometries.
 *
 * The floors are infinite planes. As that of add_floor(), they are a geometry of the world, not a body, and the scene should
 * have only one: remove() the other one first.
 *
 * The environments (environment_*) are complete: a room or a hall with its floor and its lights, whose center is at the origin of the
 * object. The scene does not need add_floor() nor add_light(), and should have only one. They are made for the realistic images
 * (VIEW_MODE::REALISTIC and RENDERER::FILAMENT). Their light comes from an image, which does not turn with them: only move them.
 *
 * Example:
 * @code
 * scene.add_asset("floor", "floor_concrete");
 * scene.add_asset("table", "table", 1 + 0.5*E_*(0.5*i_));
 * scene.add_asset("monkey", "suzanne_gold", 1 + 0.5*E_*(0.5*i_ + 0.74*k_));  // on the table
 *
 * SceneBuilder other;
 * other.add_asset("laboratory", "environment_laboratory");  // with its floor and its lights
 * @endcode
 *
 * @throws std::invalid_argument If there is no such asset, the name is empty or already used, the pose is not a unit dual
 *         quaternion, or a floor or an environment is not FIXED
 */
void SceneBuilder::add_asset(const std::string& name, const std::string& asset, const DQ& pose,
                             const std::optional<BODY>& body)
{
    impl_->add_asset(name, asset, pose, body);
}

/**
 * @brief The names of the objects of the library, for add_asset(), in alphabetical order
 */
std::vector<std::string> SceneBuilder::get_asset_names()
{
    std::vector<std::string> names;
    for (const auto& [file, content] : files_of_the_assets())
        if (const std::filesystem::path path(file); path.extension() == asset_extension)
            names.push_back(path.stem().string());
    return names;
}

/**
 * @brief Remove an object, a site, a sensor, a camera, a light, a weld, the floor, a robot, a joint or an actuator
 * @param name Its name. For a sensor, the name of its site (e.g., of an IMU added with add_imu()). For
 *        a robot, the name of its root body with the prefix (e.g., "arm_base" or, for a
 *        floating-base robot, its floating base, e.g., "dog_trunk"): its joints, actuators and
 *        sensors are removed with it. The welds of a removed body are removed too. A joint is removed with its actuators and its
 *        sensors, and its body is then FIXED, where it is when the joint is at 0.
 *
 * The meshes, textures and materials that only it used are removed too, so the same names can be used
 * again (e.g., to add the robot again with the same prefix).
 * @param type Its type, only needed if something else has the same name. BODY is also for the floor.
 * @throws std::invalid_argument If there is nothing with that name
 */
void SceneBuilder::remove(const std::string& name, const ELEMENT& type)
{
    if (type == ELEMENT::ANY)
        impl_->remove(name);
    else if (type == ELEMENT::SITE)
        impl_->remove_site(name);
    else if (name.empty() || name == "world"
             || (!impl_->remove(Impl::to_mujoco(type), name)
                 && !(type == ELEMENT::BODY && impl_->remove(mjOBJ_GEOM, name))))  // the floor
        throw std::invalid_argument(error_msg_layout_ + "remove. There is no \"" + name + "\" in the scene.");
}

/**
 * @brief Change the name of a body, a site, a camera, a light, a joint or an actuator
 * @param name Its name. That of a robot is the name of its root body, and only that body is renamed.
 * @param new_name The new one.
 * @param type Its type, only needed if something else has the same name.
 *
 * The sensors, the actuators, the welds, the cameras, etc. that refer to it do it by the new name, and the sensors of a
 * site that are named after it (e.g., of add_imu()) are renamed too. In a loaded scene, it keeps its state, and its trails,
 * harness, etc. The program must use the new name from then on.
 *
 * @throws std::invalid_argument If there is nothing with that name, or the new one is used or empty, or a tendon uses a site or a joint
 */
void SceneBuilder::rename(const std::string& name, const std::string& new_name, const ELEMENT& type)
{
    const std::string function_name = error_msg_layout_ + "rename";
    const mjtObj found = impl_->find_type(name, type, function_name);
    if (new_name.empty())
        throw std::invalid_argument(function_name + ". The new name is empty.");
    impl_->rename(found, name, new_name);
}

/**
 * @brief Add a copy of a site, a camera or a light, on the same body, or of a body of the world with everything on it, e.g.,
 *        an object or a robot, with its joints, actuators and sensors
 * @param name The name of the original one (for a robot, that of its root body).
 * @param pose The pose of the copy: in the world, or in the frame of its body. A light shines along the -z axis of its
 *        pose, as a camera looks.
 * @param type Its type, only needed if something else has the same name.
 * @return The name of the copy: box_2 for a copy of box, box_3 for the next one. What is on a body has the same number at the
 *         end of its name.
 * @throws std::invalid_argument If there is nothing with that name, it is a body that is not attached to the world, or the
 *         pose is not a unit dual quaternion
 */
std::string SceneBuilder::duplicate(const std::string& name, const DQ& pose, const ELEMENT& type)
{
    return impl_->duplicate(impl_->find_type(name, type, error_msg_layout_ + "duplicate"), name, pose);
}

/**
 * @brief Change the shape and the size of an object
 * @param name Name of the object: a body with a single geometry, as those of add_box(), add_sphere(), etc., also if it is a link of a
 *        robot, with joints or with others on it. It cannot be a mesh, a plane or a terrain.
 * @param shape,size The new ones (see SITE_SHAPE for the size, in meters).
 *
 * It keeps its mass, its color, etc. What is on it stays where it is, and its joints too.
 * @throws std::invalid_argument If there is no such object, or the size is not positive
 */
void SceneBuilder::set_shape(const std::string& name, const SITE_SHAPE& shape, const Vector3d& size)
{
    const mjsGeom* geom = impl_->object_geom(name);
    const mjtGeom shapes[] = {mjGEOM_SPHERE, mjGEOM_CAPSULE, mjGEOM_CYLINDER, mjGEOM_ELLIPSOID, mjGEOM_BOX};
    if (!geom || std::find(std::begin(shapes), std::end(shapes), geom->type) == std::end(shapes))
        throw std::invalid_argument(error_msg_layout_ + "set_shape. \"" + name + "\" is not an object with a single "
                                    "geometry with one of the shapes of SITE_SHAPE.");
    Impl::ObjectEdit edit;
    edit.new_shape = true;
    edit.shape = Impl::to_mujoco(shape);
    std::copy(size.data(), size.data() + 3, edit.size);
    std::copy(geom->pos, geom->pos + 3, edit.geom_pos);
    std::copy(geom->quat, geom->quat + 4, edit.geom_quat);
    if (std::isfinite(geom->fromto[0]))  // given by its ends
    {
        mjtNum axis[3];
        mju_sub3(axis, geom->fromto, geom->fromto + 3);
        for (int k = 0; k < 3; k++)
            edit.geom_pos[k] = 0.5 * (geom->fromto[k] + geom->fromto[3 + k]);
        mju_quatZ2Vec(edit.geom_quat, axis);
    }
    edit.mass = impl_->object_mass(geom, mjs_findBody(impl_->spec_, name.c_str()));
    edit.default_mass = std::isnan(edit.mass);
    impl_->edit_object(name, edit);
}

/**
 * @brief Make an object or a site larger or smaller, as the Scale tool of the GUI
 * @param name Name of an object: a body, with everything on it, that is not a robot (it has no joints, except a free one), a floor, a
 *        terrain or an environment. Or that of a site.
 * @param factors How many times larger it becomes along each of its axes, e.g., {2, 1, 1} for twice as long along x. They are those of
 *        its geometry, if it has only one and it is not a mesh, or those of its body.
 * @param type Its type, only needed if something else has the same name.
 *
 * The origin of the object stays where it is. Its density stays the same, so the mass changes as the volume; use set_mass() after it to
 * give it another one. Some shapes need the same factor along some axes: a sphere along all of them, and a cylinder or a capsule
 * along x and y, as well as what is turned with respect to the axes of the object.
 * @code
 * scene.scale("crate", {2, 1, 1});
 * scene.scale("mug", 1.5);
 * @endcode
 * @throws std::invalid_argument If there is no such object, the factors are not positive, or its shapes do not allow them
 */
void SceneBuilder::scale(const std::string& name, const Eigen::Vector3d& factors, const ELEMENT& type)
{
    const std::string function_name = error_msg_layout_ + "scale";
    const mjtObj found = impl_->find_type(name, type, function_name);
    if (!factors.allFinite() || !(factors.minCoeff() > 0))
        throw std::invalid_argument(function_name + ". The factors must be positive.");
    if (found == mjOBJ_BODY)
        return impl_->scale_object(name, factors, function_name);
    if (found != mjOBJ_SITE)
        throw std::invalid_argument(function_name + ". \"" + name + "\" is not an object or a site.");
    mjsSite* site = mjs_asSite(mjs_findElement(impl_->spec_, mjOBJ_SITE, name.c_str()));
    AxisTies ties;
    const mjtNum identity[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    ties.add(identity, site->type);
    if (!ties.allow(factors.data()))
        throw std::invalid_argument(function_name + ". The shape of \"" + name + "\" does not allow a different factor for each of these axes.");
    if (std::isfinite(site->fromto[0]))
        for (int k = 0; k < 3; k++)
        {
            const double center = 0.5*(site->fromto[k] + site->fromto[3 + k]), half = 0.5*(site->fromto[k] - site->fromto[3 + k]);
            site->fromto[k] = center + factors[2]*half;
            site->fromto[3 + k] = center - factors[2]*half;
        }
    scale_size(site->type, factors.data(), site->size);
}

/**
 * @brief Make an object or a site larger or smaller, with the same factor along all its axes, which any shape allows
 * @param name,type See the other scale().
 * @param factor How many times larger it becomes.
 * @throws std::invalid_argument If there is no such object, or the factor is not positive
 */
void SceneBuilder::scale(const std::string& name, const double& factor, const ELEMENT& type)
{
    scale(name, Vector3d(factor, factor, factor), type);
}

/**
 * @brief Change the mass of an object or of a link of a robot. MuJoCo computes its inertia with its shape.
 * @param name Name of an object, with everything on it, except an environment. Or that of a link of a robot: a body with joints, or that carries others
 *        with joints. Then it is only the mass of this link, without those that it carries.
 * @param mass In kg. If the object has several geometries, e.g., those of add_asset(), it is that of all of them, and each one keeps its
 *        part of the total. Its center of mass stays in the same place. If a file gives its inertia, it changes as its mass.
 * @throws std::invalid_argument If there is no such object, it has several geometries and none of them has a mass, or the mass is not
 *         positive
 */
void SceneBuilder::set_mass(const std::string& name, const double& mass)
{
    if (!std::isfinite(mass) || !(mass > 0))
        throw std::invalid_argument(error_msg_layout_ + "set_mass. The mass must be positive.");
    const mjsGeom* geom = impl_->object_geom(name);
    mjsBody* body = mjs_findBody(impl_->spec_, name.c_str());
    if (!geom || (mjs_firstChild(body, mjOBJ_BODY, 0) && !Impl::has_joints(body)))
        return impl_->set_total_mass(name, mass, error_msg_layout_ + "set_mass");
    Impl::ObjectEdit edit;
    edit.new_mass = true;
    edit.mass = mass;
    impl_->edit_object(name, edit);
}

/**
 * @brief Change how an object moves: FIXED, KINEMATIC or FREE
 * @param name Name of the object, which must be in the world (see set_shape(), but it can also be a mesh), without joints. It can carry
 *        others: e.g., FREE for the base of a robot that is not fixed to the floor.
 * @param body See BODY.
 *
 * In a loaded scene, it stays where it is now. A FIXED or KINEMATIC object has no mass of its own (its density is that of the
 * water): if it becomes FREE, give it one with set_mass().
 * @throws std::invalid_argument If there is no such object, or it is on another body
 */
void SceneBuilder::set_body(const std::string& name, const BODY& body)
{
    const mjsGeom* geom = impl_->object_geom(name);
    if (!geom)
        throw std::invalid_argument(error_msg_layout_ + "set_body. \"" + name + "\" is not an object with a single "
                                    "geometry.");
    mjsBody* object = mjs_findBody(impl_->spec_, name.c_str());
    if (mjsElement* joint = mjs_firstChild(object, mjOBJ_JOINT, 0); joint && mjs_asJoint(joint)->type != mjJNT_FREE)
        throw std::invalid_argument(error_msg_layout_ + "set_body. \"" + name + "\" is moved by its joints.");
    const BODY now = object->mocap                              ? BODY::KINEMATIC
                     : mjs_firstChild(object, mjOBJ_JOINT, 0)   ? BODY::FREE
                                                                : BODY::FIXED;
    if (body == now)
        return;
    Impl::ObjectEdit edit;
    edit.new_body = true;
    edit.body = body;
    edit.mass = impl_->object_mass(geom, object);
    edit.default_mass = std::isnan(edit.mass);
    double quat[4];
    std::copy(object->quat, object->quat + 4, quat);
    if (object->alt.type != mjORIENTATION_QUAT)  // e.g., Euler angles
        mjs_resolveOrientation(quat, impl_->spec_->compiler.degree, impl_->spec_->compiler.eulerseq, &object->alt);
    edit.pose = DQ(quat[0], quat[1], quat[2], quat[3]).normalize();
    edit.pose = edit.pose + 0.5*DQ_robotics::E_*DQ(0, object->pos[0], object->pos[1], object->pos[2])*edit.pose;
    impl_->edit_object(name, edit);
    if (!impl_->attached_bodies_.count(name))  // otherwise it has the pose of attach_body()
        impl_->retyped_bodies_.insert(name);
}

/**
 * @brief Move an object or a robot to another body, which carries it from then on, with everything on it: e.g., to make a link of a
 *        robot of an object, with add_joint()
 * @param name Name of the body (for a robot, that of its root body).
 * @param pose Its new pose, in the frame of parent_body (in the world if it is empty).
 * @param parent_body The new body. It cannot be on the one that moves.
 *
 * It keeps its name, and its joints, sensors, actuators, welds, etc. Only the bodies of the world can be FREE or KINEMATIC, so it is
 * FIXED to parent_body until it has a joint. One that goes to the world is FIXED too (see set_body()).
 *
 * @code
 * scene.add_box("base", x_base, {0.05, 0.05, 0.05});
 * scene.add_capsule("link", DQ(1), 0.02, 0.1, SceneBuilder::BODY::FREE);
 * scene.attach_body("link", 1 + 0.5*E_*(0.15*k_), "base");
 * scene.add_joint("joint", "link", SceneBuilder::JOINT::HINGE, -0.1*k_, j_);
 * @endcode
 *
 * In a loaded scene (Simulator::edit_scene()), its joints keep their positions and velocities.
 *
 * @throws std::invalid_argument If there is no such body, parent_body is on it, the pose is not a unit dual quaternion, or it is a
 *         FREE or KINEMATIC body that would stay in the world
 */
void SceneBuilder::attach_body(const std::string& name, const DQ& pose, const std::string& parent_body)
{
    impl_->attach_body(name, pose, parent_body);
}

/**
 * @brief Add a joint, which lets a body move with respect to the one that carries it
 * @param name Name of the joint, e.g., for Simulator::get_joint_positions().
 * @param body The body that it moves, with everything on it. It must be FIXED: on another body (see attach_body()), or in the world,
 *        e.g., a door or a pendulum. The pose that it has is that of the position 0 of the joint.
 * @param type See JOINT.
 * @param position A point of the axis, or the center of a BALL, as a pure quaternion in the frame of body, in meters.
 * @param axis Its direction, as a pure quaternion in the frame of body. It does not need to have norm 1. A BALL does not use it.
 *
 * The body does not collide with the one that carries it, since their shapes usually overlap at the joint. Several joints on the same
 * body add their motions, in the order in which they were added.
 *
 * The mass of the links is that of the objects (see set_mass()). A joint without damping nor actuator swings freely.
 *
 * @throws std::invalid_argument If the name is in use, there is no such body, it is FREE or KINEMATIC, or the position or the axis are
 *         not pure quaternions
 */
void SceneBuilder::add_joint(const std::string& name, const std::string& body, const JOINT& type, const DQ& position, const DQ& axis)
{
    impl_->add_joint(name, body, type, position, axis);
}

/**
 * @brief Change where the axis of a joint is
 * @param name Name of the joint.
 * @param position,axis See add_joint(). The body stays where it is when the joint is at 0.
 * @throws std::invalid_argument If there is no such joint, or they are not pure quaternions
 */
void SceneBuilder::set_joint_axis(const std::string& name, const DQ& position, const DQ& axis)
{
    const std::string function_name = error_msg_layout_ + "set_joint_axis";
    Impl::set_axis(impl_->joint_of(name, function_name), position, axis, function_name);
}

/**
 * @brief Set between which positions a joint moves
 * @param name Name of the joint.
 * @param min,max In radians for a HINGE, and in meters for a SLIDE. From -infinity to infinity, it has no limits, as a new joint. The
 *        joints start at 0, so it should be between them. For a BALL, min is 0, and max is how much it turns away from its initial
 *        orientation, in radians.
 *
 * @code
 * scene.set_joint_limits("elbow", -1.5, 1.5);
 * scene.set_joint_limits("wheel", -INFINITY, INFINITY);
 * @endcode
 * @throws std::invalid_argument If there is no such joint, or min is not less than max
 */
void SceneBuilder::set_joint_limits(const std::string& name, const double& min, const double& max)
{
    const std::string function_name = error_msg_layout_ + "set_joint_limits";
    mjsJoint* joint = impl_->joint_of(name, function_name);
    constexpr double infinity = std::numeric_limits<double>::infinity();
    if (min == -infinity && max == infinity)
    {
        joint->limited = mjLIMITED_FALSE;
        joint->range[0] = joint->range[1] = 0;
        return;
    }
    if (!std::isfinite(min) || !std::isfinite(max) || !(min < max))
        throw std::invalid_argument(function_name + ". The minimum must be less than the maximum, and both finite (or both infinite).");
    if (joint->type == mjJNT_BALL && min != 0)
        throw std::invalid_argument(function_name + ". The minimum of a BALL joint must be 0.");
    // The joints of a file can be in degrees
    const mjSpec* origin = mjs_getOriginSpec(joint->element);
    const bool degrees = (origin ? origin : impl_->spec_)->compiler.degree && joint->type != mjJNT_SLIDE;
    joint->limited = mjLIMITED_TRUE;
    joint->range[0] = degrees ? min*180/mjPI : min;
    joint->range[1] = degrees ? max*180/mjPI : max;
}

/**
 * @brief Set the damping of a joint: a force against its motion, proportional to its velocity
 * @param name Name of the joint.
 * @param damping In N*m*s/rad, or N*s/m for a SLIDE. 0: none, as a new joint.
 * @throws std::invalid_argument If there is no such joint, or the damping is negative
 */
void SceneBuilder::set_joint_damping(const std::string& name, const double& damping)
{
    const std::string function_name = error_msg_layout_ + "set_joint_damping";
    mjsJoint* joint = impl_->joint_of(name, function_name);
    if (!std::isfinite(damping) || damping < 0)
        throw std::invalid_argument(function_name + ". The damping must not be negative.");
    joint->damping[0] = damping;
}

/**
 * @brief Set the dry friction of a joint: it does not move until the force is larger
 * @param name Name of the joint.
 * @param friction In N*m, or N for a SLIDE. 0: none, as a new joint.
 * @throws std::invalid_argument If there is no such joint, or the friction is negative
 */
void SceneBuilder::set_joint_friction(const std::string& name, const double& friction)
{
    const std::string function_name = error_msg_layout_ + "set_joint_friction";
    mjsJoint* joint = impl_->joint_of(name, function_name);
    if (!std::isfinite(friction) || friction < 0)
        throw std::invalid_argument(function_name + ". The friction must not be negative.");
    joint->frictionloss = friction;
}

/**
 * @brief Set the armature of a joint: the inertia of the rotor of its motor, seen from the joint (that of the rotor by the square of the
 *        reduction). It also makes the simulation of light links with strong actuators stable
 * @param name Name of the joint.
 * @param armature In kg*m^2, or kg for a SLIDE. 0: none, as a new joint.
 * @throws std::invalid_argument If there is no such joint, or the armature is negative
 */
void SceneBuilder::set_joint_armature(const std::string& name, const double& armature)
{
    const std::string function_name = error_msg_layout_ + "set_joint_armature";
    mjsJoint* joint = impl_->joint_of(name, function_name);
    if (!std::isfinite(armature) || armature < 0)
        throw std::invalid_argument(function_name + ". The armature must not be negative.");
    joint->armature = armature;
}

/**
 * @brief Add an actuator, with which the program moves a joint
 * @param name Name of the actuator. The program commands it by the name of its joint.
 * @param joint A HINGE or SLIDE joint, e.g., of add_joint(), or of a robot. It should have only one actuator, since the methods of
 *        Simulator only command the first one.
 * @param type See ACTUATOR.
 * @param gain How strong it is: in N*m/rad (N/m for a SLIDE) for POSITION, and in N*m*s/rad (N*s/m) for VELOCITY. For a MOTOR, how
 *        many times the force is that of the command.
 * @param damping Only for POSITION, in N*m*s/rad (N*s/m), so that it arrives without oscillations.
 *
 * @code
 * scene.add_actuator("shoulder_motor", "shoulder", SceneBuilder::ACTUATOR::POSITION, 200, 20);
 * ...
 * sim.set_joint_target_positions({"shoulder"}, VectorXd::Constant(1, 0.5));
 * @endcode
 *
 * @throws std::invalid_argument If the name is in use, there is no such joint, it is a BALL, the gain is not positive, or the damping
 *         is negative or of another type
 */
void SceneBuilder::add_actuator(const std::string& name, const std::string& joint, const ACTUATOR& type, const double& gain,
                                const double& damping)
{
    impl_->add_actuator(name, joint, type, gain, damping);
}

/**
 * @brief Set where some joints are at the "home" keyframe of the scene, to which Simulator::reset_simulation("home") takes them
 * @param joints Names of joints, HINGE or SLIDE, also of the robots. The others keep their own home.
 * @param positions In radians or meters, one for each joint.
 *
 * The actuators of POSITION of these joints also start with the commands that hold them there.
 * @code
 * scene.set_home_positions({"shoulder", "elbow"}, Eigen::Vector2d(0.5, -1));
 * @endcode
 * In a loaded scene, in Simulator::edit_scene(), the joints do not move now, except the new ones.
 *
 * @throws std::invalid_argument If there is no such joint, it is a BALL or a free one, a position is not finite, or there is not one for each
 *         joint
 */
void SceneBuilder::set_home_positions(const std::vector<std::string>& joints, const VectorXd& positions)
{
    impl_->set_home_positions(joints, positions);
}

/**
 * @brief Change the gains of an actuator
 * @param name Name of the actuator, of add_actuator() or of a robot.
 * @param gain,damping See add_actuator().
 *
 * @code
 * scene.set_actuator_gains("shoulder_motor", 400, 40);
 * @endcode
 *
 * @throws std::invalid_argument If there is no such actuator, it is not of one of the types of ACTUATOR, the gain is not positive, or
 *         the damping is negative or of another type than POSITION
 */
void SceneBuilder::set_actuator_gains(const std::string& name, const double& gain, const double& damping)
{
    const std::string function_name = error_msg_layout_ + "set_actuator_gains";
    mjsElement* element = name.empty() ? nullptr : mjs_findElement(impl_->spec_, mjOBJ_ACTUATOR, name.c_str());
    if (!element)
        throw std::invalid_argument(function_name + ". There is no actuator \"" + name + "\" in the scene.");
    mjsActuator* actuator = mjs_asActuator(element);
    const auto type = actuator_type(actuator->gaintype, actuator->biastype, actuator->dyntype, actuator->gainprm, actuator->biasprm);
    if (!type)
        throw std::invalid_argument(function_name + ". The actuator \"" + name + "\" is not a MOTOR, a POSITION or a VELOCITY.");
    Impl::check_gains(*type, gain, damping, function_name);
    if (*type == ACTUATOR::MOTOR)
    {
        actuator->gear[0] = gain/actuator->gainprm[0];
        return;
    }
    actuator->gainprm[0] = gain;
    actuator->biasprm[1] = *type == ACTUATOR::POSITION ? -gain : 0;
    actuator->biasprm[2] = *type == ACTUATOR::POSITION ? -damping : -gain;
}

/**
 * @brief Add a weld: a joint without motion between two bodies, that the program turns on and off, e.g., to
 *        simulate a gripper or a suction cup without depending on the friction
 * @param name Name of the weld.
 * @param body,other_body The bodies (of the scene or of a robot, with the prefixed name), e.g., the last
 *        link of an arm and a FREE object. One of them can be "world", to hold a body where it is.
 *
 * It starts disabled, and it is disabled again when the simulation is reset. While it is enabled with
 * Simulator::set_weld_enabled(), the bodies keep the relative pose that they had when it was
 * enabled, also at a distance.
 *
 * @code
 * scene.add_weld("grasp", "arm_link6", "crate");
 * ...
 * sim.set_weld_enabled("grasp", true);   // the arm holds the crate
 * sim.set_weld_enabled("grasp", false);  // and releases it
 * @endcode
 *
 * @throws std::invalid_argument If the name is in use, there is no body with one of the names, or both are
 *         the same
 */
void SceneBuilder::add_weld(const std::string& name, const std::string& body, const std::string& other_body)
{
    const std::string function_name = error_msg_layout_ + "add_weld";
    impl_->check_name_is_free(mjOBJ_EQUALITY, name);
    if (body.empty() || other_body.empty())
        throw std::invalid_argument(function_name + ". The name of a body is empty.");
    if (impl_->body_or_world(body, function_name) == impl_->body_or_world(other_body, function_name))
        throw std::invalid_argument(function_name + ". The body \"" + body + "\" cannot be welded to itself.");
    mjsEquality* weld = mjs_addEquality(impl_->spec_, nullptr);
    mjs_setName(weld->element, name.c_str());
    weld->type = mjEQ_WELD;
    weld->objtype = mjOBJ_BODY;
    mjs_setString(weld->name1, body.c_str());
    mjs_setString(weld->name2, other_body.c_str());
    // The anchor, at the origin of the second body (by default, MuJoCo puts it 1 m away along y, which makes
    // the weld much softer), no relative pose, and the scale of the torque
    std::fill(weld->data, weld->data + mjNEQDATA, 0.0);
    weld->data[10] = 1;
    // Stiffer than by default (0.02 s): the bodies move apart 4 times less when the robot accelerates. MuJoCo
    // uses at least two timesteps.
    weld->solref[0] = 0.005;
    weld->active = 0;
}

/**
 * @brief Add a shape to an object or to a link of a robot, which then has several geometries that move together
 * @param body Name of the body, with the prefix if it is of a robot.
 * @param shape,size Its shape and its size (see SITE_SHAPE).
 * @param pose Its pose, in the frame of the body.
 * @param rgba Its color (red, green, blue and opacity).
 * @param mass Its mass, in kg, which is added to that of the body. 0: it does not change the body.
 * @return The number of the geometry, for set_geometry_shape(), set_geometry_pose(), remove_geometry() and set_color(): the
 *         first one of a body is 0. It is named after the body and the shape, e.g., "link_capsule", for set_material() and
 *         set_texture().
 *
 * It collides, as the objects of add_box(). If the file of a robot gives the inertia of the link, and it is not that of its shapes,
 * MuJoCo does not use the mass of the geometries: see set_mass().
 *
 * For a mesh, or a shape that has to be moved with its own name, add another object to the body instead, with the parent_body of
 * add_mesh(), etc.: without a joint, it is also fixed to it.
 * @code
 * scene.add_box("link", 1 + 0.5*E_*(0.5*k_), {0.02, 0.02, 0.2}, SceneBuilder::BODY::FREE);
 * scene.add_geometry("link", SceneBuilder::SITE_SHAPE::SPHERE, {0.05, 0, 0}, 1 + 0.5*E_*(0.2*k_), {0.9, 0.3, 0.2, 1}, 0.3);
 * @endcode
 * @throws std::invalid_argument If there is no such body, or a value is not valid
 */
int SceneBuilder::add_geometry(const std::string& body, const SITE_SHAPE& shape, const Vector3d& size, const DQ& pose,
                               const Vector4d& rgba, const double& mass)
{
    const std::string function_name = error_msg_layout_ + "add_geometry";
    mjsBody* b = body.empty() || body == "world" ? nullptr : mjs_findBody(impl_->spec_, body.c_str());
    if (!b)
        throw std::invalid_argument(function_name + ". There is no body \"" + body + "\" in the scene.");
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    if (!(rgba.array() >= 0 && rgba.array() <= 1).all())
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    if (!std::isfinite(mass) || mass < 0)
        throw std::invalid_argument(function_name + ". The mass must be non-negative.");
    Impl::check_size(shape, size, function_name);

    static const std::map<SITE_SHAPE, std::string> names = {{SITE_SHAPE::SPHERE, "sphere"}, {SITE_SHAPE::CAPSULE, "capsule"},
        {SITE_SHAPE::CYLINDER, "cylinder"}, {SITE_SHAPE::ELLIPSOID, "ellipsoid"}, {SITE_SHAPE::BOX, "box"}};
    const std::string base = body + "_" + names.at(shape);
    std::string name = base;
    for (int k = 2; mjs_findElement(impl_->spec_, mjOBJ_GEOM, name.c_str()) || mjs_findBody(impl_->spec_, name.c_str()); k++)
        name = base + "_" + std::to_string(k);

    const bool automatic = mass > 0 && impl_->has_inertia_of_geoms(b);
    // With the default class of the scene, as add_primitive()
    mjsGeom* geom = mjs_addGeom(b, mjs_getSpecDefault(impl_->spec_));
    mjs_setName(geom->element, name.c_str());
    geom->type = Impl::to_mujoco(shape);
    std::copy(size.data(), size.data() + 3, geom->size);
    Impl::set_geom_pose(geom, pose, function_name);
    const Eigen::Vector4f color = rgba.cast<float>();
    std::copy(color.data(), color.data() + 4, geom->rgba);
    geom->mass = mass;
    if (automatic)
        Impl::set_automatic_inertia(b);
    return static_cast<int>(impl_->geoms_of(body, function_name).size()) - 1;
}

/**
 * @brief Change the shape and the size of one of the geometries of a body
 * @param body Name of the body.
 * @param geometry The number of the geometry: 0, 1, ...
 * @param shape,size See SITE_SHAPE.
 *
 * It keeps its mass, its pose, its color, etc.
 * @throws std::invalid_argument If there is no such geometry, it is a mesh, a plane or a terrain, or the size is not positive
 */
void SceneBuilder::set_geometry_shape(const std::string& body, const int& geometry, const SITE_SHAPE& shape, const Vector3d& size)
{
    const std::string function_name = error_msg_layout_ + "set_geometry_shape";
    mjsGeom* geom = impl_->geometry_of(body, geometry, function_name);
    const mjtGeom shapes[] = {mjGEOM_SPHERE, mjGEOM_CAPSULE, mjGEOM_CYLINDER, mjGEOM_ELLIPSOID, mjGEOM_BOX};
    if (std::find(std::begin(shapes), std::end(shapes), geom->type) == std::end(shapes) || !geom->meshname->empty())
        throw std::invalid_argument(function_name + ". The geometry " + std::to_string(geometry) + " of \"" + body
                                    + "\" is not one of the shapes of SITE_SHAPE.");
    Impl::check_size(shape, size, function_name);
    mjsBody* b = mjs_getParent(geom->element);
    const bool automatic = b != impl_->world() && impl_->has_inertia_of_geoms(b);
    Impl::replace_ends(geom);
    geom->type = Impl::to_mujoco(shape);
    std::copy(size.data(), size.data() + 3, geom->size);
    if (automatic)
        Impl::set_automatic_inertia(b);
}

/**
 * @brief Move one of the geometries of a body, without the rest of it
 * @param body Name of the body.
 * @param geometry The number of the geometry: 0, 1, ...
 * @param pose Its new pose, in the frame of the body. That of a mesh is the pose of the origin of its file.
 * @throws std::invalid_argument If there is no such geometry, or it is a shape that MuJoCo fits to a mesh
 */
void SceneBuilder::set_geometry_pose(const std::string& body, const int& geometry, const DQ& pose)
{
    const std::string function_name = error_msg_layout_ + "set_geometry_pose";
    mjsGeom* geom = impl_->geometry_of(body, geometry, function_name);
    if (!is_unit(pose))
        throw std::invalid_argument(function_name + ". The pose must be a unit dual quaternion!");
    if (!geom->meshname->empty() && geom->type != mjGEOM_MESH)
        throw std::invalid_argument(function_name + ". The geometry " + std::to_string(geometry) + " of \"" + body
                                    + "\" has the pose of a mesh.");
    mjsBody* b = mjs_getParent(geom->element);
    const bool automatic = b != impl_->world() && impl_->has_inertia_of_geoms(b);
    Impl::replace_ends(geom);
    Impl::set_geom_pose(geom, pose, function_name);
    if (automatic)
        Impl::set_automatic_inertia(b);
}

/**
 * @brief Remove one of the geometries of a body
 * @param body Name of the body.
 * @param geometry The number of the geometry: 0, 1, ... Those after it get the number before theirs.
 *
 * Its mass goes with it, as in add_geometry(). A body that moves needs a mass: the last geometry of a link cannot be removed.
 * @throws std::invalid_argument If there is no such geometry, or a tendon uses it
 */
void SceneBuilder::remove_geometry(const std::string& body, const int& geometry)
{
    impl_->remove_geometry(body, geometry, error_msg_layout_ + "remove_geometry");
}

/**
 * @brief Close a kinematic chain: the points of two sites, on different bodies, are always together
 * @param name Name of the connection.
 * @param site,other_site The sites (see add_site()). Only their positions matter.
 *
 * The bodies of a scene are a tree: each one is on another one, and its joints move it. In a closed chain, e.g., a four-bar linkage
 * or a delta robot, a link is joined to two others: one of them carries it, with a joint, and a connection joins it to the other
 * one. The links can turn about the point, as with a ball joint, so the other joints decide how they move.
 *
 * It is a constraint of MuJoCo (connect), slightly soft: with large forces, the points move apart a little. If they are apart when the
 * simulation starts, it brings them together, so place them at the same point. The two bodies do not collide with each other.
 * remove() removes it, and so does removing one of its sites.
 *
 * @code
 * scene.add_site("coupler_end", 1 + 0.5*E_*(0.3*i_), 0.01, {1, 0, 0, 1}, "coupler");
 * scene.add_site("rocker_end", 1 + 0.5*E_*(0.2*k_), 0.01, {1, 0, 0, 1}, "rocker");
 * scene.add_connection("loop", "coupler_end", "rocker_end");
 * @endcode
 *
 * @throws std::invalid_argument If the name is in use, there is no site with one of the names, or both are on the same body
 */
void SceneBuilder::add_connection(const std::string& name, const std::string& site, const std::string& other_site)
{
    const std::string function_name = error_msg_layout_ + "add_connection";
    impl_->check_name_is_free(mjOBJ_EQUALITY, name);
    std::vector<std::string> bodies;
    for (const std::string& s : {site, other_site})
    {
        mjsElement* element = s.empty() ? nullptr : mjs_findElement(impl_->spec_, mjOBJ_SITE, s.c_str());
        if (!element)
            throw std::invalid_argument(function_name + ". There is no site \"" + s + "\" in the scene.");
        bodies.push_back(*mjs_getName(mjs_getParent(element)->element));
    }
    if (mjs_getParent(mjs_findElement(impl_->spec_, mjOBJ_SITE, site.c_str()))
        == mjs_getParent(mjs_findElement(impl_->spec_, mjOBJ_SITE, other_site.c_str())))
        throw std::invalid_argument(function_name + ". The sites \"" + site + "\" and \"" + other_site + "\" are on the same body.");
    mjsEquality* connection = mjs_addEquality(impl_->spec_, nullptr);
    mjs_setName(connection->element, name.c_str());
    connection->type = mjEQ_CONNECT;
    connection->objtype = mjOBJ_SITE;
    mjs_setString(connection->name1, site.c_str());
    mjs_setString(connection->name2, other_site.c_str());
    std::fill(connection->data, connection->data + mjNEQDATA, 0.0);
    connection->solref[0] = 0.005;  // as add_weld()
    connection->active = 1;
    const std::string exclude_name = Impl::connection_exclude_ + name;
    if (bodies[0].empty() || bodies[1].empty() || mjs_findElement(impl_->spec_, mjOBJ_EXCLUDE, exclude_name.c_str()))
        return;
    mjsExclude* exclude = mjs_addExclude(impl_->spec_);
    mjs_setName(exclude->element, exclude_name.c_str());
    mjs_setString(exclude->bodyname1, bodies[0].c_str());
    mjs_setString(exclude->bodyname2, bodies[1].c_str());
}

/**
 * @brief Set whether the geometries of a body collide
 * @param bodyname The body (an object, or a body of the scene or of a robot). Its children are not
 *        changed.
 * @param flag False: its geometries do not collide with anything (they are only seen), e.g., a
 *        KINEMATIC handle dragged in the GUI that must not push the robots. True: they collide again.
 * @throws std::invalid_argument If there is no body with that name
 */
void SceneBuilder::set_collisions(const std::string& bodyname, const bool& flag)
{
    if (bodyname.empty())
        throw std::invalid_argument(error_msg_layout_ + "set_collisions. The name of the body is empty.");
    mjsBody* body = impl_->body_or_world(bodyname, error_msg_layout_ + "set_collisions");
    for (mjsElement* element = mjs_firstChild(body, mjOBJ_GEOM, 0); element;
         element = mjs_nextChild(body, element, 0))
    {
        mjsGeom* geom = mjs_asGeom(element);
        geom->contype = flag ? 1 : 0;
        geom->conaffinity = flag ? 1 : 0;
    }
}

/**
 * @brief Set the friction of a body
 * @param bodyname The body (an object, or a body of the scene or of a robot), or the floor. Its children are
 *        not changed.
 * @param friction The sliding friction coefficient, at least 0: about 0.05 for ice, 1 for rubber. Without
 *        this method, it is that of the model of a robot, and 1 for everything else.
 *
 * It is the friction of its contacts with anything else, whatever the friction of the other body (by
 * default, MuJoCo uses the greatest of both, so a slippery object would not slide on a normal floor). If
 * both have it set with this method, it is the greatest. It works as a contact priority of 10 in MuJoCo.
 *
 * @throws std::invalid_argument If there is no body with that name, it has no geometries, or the friction
 *         is negative
 */
void SceneBuilder::set_friction(const std::string& bodyname, const double& friction)
{
    const std::string function_name = error_msg_layout_ + "set_friction";
    if (!std::isfinite(friction) || friction < 0)
        throw std::invalid_argument(function_name + ". The friction must be non-negative.");

    for (mjsGeom* geom : impl_->geoms_of(bodyname, function_name))
    {
        geom->friction[0] = friction;
        geom->condim = std::max(geom->condim, 3);  // 1 is without friction
        // Greater than that of the feet of some robots (1), and lower than that of the casters of
        // GenericDifferentialRobot (100), which never have friction
        geom->priority = 10;
    }
}

/**
 * @brief Change the color of a body: an object, or a body of the scene or of a robot
 * @param name The body, or a geometry, e.g., the floor. The children of the body are not changed.
 * @param rgba Red, green, blue and opacity, between 0 and 1. It replaces the color of the material, but not its texture,
 *        whose colors are multiplied by this one.
 * @param geometry Only this geometry of the body, by its number, in the order of the file: 0 is the first one. All of
 *        them by default (-1). The geometries of most robots have no name, and a body can have some of each color.
 *
 * Example usage:
 * @code
 * scene.set_color("crate", {0, 0.5, 1, 1});
 * scene.set_color("ur5e_forearm_link", {1, 0.5, 0, 1}, 0);  // only its first geometry
 * @endcode
 *
 * For the color of a site, see Simulator::set_site_properties().
 *
 * @throws std::invalid_argument If there is nothing with that name, the body does not have that geometry, or the color is
 *         not valid
 */
void SceneBuilder::set_color(const std::string& name, const Vector4d& rgba, const int& geometry)
{
    const std::string function_name = error_msg_layout_ + "set_color";
    if (!(rgba.array() >= 0 && rgba.array() <= 1).all())
        throw std::invalid_argument(function_name + ". The color must be between 0 and 1.");
    const std::vector<mjsGeom*> geoms = impl_->geoms_of(name, function_name);
    if (geometry < -1 || geometry >= static_cast<int>(geoms.size()))
        throw std::invalid_argument(function_name + ". \"" + name + "\" has no geometry " + std::to_string(geometry)
                                    + ": it has " + std::to_string(geoms.size()) + ".");
    const Eigen::Vector4f color = rgba.cast<float>();
    for (std::size_t i = 0; i < geoms.size(); i++)
        if (geometry < 0 || static_cast<int>(i) == geometry)
            Impl::set_rgba({geoms[i]->material, geoms[i]->rgba}, color.data());
}

/**
 * @brief Set what a body or a site looks made of, in the images rendered with Filament (see
 *        Simulator::set_image_renderer())
 * @param name The body (an object, or a body of the scene or of a robot), a geometry, e.g., the floor, or a site. The
 *        children of the body are not changed.
 * @param metallic 1 for a metal (its color is that of its reflections), and 0 for anything else, e.g., plastic or rubber.
 * @param roughness From 0 (polished: it reflects as a mirror) to 1 (matte). About 0.3 for machined aluminium or glossy
 *        plastic, and 0.8 for rubber or fabric.
 * @param type Its type, only needed for a site with the name of a body or of a geometry (ELEMENT::SITE). BODY is also for
 *        the geometries.
 *
 * It keeps its color and its textures. The classic renderer does not show it: see also VIEW_MODE::REALISTIC, for the window.
 *
 * Example usage:
 * @code
 * scene.add_sphere("ball", 1 + 0.5*E_*(0.1*k_), 0.1, SceneBuilder::BODY::FREE, Vector4d(0.9, 0.7, 0.3, 1));
 * scene.set_material("ball", 1.0, 0.2);  // gold
 * @endcode
 *
 * @throws std::invalid_argument If there is nothing with that name, the body has no geometries, or a value is not between
 *         0 and 1
 */
void SceneBuilder::set_material(const std::string& name, const double& metallic, const double& roughness,
                                const ELEMENT& type)
{
    const std::string function_name = error_msg_layout_ + "set_material";
    if (!(metallic >= 0 && metallic <= 1 && roughness >= 0 && roughness <= 1))
        throw std::invalid_argument(function_name + ". The values must be between 0 and 1.");
    std::ostringstream values;
    values.imbue(std::locale::classic());
    values << values_suffix << metallic << " roughness=" << roughness;
    for (const Impl::Look& look : impl_->looks_of(name, type, function_name))
    {
        MaterialName material_name(*look.material);
        material_name.values = values.str();
        impl_->change_material(look, material_name.str(), [&](mjsMaterial* material) {
            material->metallic = static_cast<float>(metallic);
            material->roughness = static_cast<float>(roughness);
        });
    }
}

/**
 * @brief Set what a body or a site looks made of, in the images rendered with Filament, with one of the materials of MATERIAL
 * @param name The body, a geometry, e.g., the floor, or a site
 * @param material The material. It keeps the color, except with GOLD, which also gives its color to the body. CRYSTAL also
 *        makes it transparent, if it is opaque (its color has then an opacity of 0.25, which set_color() can change), and the
 *        other ones make it opaque again. The transparency is also seen with the classic renderer.
 * @param type Its type, only needed for a site with the name of a body or of a geometry (ELEMENT::SITE)
 *
 * Example usage:
 * @code
 * scene.set_material("ball", SceneBuilder::MATERIAL::POLISHED_METAL);
 * @endcode
 *
 * @throws std::invalid_argument If there is nothing with that name, or the body has no geometries
 */
void SceneBuilder::set_material(const std::string& name, const MATERIAL& material, const ELEMENT& type)
{
    const std::string function_name = error_msg_layout_ + "set_material";
    const MaterialValues values = material_values(material);
    const MaterialValues crystal = material_values(MATERIAL::CRYSTAL);
    std::vector<std::array<float, 4>> colors;
    for (const Impl::Look& look : impl_->looks_of(name, type, function_name))
    {
        std::array<float, 4> color = impl_->drawn_color(look);
        const mjsMaterial* old = impl_->find_material(*look.material);
        const bool was_crystal = old && old->metallic == static_cast<float>(crystal.metallic)
                                 && old->roughness == static_cast<float>(crystal.roughness)
                                 && color[3] == static_cast<float>(crystal.opacity);
        if (color[3] == 1.0f || was_crystal)
            color[3] = static_cast<float>(values.opacity);
        if (values.color)
            std::copy(values.color->begin(), values.color->end(), color.begin());
        colors.push_back(color);
    }
    set_material(name, values.metallic, values.roughness, type);
    const std::vector<Impl::Look> looks = impl_->looks_of(name, type, function_name);
    for (std::size_t i = 0; i < looks.size(); i++)
        if (colors[i] != impl_->drawn_color(looks[i]))
            Impl::set_rgba(looks[i], colors[i].data());
}

/**
 * @brief Put an image on a body or a site, e.g., of wood, of concrete or a label
 * @param name The body (an object, or a body of the scene or of a robot), a geometry, e.g., the floor, or a site. The
 *        children of the body are not changed.
 * @param file The image, a PNG file. It is read now and stored in the scene. If it is empty, the image that it has is removed.
 * @param repeat How many times the image is repeated along each side: more, to see it smaller. On a floor without limits,
 *        each image measures 2/repeat meters.
 * @param type Its type, only needed for a site with the name of a body or of a geometry (ELEMENT::SITE). BODY is also for
 *        the geometries.
 *
 * Both renderers show it. The image is multiplied by the color: a body without an image becomes white, to see it as it is
 * in the file, and set_color() can tint it afterwards. Each face of a box has the whole image, and the round shapes have it
 * around them. A mesh with texture coordinates (an OBJ file can have them) uses them, and on other meshes it is seen from
 * above, so it is stretched on their sides. The maps of set_normal_map() and set_roughness_map() stay, repeated as the image.
 *
 * Example usage:
 * @code
 * scene.set_texture("table", "wood.png", {2, 1});
 * scene.set_texture("floor", "concrete.png");
 * scene.set_material("floor", 0, 0.7);
 * @endcode
 *
 * @throws std::invalid_argument If there is nothing with that name, the body has no geometries, the file is not a PNG, or
 *         repeat is not positive
 * @throws std::runtime_error If the file cannot be read or is not valid
 */
void SceneBuilder::set_texture(const std::string& name, const std::string& file, const Vector2d& repeat,
                               const ELEMENT& type)
{
    const std::string function_name = error_msg_layout_ + "set_texture";
    if (!repeat.allFinite() || !(repeat.array() > 0).all())
        throw std::invalid_argument(function_name + ". The values of repeat must be positive.");
    const std::vector<Impl::Look> looks = impl_->looks_of(name, type, function_name);
    const std::string texture = file.empty() ? "" : impl_->add_texture_asset(file, function_name);
    for (const Impl::Look& look : looks)
    {
        const mjsMaterial* old = impl_->find_material(*look.material);
        const bool had_image = has_image(old);
        if (!had_image && file.empty())
            continue;
        const float opacity = impl_->drawn_color(look)[3];
        MaterialName material_name(*look.material);
        const bool keep_repeat = file.empty() && !(material_name.normal + material_name.roughness).empty() && has_maps(old);
        material_name.texture = texture_suffix + (file.empty() ? "none" : texture.substr(image_prefix.size()));
        if (!keep_repeat)
            material_name.repeat = file.empty() ? "" : repeat_text(repeat);
        impl_->change_material(look, material_name.str(), [&](mjsMaterial* material) {
            // Also without the other maps of the material, which are those of the previous image, except those of set_map()
            for (std::size_t role = 0; role < material->textures->size(); role++)
                if (!(role == mjTEXROLE_NORMAL && !material_name.normal.empty())
                    && !(role == mjTEXROLE_ROUGHNESS && !material_name.roughness.empty()))
                    (*material->textures)[role].clear();
            mjs_setInStringVec(material->textures, mjTEXROLE_RGB, texture.c_str());
            material->texuniform = 0;
            const Eigen::Vector2f values = repeat.cast<float>();
            if (!keep_repeat)
                std::copy(values.data(), values.data() + 2, material->texrepeat);
        });
        const float white[4] = {1, 1, 1, opacity};
        if (!had_image)
            Impl::set_rgba(look, white);
    }
}

/**
 * @brief Set how many times the image of a body or a site is repeated, e.g., that of set_texture() or the squares of the floor,
 *        and its maps (set_normal_map() and set_roughness_map())
 * @param name The body, a geometry, e.g., the floor, or a site
 * @param repeat The times along each side
 * @param type Its type, only needed for a site with the name of a body or of a geometry (ELEMENT::SITE)
 *
 * Example usage:
 * @code
 * scene.set_texture_repeat("floor", {2, 2});
 * @endcode
 *
 * @throws std::invalid_argument If there is nothing with that name, it has no image, or repeat is not positive
 */
void SceneBuilder::set_texture_repeat(const std::string& name, const Vector2d& repeat, const ELEMENT& type)
{
    const std::string function_name = error_msg_layout_ + "set_texture_repeat";
    if (!repeat.allFinite() || !(repeat.array() > 0).all())
        throw std::invalid_argument(function_name + ". The values of repeat must be positive.");
    bool any_image = false;
    for (const Impl::Look& look : impl_->looks_of(name, type, function_name))
    {
        const mjsMaterial* old = impl_->find_material(*look.material);
        if (!has_image(old) && !has_maps(old))
            continue;
        any_image = true;
        MaterialName material_name(*look.material);
        material_name.repeat = repeat_text(repeat);
        impl_->change_material(look, material_name.str(), [&](mjsMaterial* material) {
            const Eigen::Vector2f values = repeat.cast<float>();
            std::copy(values.data(), values.data() + 2, material->texrepeat);
        });
    }
    if (!any_image)
        throw std::invalid_argument(function_name + ". \"" + name + "\" has no image.");
}

/// @cond IMPLEMENTATION
void SceneBuilder::Impl::set_map(const std::string& name, const std::string& file, const mjtTextureRole& role,
                                 const ELEMENT& type, const std::string& function_name)
{
    const std::vector<Look> looks = looks_of(name, type, function_name);
    const std::string texture = file.empty() ? "" : add_texture_asset(file, function_name);
    const bool is_normal = role == mjTEXROLE_NORMAL;
    for (const Look& look : looks)
    {
        const mjsMaterial* old = find_material(*look.material);
        const bool had_map = old && static_cast<std::size_t>(role) < old->textures->size()
                             && !(*old->textures)[role].empty();
        if (!had_map && file.empty())
            continue;
        // Filament only uses the maps with both values. Without a map, the material is as before, if it had none
        float metallic = old && old->metallic >= 0 ? old->metallic : 0.0f;
        float roughness = old && old->roughness >= 0 ? old->roughness : 0.5f;
        MaterialName material_name(*look.material);
        (is_normal ? material_name.normal : material_name.roughness) =
            (is_normal ? normal_suffix : roughness_suffix) + (file.empty() ? "none" : texture.substr(image_prefix.size()));
        if (!is_normal && !had_map)
        {
            roughness = 1;  // it multiplies the map
            std::ostringstream values;
            values.imbue(std::locale::classic());
            values << values_suffix << metallic << " roughness=" << roughness;
            material_name.values = values.str();
        }
        const mjsMaterial* original = find_material(material_name.original);
        const float original_metallic = original ? original->metallic : -1.0f;
        const float original_roughness = original ? original->roughness : -1.0f;
        change_material(look, material_name.str(), [&](mjsMaterial* material) {
            mjs_setInStringVec(material->textures, role, texture.c_str());
            if (!is_normal)
                mjs_setInStringVec(material->textures, mjTEXROLE_ORM, "");  // it would be used instead
            const bool restore = file.empty() && material_name.values.empty() && !has_maps(material);
            material->metallic = restore ? original_metallic : metallic;
            material->roughness = restore ? original_roughness : roughness;
        });
    }
}
/// @endcond

/**
 * @brief Give relief to a body or a site, in the images rendered with Filament, e.g., the joints between the bricks of a wall
 * @param name The body (an object, or a body of the scene or of a robot), a geometry, e.g., the floor, or a site. The
 *        children of the body are not changed.
 * @param file A normal map, a PNG file: a bluish image with the direction of the surface in each point. It is read now and
 *        stored in the scene. If it is empty, the one that it has is removed. Of the two kinds of maps, it must be that of OpenGL
 *        (its name usually has "gl", and not "dx"): with the other one, what goes in seems to go out.
 * @param type Its type, only needed for a site with the name of a body or of a geometry (ELEMENT::SITE). BODY is also for
 *        the geometries.
 *
 * It only changes the light: the shape and the collisions are the same. It is placed and repeated as the image of set_texture(),
 * which is not needed: see also set_texture_repeat(). The classic renderer does not show it. A box or a plane with relief does
 * not work as a mirror.
 *
 * Example usage:
 * @code
 * scene.set_texture("wall", "bricks_diff.png", {4, 2});
 * scene.set_normal_map("wall", "bricks_nor_gl.png");
 * scene.set_roughness_map("wall", "bricks_rough.png");
 * @endcode
 *
 * @throws std::invalid_argument If there is nothing with that name, the body has no geometries, or the file is not a PNG
 * @throws std::runtime_error If the file cannot be read or is not valid
 */
void SceneBuilder::set_normal_map(const std::string& name, const std::string& file, const ELEMENT& type)
{
    impl_->set_map(name, file, mjTEXROLE_NORMAL, type, error_msg_layout_ + "set_normal_map");
}

/**
 * @brief Set how rough a body or a site is in each point, in the images rendered with Filament, e.g., a floor with wet areas
 * @param name The body (an object, or a body of the scene or of a robot), a geometry, e.g., the floor, or a site. The
 *        children of the body are not changed.
 * @param file A roughness map, a PNG file in gray: from black (polished) to white (matte). It is read now and stored in the
 *        scene. If it is empty, the one that it has is removed.
 * @param type Its type, only needed for a site with the name of a body or of a geometry (ELEMENT::SITE). BODY is also for
 *        the geometries.
 *
 * The roughness of set_material() multiplies the map: it becomes 1, to use the map as it is in the file, and it can be changed
 * afterwards. The map is placed and repeated as that of set_normal_map(). The classic renderer does not show it.
 *
 * @throws std::invalid_argument If there is nothing with that name, the body has no geometries, or the file is not a PNG
 * @throws std::runtime_error If the file cannot be read or is not valid
 */
void SceneBuilder::set_roughness_map(const std::string& name, const std::string& file, const ELEMENT& type)
{
    impl_->set_map(name, file, mjTEXROLE_ROUGHNESS, type, error_msg_layout_ + "set_roughness_map");
}

/**
 * @brief Build the scene
 * @return The scene as a Model, to load with Simulator::load_model(). Its xml is
 *         the MJCF of the scene, and its assets are the files of the robots and of add_mesh(),
 *         under robot_assets/. To save the scene, write the xml and each asset at its path,
 *         relative to the xml file.
 * @throws std::runtime_error If the scene is invalid (with MuJoCo's message)
 *
 * The builder is not changed: it can be changed and built again.
 */
Model SceneBuilder::build() const
{
    Model model;
    model.name = "scene.xml";
    model.xml = impl_->to_xml();
    model.assets = impl_->assets_;
    return model;
}

}

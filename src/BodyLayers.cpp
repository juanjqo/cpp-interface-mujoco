/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "BodyLayers.h"
#include "Layers.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace mujoco_stage
{

//--------------------------------------------------------------------------------------------------
// The file
//--------------------------------------------------------------------------------------------------

namespace
{
const std::string LAYER_TEXT = "mujoco_stage_layer:";
const std::string HIDDEN_TEXT = "mujoco_stage_hidden_layers";
}  // namespace

const char* layer_type_name(const mjtObj& type)
{
    return type == mjOBJ_CAMERA ? "camera" : type == mjOBJ_LIGHT ? "light" : type == mjOBJ_SITE ? "sensor" : "body";
}

SceneTexts write_layers(const SavedLayers& layers)
{
    std::map<std::string, std::vector<std::string>> members;
    for (const mjtObj& type : LAYER_TYPES)
        for (const auto& [element, layer] : layers.given.of(type))
            members[layer].push_back(layer_type_name(type) + (":" + element));
    SceneTexts texts;
    for (const auto& [layer, names] : members)
        texts[LAYER_TEXT + layer] = join_items(names);
    if (!layers.hidden.empty())
        texts[HIDDEN_TEXT] = join_items(layers.hidden);
    return texts;
}

SavedLayers read_layers(const SceneTexts& texts)
{
    SavedLayers layers;
    for (const auto& [name, data] : texts)
    {
        if (name == HIDDEN_TEXT)
        {
            layers.hidden = split_items(data);
            continue;
        }
        if (name.rfind(LAYER_TEXT, 0) != 0)
            continue;  // of something else
        const std::string layer = name.substr(LAYER_TEXT.size());
        for (const std::string& member : split_items(data))
        {
            bool valid = false;
            for (const mjtObj& type : LAYER_TYPES)
                if (const std::string start = layer_type_name(type) + std::string(":");
                    !layer.empty() && member.rfind(start, 0) == 0 && member.size() > start.size())
                    valid = layers.given.of(type).emplace(member.substr(start.size()), layer).second;
            if (!valid)
                layers.ignored.push_back("\"" + member + "\", in the layer \"" + layer + "\"");
        }
    }
    return layers;
}

//--------------------------------------------------------------------------------------------------
// The layers of the bodies, the cameras, the lights and the sensors
//--------------------------------------------------------------------------------------------------

BodyLayers::Given BodyLayers::given() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return layers_;
}

BodyLayers::Given BodyLayers::needed(const mjModel* m) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::vector<std::string> all = _of_all(m);
    Given layers;
    for (int b = 1; b < m->nbody; b++)
        if (const char* name = mj_id2name(m, mjOBJ_BODY, b); name && all[b] != all[m->body_parentid[b]])
            layers.bodies[name] = all[b];
    for (const mjtObj& type : CARRIED_TYPES)
        for (const auto& [name, layer] : layers_.of(type))
            if (const int id = find_in_layers(m, type, name);
                id >= 0 && layer != (type == mjOBJ_SITE ? std::string(Layers::SENSORS) : all[body_of_carried(m, type, id)]))
                layers.of(type)[name] = layer;
    return layers;
}

void BodyLayers::assign(const Given& layers)
{
    std::lock_guard<std::mutex> lock(mutex_);
    layers_ = layers;
}

std::vector<std::string> BodyLayers::_of_all(const mjModel* m) const
{
    // MuJoCo numbers the bodies in tree order: a parent before its children
    std::vector<std::string> all(m->nbody, Layers::DEFAULT);
    if (layers_.bodies.empty())
        return all;
    for (int b = 1; b < m->nbody; b++)
    {
        const char* name = mj_id2name(m, mjOBJ_BODY, b);
        const auto it = name ? layers_.bodies.find(name) : layers_.bodies.end();
        all[b] = it != layers_.bodies.end() ? it->second : all[m->body_parentid[b]];
    }
    return all;
}

std::vector<std::string> BodyLayers::of_all(const mjModel* m) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return _of_all(m);
}

std::string BodyLayers::of(const mjModel* m, const int& body) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (int b = body; b > 0; b = m->body_parentid[b])
        if (const char* name = mj_id2name(m, mjOBJ_BODY, b))
            if (const auto it = layers_.bodies.find(name); it != layers_.bodies.end())
                return it->second;
    return Layers::DEFAULT;
}

void BodyLayers::set(const mjModel* m, const int& body, const std::string& layer)
{
    const char* name = mj_id2name(m, mjOBJ_BODY, body);
    if (!name)
        return;
    const std::string of_parent = of(m, m->body_parentid[body]);
    std::lock_guard<std::mutex> lock(mutex_);
    if (layer == of_parent)
        layers_.bodies.erase(name);
    else
        layers_.bodies[name] = layer;
}

std::string BodyLayers::_of_carrier(const mjModel* m, const mjtObj& type, const int& id) const
{
    return type == mjOBJ_SITE ? std::string(Layers::SENSORS) : of(m, body_of_carried(m, type, id));
}

std::string BodyLayers::of_carried(const mjModel* m, const mjtObj& type, const int& id) const
{
    if (const char* name = mj_id2name(m, type, id))
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto& layers = layers_.of(type);
        if (const auto it = layers.find(name); it != layers.end())
            return it->second;
    }
    return _of_carrier(m, type, id);
}

void BodyLayers::set_carried(const mjModel* m, const mjtObj& type, const int& id, const std::string& layer)
{
    const char* name = mj_id2name(m, type, id);
    if (!name)
        return;
    const std::string of_carrier = _of_carrier(m, type, id);
    std::lock_guard<std::mutex> lock(mutex_);
    if (layer == of_carrier)
        layers_.of(type).erase(name);
    else
        layers_.of(type)[name] = layer;
}

void BodyLayers::empty_layer(const mjModel* m, const std::string& layer)
{
    const Given layers = given();
    const bool of_sensors = m && layer == Layers::SENSORS;  // where they are without having it
    if (!of_sensors && std::none_of(std::begin(LAYER_TYPES), std::end(LAYER_TYPES), [&](const mjtObj& type) {
            const auto& elements = layers.of(type);
            return std::any_of(elements.begin(), elements.end(), [&layer](const auto& element) { return element.second == layer; });
        }))
        return;
    std::vector<std::pair<mjtObj, int>> carried;
    for (const mjtObj& type : CARRIED_TYPES)
    {
        const std::vector<char> valid = in_layers(m, type);
        for (int i = 0; i < count_of(m, type); i++)
            if (valid[static_cast<std::size_t>(i)] && of_carried(m, type, i) == layer)
                carried.emplace_back(type, i);
    }
    for (int b = 1; b < m->nbody; b++)
        if (of(m, b) == layer)
            set(m, b, Layers::DEFAULT);
    for (const auto& [type, id] : carried)
        set_carried(m, type, id, Layers::DEFAULT);
    assign(needed(m));
}

void BodyLayers::follow_edit(const mjModel* m, const mjtObj& type, const std::map<std::string, std::string>& renamed,
                             const std::map<std::string, std::string>& copied, const std::function<bool(const std::string&)>& was_removed)
{
    auto exists = [&](const std::string& name) { return mj_name2id(m, type, name.c_str()) >= (type == mjOBJ_BODY ? 1 : 0); };  // not the world
    std::lock_guard<std::mutex> lock(mutex_);
    std::map<std::string, std::string>& layers = layers_.of(type);
    const std::map<std::string, std::string> before = layers;
    for (const auto& [name, old_name] : renamed)
        layers.erase(old_name);
    for (const auto& [name, old_name] : renamed)
        if (const auto it = before.find(old_name); it != before.end())
            layers[name] = it->second;
    for (auto it = layers.begin(); it != layers.end();)
        it = exists(it->first) && !was_removed(it->first) ? std::next(it) : layers.erase(it);
    for (const auto& [name, original] : copied)
        if (const auto it = before.find(original); it != before.end() && exists(name))
            layers[name] = it->second;
}

//--------------------------------------------------------------------------------------------------
// The view
//--------------------------------------------------------------------------------------------------

const mjModel* SeenModel::update(const mjModel* m, const HiddenBodies& hidden, const std::vector<char>& hidden_sites)
{
    copy_ = *m;
    if (hidden.empty() && hidden_sites.empty())
        return &copy_;
    auto hide = [&hidden](const int& count, const int* bodies, const float* rgba, const int* materials,
                          std::vector<float>& new_rgba, std::vector<int>& new_materials, const std::vector<char>& on_their_own) {
        new_rgba.assign(rgba, rgba + 4 * count);
        new_materials.assign(materials, materials + count);
        for (int i = 0; i < count; i++)
            if (is_hidden(hidden, bodies[i]) || is_hidden(on_their_own, i))
            {
                std::fill_n(new_rgba.begin() + 4 * i, 4, 0.0f);
                new_materials[i] = -1;
            }
    };
    hide(static_cast<int>(m->ngeom), m->geom_bodyid, m->geom_rgba, m->geom_matid, geom_rgba_, geom_material_, {});
    hide(static_cast<int>(m->nsite), m->site_bodyid, m->site_rgba, m->site_matid, site_rgba_, site_material_, hidden_sites);
    copy_.geom_rgba = geom_rgba_.data();
    copy_.geom_matid = geom_material_.data();
    copy_.site_rgba = site_rgba_.data();
    copy_.site_matid = site_material_.data();
    return &copy_;
}

namespace
{
/// The body of a joint, an inertia, a frame or a label of the bodies, or -1 if it is something else
int body_of_decoration(const mjModel* m, const mjData* d, const mjvOption& options, const mjvGeom& geom)
{
    const int i = geom.objid;
    if (i < 0 || geom.category != mjCAT_DECOR)
        return -1;
    switch (geom.objtype)
    {
    case mjOBJ_BODY:   return i < m->nbody ? i : -1;
    case mjOBJ_JOINT:  return i < m->njnt ? m->jnt_bodyid[i] : -1;
    case mjOBJ_UNKNOWN: break;
    default: return -1;
    }
    if (i == 0 || i >= m->nbody)
        return -1;
    // The labels and the frames of the bodies have no type, nor the contacts and others: they are known by their place
    const bool of_inertia = options.flags[mjVIS_INERTIA];
    const mjtNum* x = (of_inertia ? d->xipos : d->xpos) + 3 * i;
    double distance = 0;
    for (int k = 0; k < 3; k++)
        distance += std::pow(geom.pos[k] - x[k], 2);
    distance = std::sqrt(distance);
    const double tolerance = 1e-5 * (1 + mju_norm3(x));  // the scene has floats
    if (geom.type == mjGEOM_LABEL)
        return (options.label == mjLABEL_BODY || options.label == mjLABEL_SELECTION) && distance < tolerance ? i : -1;
    const double width = m->vis.scale.framewidth * m->stat.meansize, length = m->vis.scale.framelength * m->stat.meansize;
    return options.frame == mjFRAME_BODY && std::abs(geom.size[0] - width) < 1e-5 * width
                   && std::abs(distance - 0.5 * length) < tolerance ? i : -1;
}

int body_of(const mjModel* m, const mjData* d, const mjvOption& options, const mjvGeom& geom)
{
    if (const int body = body_of_object(m, geom.objtype, geom.objid); body >= 0)
        return body;
    const int i = geom.objid;
    if (geom.objtype == mjOBJ_ACTUATOR && i >= 0 && i < m->nu
        && (m->actuator_trntype[i] == mjTRN_JOINT || m->actuator_trntype[i] == mjTRN_JOINTINPARENT))
        return m->jnt_bodyid[m->actuator_trnid[2 * i]];
    return body_of_decoration(m, d, options, geom);
}
}  // namespace

int body_of_object(const mjModel* m, const int& type, const int& id)
{
    if (id < 0)
        return -1;
    switch (type)
    {
    case mjOBJ_GEOM: return id < m->ngeom ? m->geom_bodyid[id] : -1;
    case mjOBJ_SITE: return id < m->nsite ? m->site_bodyid[id] : -1;
    case mjOBJ_FLEX: return id < m->nflex && m->flex_vertnum[id] > 0 ? m->flex_vertbodyid[m->flex_vertadr[id]] : -1;
    case mjOBJ_SKIN: return id < m->nskin && m->skin_bonenum[id] > 0 ? m->skin_bonebodyid[m->skin_boneadr[id]] : -1;
    default: return -1;
    }
}

std::vector<char> bodies_that_collide(const mjModel* m)
{
    std::vector<char> bodies(m->nbody, false);
    for (int g = 0; g < m->ngeom; g++)
        if (m->geom_contype[g] || m->geom_conaffinity[g])
            bodies[m->geom_bodyid[g]] = true;
    for (int i = 0; i < m->npair; i++)  // they do not need those bits
        bodies[m->geom_bodyid[m->pair_geom1[i]]] = bodies[m->geom_bodyid[m->pair_geom2[i]]] = true;
    for (int i = 0; i < m->nflexvert; i++)
        bodies[m->flex_vertbodyid[i]] = true;
    for (int b = static_cast<int>(m->nbody) - 1; b > 0; b--)
        if (bodies[b] && !mj_id2name(m, mjOBJ_BODY, b))
            bodies[m->body_parentid[b]] = true;
    return bodies;
}

void remove_hidden_bodies(const mjModel* m, const mjData* d, const mjvOption& options, const HiddenBodies& hidden, mjvScene& scn)
{
    if (hidden.empty())
        return;
    mjvGeom* end = std::remove_if(scn.geoms, scn.geoms + scn.ngeom, [&](const mjvGeom& geom) {
        return is_hidden(hidden, body_of(m, d, options, geom)); });
    scn.ngeom = static_cast<int>(end - scn.geoms);
}

void remove_hidden_rays(const mjModel* m, const HiddenBodies& hidden, const std::vector<char>& hidden_sites, mjvScene& scn)
{
    if (hidden.empty() && hidden_sites.empty())
        return;
    mjvGeom* end = std::remove_if(scn.geoms, scn.geoms + scn.ngeom, [&](const mjvGeom& geom) {
        const int i = geom.objid;
        if (geom.category != mjCAT_DECOR || geom.objtype != mjOBJ_SENSOR || i < 0 || i >= m->nsensor || m->sensor_objtype[i] != mjOBJ_SITE)
            return false;
        const int site = m->sensor_objid[i];
        return is_hidden(hidden_sites, site) || is_hidden(hidden, m->site_bodyid[site]);
    });
    scn.ngeom = static_cast<int>(end - scn.geoms);
}

std::vector<char> in_layers(const mjModel* m, const mjtObj& type)
{
    std::vector<char> valid(static_cast<std::size_t>(count_of(m, type)), type != mjOBJ_SITE);
    if (type == mjOBJ_SITE)
        for (int s = 0; s < m->nsensor; s++)
            if (m->sensor_objtype[s] == mjOBJ_SITE && m->sensor_objid[s] >= 0)
                valid[static_cast<std::size_t>(m->sensor_objid[s])] = true;
    return valid;
}

int find_in_layers(const mjModel* m, const mjtObj& type, const std::string& name)
{
    const int id = mj_name2id(m, type, name.c_str());
    if (type == mjOBJ_BODY)
        return id > 0 ? id : -1;
    return id >= 0 && in_layers(m, type)[static_cast<std::size_t>(id)] ? id : -1;
}

int count_of(const mjModel* m, const mjtObj& type)
{
    return static_cast<int>(type == mjOBJ_CAMERA ? m->ncam : type == mjOBJ_LIGHT ? m->nlight : m->nsite);
}
int body_of_carried(const mjModel* m, const mjtObj& type, const int& id)
{
    return (type == mjOBJ_CAMERA ? m->cam_bodyid : type == mjOBJ_LIGHT ? m->light_bodyid : m->site_bodyid)[id];
}

void remove_hidden_carried(const mjModel* m, const mjData* d, const mjvOption& options, const mjtObj& type, const std::vector<char>& hidden,
                           mjvScene& scn)
{
    const bool is_camera = type == mjOBJ_CAMERA;
    if (hidden.empty() || !options.flags[is_camera ? mjVIS_CAMERA : mjVIS_LIGHT])
        return;
    const double length = m->vis.scale.framelength * m->stat.meansize;
    mjvGeom* end = std::remove_if(scn.geoms, scn.geoms + scn.ngeom, [&](const mjvGeom& geom) {
        const int i = geom.objid;
        if (geom.category != mjCAT_DECOR || i < 0 || i >= count_of(m, type) || !hidden[static_cast<std::size_t>(i)])
            return false;
        if (geom.objtype == type)
            return true;
        // The frames have no type: they are known by their place
        const mjtNum center[3] = {geom.pos[0], geom.pos[1], geom.pos[2]}, *x = (is_camera ? d->cam_xpos : d->light_xpos) + 3 * i;
        return options.frame == (is_camera ? mjFRAME_CAMERA : mjFRAME_LIGHT) && geom.objtype == mjOBJ_UNKNOWN
               && std::abs(mju_dist3(center, x) - 0.5 * length) < 1e-5 * (1 + mju_norm3(x));
    });
    scn.ngeom = static_cast<int>(end - scn.geoms);
}

}  // namespace mujoco_stage

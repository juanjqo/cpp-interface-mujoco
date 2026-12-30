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
const std::string BODY = "body:";

std::string join(const std::vector<std::string>& names)
{
    std::string text;
    for (const std::string& name : names)
    {
        if (!text.empty())
            text += "; ";
        for (std::size_t i = 0; i < name.size(); i++)
        {
            const char c = name[i];
            if (c == ';')
                text += "%3B";
            else if (c == '%')
                text += "%25";
            else if (c == ' ' && (i == 0 || i + 1 == name.size()))
                text += "%20";  // split() removes the others
            else
                text += c;
        }
    }
    return text;
}

std::vector<std::string> split(const std::string& text)
{
    std::vector<std::string> names;
    for (std::size_t start = 0; start <= text.size();)
    {
        const std::size_t end = std::min(text.find(';', start), text.size());
        std::string name = text.substr(start, end - start);
        start = end + 1;
        const char* const spaces = " \t\r\n";
        name.erase(0, std::min(name.find_first_not_of(spaces), name.size()));
        name.erase(name.find_last_not_of(spaces) + 1);
        for (const auto& [code, character] : {std::pair("%3B", ";"), std::pair("%20", " "), std::pair("%25", "%")})  // % at the end
            for (std::size_t i = 0; (i = name.find(code, i)) != std::string::npos; i++)
                name.replace(i, 3, character);
        if (!name.empty())
            names.push_back(name);
    }
    return names;
}
}  // namespace

LayerTexts take_layer_texts(mjSpec* spec)
{
    LayerTexts texts;
    std::vector<mjsElement*> elements;
    for (mjsElement* e = mjs_firstElement(spec, mjOBJ_TEXT); e; e = mjs_nextElement(spec, e))
    {
        const std::string name = mjs_getString(mjs_getName(e));
        if (name != HIDDEN_TEXT && name.rfind(LAYER_TEXT, 0) != 0)
            continue;
        texts[name] = mjs_getString(mjs_asText(e)->data);
        elements.push_back(e);
    }
    for (mjsElement* e : elements)
        mjs_delete(spec, e);
    return texts;
}

void add_layer_texts(mjSpec* spec, const LayerTexts& texts)
{
    for (const auto& [name, data] : texts)
    {
        mjsText* text = mjs_addText(spec);
        mjs_setName(text->element, name.c_str());
        mjs_setString(text->data, data.c_str());
    }
}

LayerTexts write_layers(const SavedLayers& layers)
{
    std::map<std::string, std::vector<std::string>> members;
    for (const auto& [body, layer] : layers.bodies)
        members[layer].push_back(BODY + body);
    LayerTexts texts;
    for (const auto& [layer, names] : members)
        texts[LAYER_TEXT + layer] = join(names);
    if (!layers.hidden.empty())
        texts[HIDDEN_TEXT] = join(layers.hidden);
    return texts;
}

SavedLayers read_layers(const LayerTexts& texts)
{
    SavedLayers layers;
    for (const auto& [name, data] : texts)
    {
        if (name == HIDDEN_TEXT)
        {
            layers.hidden = split(data);
            continue;
        }
        const std::string layer = name.substr(LAYER_TEXT.size());
        for (const std::string& member : split(data))
        {
            const std::string body = member.rfind(BODY, 0) == 0 ? member.substr(BODY.size()) : "";
            if (layer.empty() || body.empty() || !layers.bodies.emplace(body, layer).second)
                layers.ignored.push_back("\"" + member + "\", in the layer \"" + layer + "\"");
        }
    }
    return layers;
}

//--------------------------------------------------------------------------------------------------
// The layers of the bodies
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
            layers[name] = all[b];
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
    if (layers_.empty())
        return all;
    for (int b = 1; b < m->nbody; b++)
    {
        const char* name = mj_id2name(m, mjOBJ_BODY, b);
        const auto it = name ? layers_.find(name) : layers_.end();
        all[b] = it != layers_.end() ? it->second : all[m->body_parentid[b]];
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
            if (const auto it = layers_.find(name); it != layers_.end())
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
        layers_.erase(name);
    else
        layers_[name] = layer;
}

void BodyLayers::empty_layer(const mjModel* m, const std::string& layer)
{
    const Given layers = given();
    if (std::none_of(layers.begin(), layers.end(), [&layer](const auto& body) { return body.second == layer; }))
        return;
    for (int b = 1; b < m->nbody; b++)
        if (of(m, b) == layer)
            set(m, b, Layers::DEFAULT);
    assign(needed(m));
}

//--------------------------------------------------------------------------------------------------
// The view
//--------------------------------------------------------------------------------------------------

const mjModel* SeenModel::update(const mjModel* m, const HiddenBodies& hidden)
{
    copy_ = *m;
    if (hidden.empty())
        return &copy_;
    auto hide = [&hidden](const int& count, const int* bodies, const float* rgba, const int* materials,
                          std::vector<float>& new_rgba, std::vector<int>& new_materials) {
        new_rgba.assign(rgba, rgba + 4 * count);
        new_materials.assign(materials, materials + count);
        for (int i = 0; i < count; i++)
            if (is_hidden(hidden, bodies[i]))
            {
                std::fill_n(new_rgba.begin() + 4 * i, 4, 0.0f);
                new_materials[i] = -1;
            }
    };
    hide(static_cast<int>(m->ngeom), m->geom_bodyid, m->geom_rgba, m->geom_matid, geom_rgba_, geom_material_);
    hide(static_cast<int>(m->nsite), m->site_bodyid, m->site_rgba, m->site_matid, site_rgba_, site_material_);
    copy_.geom_rgba = geom_rgba_.data();
    copy_.geom_matid = geom_material_.data();
    copy_.site_rgba = site_rgba_.data();
    copy_.site_matid = site_material_.data();
    return &copy_;
}

namespace
{
/// The body of a joint, an inertia, a camera, a frame or a label of the bodies, or -1 if it is something else
int body_of_decoration(const mjModel* m, const mjData* d, const mjvOption& options, const mjvGeom& geom)
{
    const int i = geom.objid;
    if (i < 0 || geom.category != mjCAT_DECOR)
        return -1;
    switch (geom.objtype)
    {
    case mjOBJ_BODY:   return i < m->nbody ? i : -1;
    case mjOBJ_JOINT:  return i < m->njnt ? m->jnt_bodyid[i] : -1;
    case mjOBJ_CAMERA: return i < m->ncam ? m->cam_bodyid[i] : -1;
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

}  // namespace mujoco_stage

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the layers of the bodies, the cameras, the lights and the sensors of the model (see Simulator::set_layer()), how they are written in its
// XML file, and how the bodies of a hidden layer are not drawn.

#pragma once
#include "mujoco/mujoco.h"
#include "SceneTexts.h"

#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace mujoco_stage
{

//--------------------------------------------------------------------------------------------------
// The file
//--------------------------------------------------------------------------------------------------

/// The layers that were given to what the model has, by their names
struct GivenLayers
{
    std::map<std::string, std::string> bodies, cameras, lights, sensors;  // name -> layer

    /// Those of mjOBJ_BODY, mjOBJ_CAMERA, mjOBJ_LIGHT or mjOBJ_SITE
    std::map<std::string, std::string>& of(const mjtObj& type)
    {
        return type == mjOBJ_CAMERA ? cameras : type == mjOBJ_LIGHT ? lights : type == mjOBJ_SITE ? sensors : bodies;
    }
    const std::map<std::string, std::string>& of(const mjtObj& type) const { return const_cast<GivenLayers*>(this)->of(type); }
};
// What a body carries: the cameras, the lights and the sensors, which are the sites that have one (all those of a site are one: its IMU, etc.)
constexpr mjtObj CARRIED_TYPES[] = {mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_SITE};
constexpr mjtObj LAYER_TYPES[] = {mjOBJ_BODY, mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_SITE};

/// The word for each one, also in the file
const char* layer_type_name(const mjtObj& type);

/// What the texts of the file say (see SceneTexts.h)
struct SavedLayers
{
    GivenLayers given;
    std::vector<std::string> hidden;
    std::vector<std::string> ignored;           // what cannot be used, to warn about it
};
SceneTexts write_layers(const SavedLayers& layers);
SavedLayers read_layers(const SceneTexts& texts);

//--------------------------------------------------------------------------------------------------
// The layers of the bodies, the cameras, the lights and the sensors
//--------------------------------------------------------------------------------------------------

/**
 * @brief BodyLayers has the layers that were given to the bodies, by their names. The others are in that of their parent, and those of
 *        the world in the default one. A camera or a light is in the layer of its body, unless it has another one, and a sensor, in
 *        that of the sensors. From any thread, as long as the model does not change: nothing else is locked while its mutex is.
 */
class BodyLayers
{
public:
    using Given = GivenLayers;

    Given given() const;
    /// Those that are needed: not the ones that are also the layer of their parent, or of the body of the camera or light, nor that of the sensors for them
    Given needed(const mjModel* m) const;
    void assign(const Given& layers);
    /// The layer of each body (that of the world does not matter)
    std::vector<std::string> of_all(const mjModel* m) const;
    std::string of(const mjModel* m, const int& body) const;
    /// A body in the layer of its parent follows it again
    void set(const mjModel* m, const int& body, const std::string& layer);
    /// The same with a camera, a light or a sensor (CARRIED_TYPES)
    std::string of_carried(const mjModel* m, const mjtObj& type, const int& id) const;
    void set_carried(const mjModel* m, const mjtObj& type, const int& id, const std::string& layer);
    /// What the layer has goes to the default one. The bodies that are then in the layer of their parent follow it
    void empty_layer(const mjModel* m, const std::string& layer);
    /**
     * @brief follow_edit updates the names after an edit of the scene.
     * @param m The model after it.
     * @param type What the names are of (LAYER_TYPES).
     * @param renamed The old name of each one with a new one.
     * @param copied The copies, and the name that the original one had before the edit.
     * @param was_removed Whether one with that name was removed (another one can have the name now).
     */
    void follow_edit(const mjModel* m, const mjtObj& type, const std::map<std::string, std::string>& renamed,
                     const std::map<std::string, std::string>& copied, const std::function<bool(const std::string&)>& was_removed);

private:
    mutable std::mutex mutex_;
    Given layers_;

    std::vector<std::string> _of_all(const mjModel* m) const;
    /// The layer of what a body carries, if it does not have another one
    std::string _of_carrier(const mjModel* m, const mjtObj& type, const int& id) const;
};

//--------------------------------------------------------------------------------------------------
// The view
//--------------------------------------------------------------------------------------------------

/// The bodies that are hidden, by their ids. It is empty if there is none
using HiddenBodies = std::vector<char>;

inline bool is_hidden(const HiddenBodies& hidden, const int& body)
{
    return body >= 0 && body < static_cast<int>(hidden.size()) && hidden[static_cast<std::size_t>(body)];
}

// The individual and branch preferences are independent of each other and of the layers.
struct SceneEye
{
    bool body = false;
    bool branch = false;
    bool inherited = false;  // a branch above this body is hidden

    bool isolated = false;  // the one eye chosen with Alt
    bool outside = false;   // hidden by the isolation of another object

    bool outside_local = false;  // outside the branch of Local View

    bool closed() const { return body || branch; }
    bool hidden() const { return outside_local || outside || (!isolated && (closed() || inherited)); }
};

using SceneEyes = std::vector<SceneEye>;  // by body id, empty when nothing is hidden or isolated

// Parents precede their children. Update only on a click or a change of the tree, not every frame.
inline void update_scene_eyes(const mjModel* m, SceneEyes& eyes, int local = 0)
{
    int isolated = 0;
    for (int b = 1; b < m->nbody; b++)
        if (eyes[b].isolated)
        {
            isolated = b;
            break;
        }
    bool any = isolated != 0 || local != 0;
    for (int b = 1; b < m->nbody; b++)
    {
        // A body detached from its parent now has only the model eye.
        if (m->body_parentid[b] == 0 && eyes[b].body)
        {
            eyes[b].branch = true;
            eyes[b].body = false;
        }
        const SceneEye& parent = eyes[m->body_parentid[b]];
        eyes[b].outside_local = local && b != local && (m->body_parentid[b] == 0 || parent.outside_local);
        // A base includes its model. A link is isolated on its own. The original eyes
        // stay intact, including those of hidden links inside an isolated model.
        eyes[b].outside = isolated && b != isolated && m->body_rootid[b] != isolated;
        eyes[b].inherited = !parent.isolated && (parent.inherited || parent.branch);
        any |= eyes[b].closed();
    }
    if (!any)
        eyes.clear();
}

// Close or open the eye of a body, or that of its branch. A base only has that of its model.
inline void set_scene_eye(const mjModel* m, SceneEyes& eyes, const int& body, const bool& branch, const bool& closed, int local = 0)
{
    if (eyes.empty())
        eyes.resize(m->nbody);
    SceneEye& eye = eyes[body];
    if (closed)
        eye.isolated = false;
    (branch || m->body_parentid[body] == 0 ? eye.branch : eye.body) = closed;
    update_scene_eyes(m, eyes, local);
}

// Isolate a body, or none if it is 0. The other eyes stay as they are.
inline void isolate_scene_eye(const mjModel* m, SceneEyes& eyes, const int& body, int local = 0)
{
    if (eyes.empty())
        eyes.resize(m->nbody);
    for (int b = 1; b < m->nbody; b++)
        eyes[b].isolated = b == body;
    update_scene_eyes(m, eyes, local);
}

enum class SceneEyeAction { BODY, BRANCH, ISOLATE, HIDE, SHOW_ALL };

inline void toggle_scene_eye(const mjModel* m, SceneEyes& eyes, const int& body, const SceneEyeAction& action, int local = 0)
{
    if (action == SceneEyeAction::SHOW_ALL)
    {
        eyes.clear();
        if (local)
        {
            eyes.resize(m->nbody);
            update_scene_eyes(m, eyes, local);
        }
        return;
    }
    if (eyes.empty())
        eyes.resize(m->nbody);
    SceneEye& eye = eyes[body];
    if (eye.outside_local)
        return;
    if (action == SceneEyeAction::ISOLATE)
    {
        isolate_scene_eye(m, eyes, eye.isolated ? 0 : body, local);
        return;
    }
    // H hides the selection even if its eye was already closed. A click toggles it.
    eye.isolated = false;
    const bool branch = action == SceneEyeAction::BRANCH || m->body_parentid[body] == 0;
    set_scene_eye(m, eyes, body, branch, action == SceneEyeAction::HIDE || !(branch ? eye.branch : eye.body), local);
}

inline void apply_scene_visibility(const mjModel* m, const SceneEyes& eyes, HiddenBodies& hidden)
{
    if (eyes.empty())
        return;
    if (hidden.empty())
        hidden.resize(m->nbody);
    for (int b = 1; b < m->nbody; b++)
        if (eyes[b].hidden())
            hidden[b] = true;
}

/**
 * @brief SeenModel is a copy of a model where the geometries and the sites of the hidden bodies are transparent, so MuJoCo does not
 *        draw them, nor their frames and labels, and the rays go through them. The model itself never changes, since the
 *        physics and the cameras use it. Only what is different is copied: the model must outlive it.
 */
class SeenModel
{
public:
    /**
     * @param hidden_sites The sites that are hidden on their own, by their ids (nothing if there is none).
     * @return The model, which is the same object after each update.
     */
    const mjModel* update(const mjModel* m, const HiddenBodies& hidden, const std::vector<char>& hidden_sites = {});
    const mjModel* get() const { return &copy_; }

private:
    mjModel copy_{};
    std::vector<float> geom_rgba_, site_rgba_;
    std::vector<int> geom_material_, site_material_;
};

/**
 * @brief remove_hidden_bodies removes from a scene that mjv_updateScene() just made what is left of the hidden bodies: their joints,
 *        inertias, frames, labels, etc.
 */
void remove_hidden_bodies(const mjModel* m, const mjData* d, const mjvOption& options, const HiddenBodies& hidden, mjvScene& scn);

/// Whether each camera, light or site (CARRIED_TYPES) can be in a layer: not the sites without sensors
std::vector<char> in_layers(const mjModel* m, const mjtObj& type);
/// The id of what can be in a layer (LAYER_TYPES), by its name, or -1 (also for the world)
int find_in_layers(const mjModel* m, const mjtObj& type, const std::string& name);

/// The number of cameras, lights or sites, and the body of one of them
int count_of(const mjModel* m, const mjtObj& type);
int body_of_carried(const mjModel* m, const mjtObj& type, const int& id);

/// The same with the cameras or the lights of the hidden layers, by their ids (nothing if there is none)
void remove_hidden_carried(const mjModel* m, const mjData* d, const mjvOption& options, const mjtObj& type, const std::vector<char>& hidden,
                           mjvScene& scn);

/// Removes the rays of the rangefinders of the hidden sites. MuJoCo does not draw the rest of them (see SeenModel)
void remove_hidden_rays(const mjModel* m, const HiddenBodies& hidden, const std::vector<char>& hidden_sites, mjvScene& scn);

/// The body of a geometry, a site, a deformable object (its first one) or a skin, or -1
int body_of_object(const mjModel* m, const int& type, const int& id);

/**
 * @brief bodies_that_collide tells which bodies have geometries that can have contacts. Those of a body without a name count for its
 *        parent, whose layer it has.
 */
std::vector<char> bodies_that_collide(const mjModel* m);

}  // namespace mujoco_stage

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the layers of the bodies, the cameras and the lights of the model (see Simulator::set_layer()), how they are written in its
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
    std::map<std::string, std::string> bodies, cameras, lights;  // name -> layer

    /// Those of mjOBJ_BODY, mjOBJ_CAMERA or mjOBJ_LIGHT
    std::map<std::string, std::string>& of(const mjtObj& type)
    {
        return type == mjOBJ_CAMERA ? cameras : type == mjOBJ_LIGHT ? lights : bodies;
    }
    const std::map<std::string, std::string>& of(const mjtObj& type) const { return const_cast<GivenLayers*>(this)->of(type); }
};
constexpr mjtObj CARRIED_TYPES[] = {mjOBJ_CAMERA, mjOBJ_LIGHT};  // what a body carries, and is in its layer
constexpr mjtObj LAYER_TYPES[] = {mjOBJ_BODY, mjOBJ_CAMERA, mjOBJ_LIGHT};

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
// The layers of the bodies, the cameras and the lights
//--------------------------------------------------------------------------------------------------

/**
 * @brief BodyLayers has the layers that were given to the bodies, by their names. The others are in that of their parent, and those of
 *        the world in the default one. A camera or a light is in the layer of its body, unless it has another one. From any thread, as long as the model does not change: nothing else is locked while its
 *        mutex is.
 */
class BodyLayers
{
public:
    using Given = GivenLayers;

    Given given() const;
    /// Those that are needed: not the ones that are also the layer of their parent, or of the body of the camera or light
    Given needed(const mjModel* m) const;
    void assign(const Given& layers);
    /// The layer of each body (that of the world does not matter)
    std::vector<std::string> of_all(const mjModel* m) const;
    std::string of(const mjModel* m, const int& body) const;
    /// A body in the layer of its parent follows it again
    void set(const mjModel* m, const int& body, const std::string& layer);
    /// The same with a camera or a light (CARRIED_TYPES)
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

/**
 * @brief SeenModel is a copy of a model where the geometries and the sites of the hidden bodies are transparent, so MuJoCo does not
 *        draw them, nor their frames and labels, and the rays go through them. The model itself never changes, since the
 *        physics and the cameras use it. Only what is different is copied: the model must outlive it.
 */
class SeenModel
{
public:
    /// The model is the same object after each update
    const mjModel* update(const mjModel* m, const HiddenBodies& hidden);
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

/// The number of cameras or lights, and the body of one of them
int count_of(const mjModel* m, const mjtObj& type);
int body_of_carried(const mjModel* m, const mjtObj& type, const int& id);

/// The same with the cameras or the lights of the hidden layers, by their ids (nothing if there is none)
void remove_hidden_carried(const mjModel* m, const mjData* d, const mjvOption& options, const mjtObj& type, const std::vector<char>& hidden,
                           mjvScene& scn);

/// The body of a geometry, a site, a deformable object (its first one) or a skin, or -1
int body_of_object(const mjModel* m, const int& type, const int& id);

/**
 * @brief bodies_that_collide tells which bodies have geometries that can have contacts. Those of a body without a name count for its
 *        parent, whose layer it has.
 */
std::vector<char> bodies_that_collide(const mjModel* m);

}  // namespace mujoco_stage

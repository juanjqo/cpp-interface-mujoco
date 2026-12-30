/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the layers of the bodies and the cameras of the model (see Simulator::set_layer()), how they are written in its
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

/// What the texts of the file say (see SceneTexts.h)
struct SavedLayers
{
    std::map<std::string, std::string> bodies, cameras;  // the layer of each one
    std::vector<std::string> hidden;
    std::vector<std::string> ignored;           // what cannot be used, to warn about it
};
SceneTexts write_layers(const SavedLayers& layers);
SavedLayers read_layers(const SceneTexts& texts);

//--------------------------------------------------------------------------------------------------
// The layers of the bodies and the cameras
//--------------------------------------------------------------------------------------------------

/**
 * @brief BodyLayers has the layers that were given to the bodies, by their names. The others are in that of their parent, and those of
 *        the world in the default one. A camera is in the layer of its body, unless it has another one. From any thread, as long as the model does not change: nothing else is locked while its
 *        mutex is.
 */
class BodyLayers
{
public:
    struct Given
    {
        std::map<std::string, std::string> bodies, cameras;  // name -> layer
    };

    Given given() const;
    /// Those that are needed: not the ones that are also the layer of their parent, or of the body of the camera
    Given needed(const mjModel* m) const;
    void assign(const Given& layers);
    /// The layer of each body (that of the world does not matter)
    std::vector<std::string> of_all(const mjModel* m) const;
    std::string of(const mjModel* m, const int& body) const;
    /// A body in the layer of its parent follows it again
    void set(const mjModel* m, const int& body, const std::string& layer);
    /// The same with the cameras
    std::string of_camera(const mjModel* m, const int& camera) const;
    void set_camera(const mjModel* m, const int& camera, const std::string& layer);
    /// What the layer has goes to the default one. The bodies that are then in the layer of their parent follow it
    void empty_layer(const mjModel* m, const std::string& layer);
    /// What an edit of the scene did with the names of the bodies, or of the cameras
    struct Edit
    {
        const std::map<std::string, std::string>& renamed;  // the old name of each one with a new one
        const std::map<std::string, std::string>& copied;   // the copies, and the name that the original one had before the edit
        std::function<bool(const std::string&)> was_removed;  // one with that name (another one can have the name now)
    };
    /// Updates the names after an edit. The model is that after it
    void follow_edit(const mjModel* m, const Edit& bodies, const Edit& cameras);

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

/// The same with the cameras of the hidden layers, by their ids (nothing if there is none)
void remove_hidden_cameras(const mjModel* m, const mjData* d, const mjvOption& options, const std::vector<char>& hidden, mjvScene& scn);

/// The body of a geometry, a site, a deformable object (its first one) or a skin, or -1
int body_of_object(const mjModel* m, const int& type, const int& id);

/**
 * @brief bodies_that_collide tells which bodies have geometries that can have contacts. Those of a body without a name count for its
 *        parent, whose layer it has.
 */
std::vector<char> bodies_that_collide(const mjModel* m);

}  // namespace mujoco_stage

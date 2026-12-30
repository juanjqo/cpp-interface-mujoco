/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the layers of the bodies of the model (see Simulator::set_layer()), how they are written in its
// XML file, and how the bodies of a hidden layer are not drawn.

#pragma once
#include "mujoco/mujoco.h"
#include "mujoco/mjspec.h"

#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace mujoco_stage
{

//--------------------------------------------------------------------------------------------------
// The file
//--------------------------------------------------------------------------------------------------

/**
 * The layers are custom texts of the model, which MuJoCo reads and ignores, so any program can load the file:
 *
 *     <custom>
 *       <text name="mujoco_stage_layer:obstacles" data="body:box; body:shelf"/>
 *       <text name="mujoco_stage_hidden_layers" data="obstacles"/>
 *     </custom>
 *
 * The names in data have %3B instead of ";" and %25 instead of "%".
 */
using LayerTexts = std::map<std::string, std::string>;  // the data of each one, by its name

/// Removes them from a specification, and returns them
LayerTexts take_layer_texts(mjSpec* spec);
void add_layer_texts(mjSpec* spec, const LayerTexts& texts);

/// What the texts say
struct SavedLayers
{
    std::map<std::string, std::string> bodies;  // the layer of each one
    std::vector<std::string> hidden;
    std::vector<std::string> ignored;           // what cannot be used, to warn about it
};
LayerTexts write_layers(const SavedLayers& layers);
SavedLayers read_layers(const LayerTexts& texts);

//--------------------------------------------------------------------------------------------------
// The layers of the bodies
//--------------------------------------------------------------------------------------------------

/**
 * @brief BodyLayers has the layers that were given to the bodies, by their names. The others are in that of their parent, and those of
 *        the world in the default one. From any thread, as long as the model does not change: nothing else is locked while its
 *        mutex is.
 */
class BodyLayers
{
public:
    using Given = std::map<std::string, std::string>;  // body -> layer

    Given given() const;
    /// Those that are needed: not the ones that are also the layer of their parent
    Given needed(const mjModel* m) const;
    void assign(const Given& layers);
    /// The layer of each body (that of the world does not matter)
    std::vector<std::string> of_all(const mjModel* m) const;
    std::string of(const mjModel* m, const int& body) const;
    /// A body in the layer of its parent follows it again
    void set(const mjModel* m, const int& body, const std::string& layer);
    /// What the layer has goes to the default one. The bodies that are then in the layer of their parent follow it
    void empty_layer(const mjModel* m, const std::string& layer);
    /**
     * @brief follow_edit updates the names after an edit of the scene.
     * @param m The model after it.
     * @param renamed The old name of each body with a new one.
     * @param copied The bodies that are copies, and the name that the original one had before the edit.
     * @param was_removed Whether a body with that name was removed (another one can have the name now).
     */
    template <typename WasRemoved>
    void follow_edit(const mjModel* m, const std::map<std::string, std::string>& renamed,
                     const std::map<std::string, std::string>& copied, const WasRemoved& was_removed)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const Given before = layers_;
        for (const auto& [name, old_name] : renamed)
            layers_.erase(old_name);
        for (const auto& [name, old_name] : renamed)
            if (const auto it = before.find(old_name); it != before.end())
                layers_[name] = it->second;
        for (auto it = layers_.begin(); it != layers_.end();)
            it = mj_name2id(m, mjOBJ_BODY, it->first.c_str()) > 0 && !was_removed(it->first) ? std::next(it) : layers_.erase(it);
        for (const auto& [name, original] : copied)
            if (const auto it = before.find(original); it != before.end() && mj_name2id(m, mjOBJ_BODY, name.c_str()) > 0)
                layers_[name] = it->second;
    }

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
 *        inertias, cameras, frames, labels, etc.
 */
void remove_hidden_bodies(const mjModel* m, const mjData* d, const mjvOption& options, const HiddenBodies& hidden, mjvScene& scn);

/// The body of a geometry, a site, a deformable object (its first one) or a skin, or -1
int body_of_object(const mjModel* m, const int& type, const int& id);

/**
 * @brief bodies_that_collide tells which bodies have geometries that can have contacts. Those of a body without a name count for its
 *        parent, whose layer it has.
 */
std::vector<char> bodies_that_collide(const mjModel* m);

}  // namespace mujoco_stage

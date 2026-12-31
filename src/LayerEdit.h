/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the changes of the Layers panel of the GUI, which can be undone.

#pragma once
#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "Layers.h"
#include "mujoco_stage/Simulator.h"

namespace mujoco_stage
{

/**
 * @brief An element, and its layer.
 */
struct LayerElement
{
    Simulator::LAYER_ELEMENT type = Simulator::LAYER_ELEMENT::ZONE;
    std::string name;
    std::string layer;
    bool shown = true;  // on its own: its layer can be hidden
    // Of a body
    bool collides = false;
    bool listed = true;  // in the Layers panel: not the bodies that are where their parent is, nor the zones of set_zone_listed()
};

/// Whether it is part of the model. Without its own layer, it is in that of the body that carries it, or in that of the sensors
inline bool has_parent_layer(const Simulator::LAYER_ELEMENT& type)
{
    return type == Simulator::LAYER_ELEMENT::BODY || type == Simulator::LAYER_ELEMENT::CAMERA || type == Simulator::LAYER_ELEMENT::LIGHT
           || type == Simulator::LAYER_ELEMENT::SENSOR;
}

/// What it is in the model (LAYER_TYPES), or mjOBJ_UNKNOWN if it is only drawn
inline mjtObj object_type(const Simulator::LAYER_ELEMENT& type)
{
    using LAYER_ELEMENT = Simulator::LAYER_ELEMENT;
    return type == LAYER_ELEMENT::BODY     ? mjOBJ_BODY
           : type == LAYER_ELEMENT::CAMERA ? mjOBJ_CAMERA
           : type == LAYER_ELEMENT::LIGHT  ? mjOBJ_LIGHT
           : type == LAYER_ELEMENT::SENSOR ? mjOBJ_SITE
                                           : mjOBJ_UNKNOWN;
}
inline Simulator::LAYER_ELEMENT layer_element(const mjtObj& type)
{
    using LAYER_ELEMENT = Simulator::LAYER_ELEMENT;
    return type == mjOBJ_CAMERA ? LAYER_ELEMENT::CAMERA : type == mjOBJ_LIGHT ? LAYER_ELEMENT::LIGHT
           : type == mjOBJ_SITE ? LAYER_ELEMENT::SENSOR : LAYER_ELEMENT::BODY;
}

/**
 * @brief A change of the layers asked in the GUI.
 */
struct LayerEdit
{
    enum class Action { ADD, REMOVE, SHOW, HIDE, MOVE };
    Action action = Action::ADD;
    std::string layer;
    Simulator::LAYER_ELEMENT type = Simulator::LAYER_ELEMENT::ZONE;  // MOVE: of the element
    std::string name = {};
    std::string label = {};  // how the user knows it: a trail of the GUI has another name
};

/**
 * @brief LayerChange makes a LayerEdit with the methods of Simulator, and undoes and redoes it. The elements are of the program,
 *        which may have removed or moved them since then: those are left as they are.
 */
class LayerChange
{
public:
    using Elements = std::vector<LayerElement>;  // all of them, with the layers that they have now

    explicit LayerChange(LayerEdit edit) : edit_(std::move(edit)) {}

    std::string label() const
    {
        using Action = LayerEdit::Action;
        switch (edit_.action)
        {
        case Action::ADD:    return "add the layer " + edit_.layer;
        case Action::REMOVE: return "remove the layer " + edit_.layer;
        case Action::SHOW:   return "show the layer " + edit_.layer;
        case Action::HIDE:   return "hide the layer " + edit_.layer;
        case Action::MOVE:   break;
        }
        return "move " + (edit_.label.empty() ? edit_.name : edit_.label) + " to the layer " + edit_.layer;
    }

    /**
     * @brief The first time.
     * @throws std::exception if it is not possible.
     */
    void run(Simulator& sim, const Elements& elements)
    {
        using Action = LayerEdit::Action;
        const std::string& layer = edit_.layer;
        switch (edit_.action)
        {
        case Action::ADD:
            sim.add_layer(layer);
            break;
        case Action::REMOVE:
            was_visible_ = sim.is_layer_visible(layer);
            sim.remove_layer(layer);
            if (_exists(sim, layer))
                throw std::runtime_error("The layer \"" + layer + "\" has elements of the recording that is replayed.");
            before_ = elements;
            break;
        case Action::SHOW:
        case Action::HIDE:
            was_visible_ = sim.is_layer_visible(layer);
            sim.set_layer_visible(layer, edit_.action == Action::SHOW);
            break;
        case Action::MOVE:
            previous_ = sim.get_layer(edit_.type, edit_.name);
            created_ = !_exists(sim, layer);
            before_ = elements;
            sim.set_layer(edit_.type, edit_.name, layer);
            if (sim.get_layer(edit_.type, edit_.name) != layer)
                throw std::runtime_error("\"" + edit_.name + "\" is of the recording that is replayed, which has its layer.");
            break;
        }
    }

    void undo(Simulator& sim, const Elements& elements)
    {
        using Action = LayerEdit::Action;
        const std::string& layer = edit_.layer;
        switch (edit_.action)
        {
        case Action::ADD:
            _remove_empty(sim, elements);
            break;
        case Action::REMOVE:
            if (!_exists(sim, layer))
                sim.add_layer(layer);
            sim.set_layer_visible(layer, was_visible_);  // before it has something, so that it is not seen for an instant
            for (const LayerElement& element : before_)
                if (element.layer == layer && _is_in(elements, element.type, element.name, Layers::DEFAULT))
                    sim.set_layer(element.type, element.name, layer);
            _restore_bodies(sim, elements, Layers::DEFAULT);
            break;
        case Action::SHOW:
        case Action::HIDE:
            if (_exists(sim, layer))
                sim.set_layer_visible(layer, was_visible_);
            break;
        case Action::MOVE:
        {
            Elements left = elements;
            if (_is_in(elements, edit_.type, edit_.name, layer))
            {
                sim.set_layer(edit_.type, edit_.name, previous_);
                if (edit_.type == Simulator::LAYER_ELEMENT::BODY)
                    _restore_bodies(sim, elements, layer);
                left.erase(std::remove_if(left.begin(), left.end(), [this](const LayerElement& e) {
                    return e.type == edit_.type && e.name == edit_.name; }), left.end());
            }
            for (LayerElement& element : left)  // what hangs from the body moved with it
                if (has_parent_layer(element.type))
                    element.layer = sim.get_layer(element.type, element.name);
            if (created_)
                _remove_empty(sim, left);
            break;
        }
        }
    }

    void redo(Simulator& sim, const Elements& elements)
    {
        using Action = LayerEdit::Action;
        const bool exists = _exists(sim, edit_.layer);
        const bool possible = edit_.action == Action::ADD ? !exists
                              : edit_.action == Action::MOVE
                                    ? std::any_of(elements.begin(), elements.end(), [this](const LayerElement& e) {
                                          return e.type == edit_.type && e.name == edit_.name; })
                                    : exists;
        if (possible)
            run(sim, elements);
    }

private:
    static bool _exists(const Simulator& sim, const std::string& layer)
    {
        const std::vector<std::string> names = sim.get_layer_names();
        return std::find(names.begin(), names.end(), layer) != names.end();
    }
    static bool _is_in(const Elements& elements, const Simulator::LAYER_ELEMENT& type, const std::string& name, const std::string& layer)
    {
        return std::any_of(elements.begin(), elements.end(), [&](const LayerElement& e) {
            return e.type == type && e.name == name && e.layer == layer; });
    }
    // The bodies, cameras, lights and sensors that had their own layer, and that now are in that of their parent. Each parent is before its children
    void _restore_bodies(Simulator& sim, const Elements& elements, const std::string& layer) const
    {
        for (const LayerElement& element : before_)
            if (has_parent_layer(element.type) && _is_in(elements, element.type, element.name, layer)
                && sim.get_layer(element.type, element.name) != element.layer)
                sim.set_layer(element.type, element.name, element.layer);
    }
    // The program may have put something else there
    void _remove_empty(Simulator& sim, const Elements& elements) const
    {
        const bool empty = std::none_of(elements.begin(), elements.end(), [this](const LayerElement& e) { return e.layer == edit_.layer; });
        if (empty && _exists(sim, edit_.layer))
            sim.remove_layer(edit_.layer);
    }

    LayerEdit edit_;
    // Before the change
    bool was_visible_ = true;  // the layer
    Elements before_;          // REMOVE and MOVE: everything
    std::string previous_;     // MOVE: the layer of the element
    bool created_ = false;     // MOVE: the layer did not exist
};

}  // namespace mujoco_stage

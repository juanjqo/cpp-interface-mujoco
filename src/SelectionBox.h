/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the box around the object that is selected in the GUI.

#pragma once
#include <array>
#include <functional>
#include <map>
#include <utility>
#include <vector>
#include "mujoco/mujoco.h"

namespace mujoco_stage
{

/// Only tree rows change this state. Search results and hidden panels keep the last expansion.
class SceneExpansion
{
public:
    void resize(int bodies) { expanded_.resize(bodies); }
    void set(int body, bool open) { expanded_[body] = open; }

    /// After an edit of the scene: new_id gives the id of a body now, or -1 if it is gone
    void update_ids(const std::function<int(const int&)>& new_id)
    {
        const std::vector<char> before = std::exchange(expanded_, {});
        for (int b = 0; b < static_cast<int>(before.size()); b++)
            if (const int id = before[b] ? new_id(b) : -1; id >= 0)
            {
                if (id >= static_cast<int>(expanded_.size()))
                    resize(id + 1);
                set(id, true);
            }
    }

    // A joint still selects the branch it moves. An unseen body starts collapsed.
    bool with_children(int body, bool joint) const
    {
        return joint || body <= 0 || body >= static_cast<int>(expanded_.size()) || !expanded_[body];
    }

private:
    std::vector<char> expanded_;
};

/// A box in the world: its center, its axes (the columns of mat) and half of its sizes
struct OrientedBox
{
    mjtNum pos[3] = {0, 0, 0};
    mjtNum mat[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    mjtNum half[3] = {0, 0, 0};
};

/**
 * @brief Finds the box around what is seen of an object. It remembers those of the meshes, whose vertices are only read once.
 */
class SelectionBox
{
public:
    /**
     * @brief find finds the box around a body, with what hangs from it, or around a geometry.
     * @param scn What is drawn: the geometries that are hidden do not count, and those that are being resized have their new size.
     * @param body The body, or -1 for a geometry. The box has its axes, or those of its only geometry.
     * @param geom The geometry, if body is -1.
     * @param with_children false: the body alone, without what hangs from it.
     * @param xpos,xquat The poses of the bodies (as those of mjData).
     * @return false if nothing of it is drawn, or it has no end, as a floor.
     */
    bool find(const mjModel* m, const mjvScene& scn, const int& body, const int& geom, const std::vector<mjtNum>& xpos,
              const std::vector<mjtNum>& xquat, OrientedBox& box, const bool& with_children = true);

    /**
     * @brief find_site finds the box around the shape of a site, with its axes.
     * @return false if it is not drawn.
     */
    static bool find_site(const mjvScene& scn, const int& site, OrientedBox& box);

private:
    struct Range
    {
        std::array<mjtNum, 3> low, high;
        Range();
        void add(const mjtNum point[3]);
    };
    // The box of a mesh in the frame of the body of its geometry, and what it depends on
    struct MeshBox
    {
        const float* vertices = nullptr;
        std::vector<mjtNum> key;
        Range range;
    };
    std::map<int, MeshBox> meshes_;  // by geometry
    const Range& _mesh(const mjModel* m, const int& geom);
};

}

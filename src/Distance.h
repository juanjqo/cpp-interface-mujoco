/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#pragma once
#include "Contacts.h"
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The closest points of two sets of geometries, in the world.
 */
struct BodyDistance
{
    mjtNum distance;            // negative: penetration
    std::array<int, 2> bodies;  // those of the closest geometries
    std::array<Point, 2> points;
    std::array<int, 2> geoms = {-1, -1};
};

/**
 * @brief distance_geoms returns the geometries of a body that can collide (not those that are only seen).
 * @param with_attached If those of everything attached below it are included.
 * @param only_seen If those that cannot collide are included too.
 */
std::vector<int> distance_geoms(const mjModel* m, const int& body, const bool& with_attached, const bool& only_seen = false);

/**
 * @brief update_geom_poses computes the poses of some geometries from those of their bodies.
 */
void update_geom_poses(const mjModel* m, mjData* d, const std::vector<int>& geoms);

/**
 * @brief find_distance returns the distance between two sets of geometries, whose poses must be updated.
 * @param d Only its stack is modified.
 * @throws std::runtime_error If MuJoCo cannot compute it: with a height field or an SDF, or between planes
 */
BodyDistance find_distance(const mjModel* m, mjData* d, const std::vector<int>& geoms,
                           const std::vector<int>& other_geoms);

/**
 * @brief find_steady_distance does the same for a line that is drawn between the two points, which must not jump. The distance is the same, but
 *        between two parallel faces, where any place is as close as the others and the smallest rotation changes the closest one, the points are
 *        in the middle of what is in front of each other. As one of the faces tilts, they go smoothly to its closest corner.
 * @param d The poses of some geometries are changed, and restored.
 * @param last The two geometries of the last time, or -1. They are kept while they are almost as close as others, e.g., two legs of a table.
 */
BodyDistance find_steady_distance(const mjModel* m, mjData* d, const std::vector<int>& geoms,
                                  const std::vector<int>& other_geoms, std::array<int, 2>& last);

}  // namespace mujoco_stage

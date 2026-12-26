/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#pragma once

#include "mujoco/mujoco.h"
#include <array>
#include <vector>

namespace DQ_robotics_extensions
{

/**
 * @brief The relief of the realistic images (the normal maps of DQ_MujocoSceneBuilder::set_normal_map()). A normal map has
 *        the direction of the surface along the sides of the image, so the renderer needs to know where these sides point in
 *        each vertex (its tangents). The shapes of MuJoCo's renderer only have the normals, with any tangents, so the relief
 *        would be turned, and in a different way in each face of a box: the light would come from a wrong side. Besides, they
 *        are scaled to their sizes, which makes the relief stronger or weaker. The shapes made here have both right.
 */

/**
 * @brief The triangles of a shape, with three vertices each one, and with its tangents.
 */
struct ReliefMesh
{
    std::vector<std::array<float, 3>> positions;
    std::vector<std::array<float, 4>> tangents;  // the axes in each vertex, as a quaternion with the format of Filament
    std::vector<std::array<float, 2>> uvs;       // the place in the image
};

/**
 * @brief has_relief_mesh returns whether make_relief_mesh() can make a shape. For the others (the terrains),
 *        turn_normal_map() is enough.
 */
bool has_relief_mesh(const mjtGeom& type);

/**
 * @brief make_relief_mesh makes a shape in meters, with the image in the same place as in the shapes of MuJoCo. An infinite plane is a disk
 *        of radius 1.
 * @param size The size of the geometry or the site
 * @param mesh The number of its mesh, for mjGEOM_MESH
 */
ReliefMesh make_relief_mesh(const mjModel* m, const mjtGeom& type, const mjtNum size[3], const int& mesh);

/**
 * @brief turn_normal_map turns the directions of a normal map to the tangents that MuJoCo's renderer gives to what looks
 *        upwards in its frame: the image turned a quarter of a turn.
 */
void turn_normal_map(unsigned char* pixels, const std::size_t& count, const int& channels);

}  // namespace DQ_robotics_extensions

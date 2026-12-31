/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): the surface of an object, and how a plane cuts it (see Simulator::cut_object()).

#pragma once
#include "mujoco/mujoco.h"
#include <Eigen/Dense>
#include <array>
#include <utility>
#include <vector>

namespace mujoco_stage
{

/**
 * @brief The triangles of a surface, counterclockwise seen from outside. Each corner has its own normal and place in the image, so the
 *        triangles share the vertices also at the edges of the object.
 */
struct CutMesh
{
    struct Corner
    {
        int vertex = 0;
        Eigen::Vector3d normal{0, 0, 1};
        Eigen::Vector2d texcoord{0, 0};
    };
    using Face = std::array<Corner, 3>;

    std::vector<Eigen::Vector3d> vertices;
    std::vector<Face> faces;

    bool empty() const { return faces.empty(); }
    /// The least and the greatest distance of its points to the plane normal*p = distance. The normal is a unit vector
    std::pair<double, double> range(const Eigen::Vector3d& normal, const double& distance) const;
    /// Its volume and its center, if a face that passes through that point closes it
    std::pair<double, Eigen::Vector3d> volume(const Eigen::Vector3d& point) const;
    /// The least of its principal moments of inertia, around its center, with a density of 1. It is closed as in volume()
    double least_inertia(const Eigen::Vector3d& point) const;
    void move(const Eigen::Vector3d& translation);
};

/// The surface of a geometry of a model, in the frame of its body, with the image where MuJoCo draws it. The round shapes become
/// polyhedrons. It is empty if it is a plane, a terrain or an SDF, which cannot be cut.
CutMesh mesh_of_geom(const mjModel* m, const int& geom);

/// What is at each side of a plane: front, where its normal points, and back, both closed by the section. Its normal is that of the plane.
/// The section is empty if the surface was open there.
struct CutPieces
{
    CutMesh front, back, section;
};
CutPieces cut_mesh(const CutMesh& mesh, const Eigen::Vector3d& normal, const double& distance);

/// Writes it in a mesh of a specification, by its vertices
void write_mesh(const CutMesh& mesh, mjsMesh* to);

}

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// The part of SceneBuilder::Impl that cuts an object in two (see Simulator::cut_object())

#include "SceneBuilderImpl.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace mujoco_stage
{

using Eigen::Vector3d;

namespace
{
void set_position(mjsGeom* geom, const Vector3d& position)
{
    std::copy(position.data(), position.data() + 3, geom->pos);
    const double identity[4] = {1, 0, 0, 0};
    std::copy(identity, identity + 4, geom->quat);
    geom->alt.type = mjORIENTATION_QUAT;
    geom->fromto[0] = std::numeric_limits<double>::quiet_NaN();
}

std::vector<mjsElement*> geoms_in(mjsBody* body)
{
    std::vector<mjsElement*> geoms;
    for (mjsElement* e = mjs_firstChild(body, mjOBJ_GEOM, 0); e; e = mjs_nextChild(body, e, 0))
        geoms.push_back(e);
    return geoms;
}
}

SceneBuilder::Impl::GeomValues SceneBuilder::Impl::geom_values(const mjsGeom* geom)
{
    GeomValues saved;
    saved.values = *geom;
    saved.name = mjs_getString(mjs_getName(geom->element));
    saved.material = mjs_getString(geom->material);
    saved.mesh = mjs_getString(geom->meshname);
    int size = 0;
    if (const double* userdata = mjs_getDouble(geom->userdata, &size); userdata && size > 0)
        saved.userdata.assign(userdata, userdata + size);
    return saved;
}

void SceneBuilder::Impl::set_geom_values(const GeomValues& saved, mjsGeom* geom)
{
    // What belongs to this geometry stays, with the values of the other one
    mjsGeom values = saved.values;
    values.element = geom->element;
    values.material = geom->material;
    values.hfieldname = geom->hfieldname;
    values.meshname = geom->meshname;
    values.userdata = geom->userdata;
    values.plugin = geom->plugin;
    values.info = geom->info;
    *geom = values;
    mjs_setString(geom->material, saved.material.c_str());
    mjs_setString(geom->meshname, saved.mesh.c_str());
    mjs_setDouble(geom->userdata, saved.userdata.data(), static_cast<int>(saved.userdata.size()));
}

std::optional<SceneBuilder::Impl::ObjectCut> SceneBuilder::Impl::prepare_cut(const mjModel* m, const std::string& name,
                                                                             const Vector3d& normal, const double& distance,
                                                                             const std::string& function_name)
{
    const int body = mj_name2id(m, mjOBJ_BODY, name.c_str());
    auto refuse = [&](const std::string& reason) {
        throw std::invalid_argument(function_name + ". \"" + name + "\" cannot be cut: " + reason);
    };
    if (body <= 0)
        throw std::invalid_argument(function_name + ". There is no object \"" + name + "\" in the scene.");
    if (m->body_jntnum[body] > 1 || (m->body_jntnum[body] == 1 && m->jnt_type[m->body_jntadr[body]] != mjJNT_FREE))
        refuse("it has joints. Only the objects can be cut, not the robots.");
    for (int i = body + 1; i < m->nbody; i++)
        if (m->body_parentid[i] == body)
            refuse("it has other bodies on it.");
    if (m->body_geomnum[body] == 0)
        refuse("it has no geometries.");

    ObjectCut cut;
    cut.normal = normal;
    cut.distance = distance;
    double least = std::numeric_limits<double>::infinity(), greatest = -least;
    Eigen::AlignedBox3d bounds;
    for (int k = 0; k < m->body_geomnum[body]; k++)
    {
        CutMesh mesh = mesh_of_geom(m, m->body_geomadr[body] + k);
        if (mesh.empty())
            refuse("it has a plane, a terrain or an SDF.");
        const auto [low, high] = mesh.range(normal, distance);
        least = std::min(least, low);
        greatest = std::max(greatest, high);
        for (const Vector3d& vertex : mesh.vertices)
            bounds.extend(vertex);
        cut.parts.push_back({std::move(mesh), {}});
    }
    // MuJoCo cannot simulate a piece as thin as the errors of its numbers
    const double thin = std::max(1e-6, 1e-4*bounds.diagonal().norm());
    if (greatest < thin || least > -thin)
        return std::nullopt;
    for (ObjectCut::Part& part : cut.parts)
    {
        const auto [low, high] = part.mesh.range(normal, distance);
        if (high < thin)
            part.pieces.back = std::move(part.mesh);
        else if (low > -thin)
            part.pieces.front = std::move(part.mesh);
        else
        {
            part.is_cut = true;
            part.pieces = cut_mesh(part.mesh, normal, distance);
        }
    }
    // Nor one whose mass or inertia is almost zero
    const Vector3d on_plane = distance*normal;
    double volumes[2] = {0, 0}, inertias[2] = {0, 0};
    for (const ObjectCut::Part& part : cut.parts)
        for (int side = 0; side < 2; side++)
        {
            const CutMesh& piece = side == 0 ? part.pieces.front : part.pieces.back;
            volumes[side] += std::abs(piece.volume(on_plane).first);
            inertias[side] += piece.least_inertia(on_plane);
        }
    const double density = volumes[0] + volumes[1] > 0 ? m->body_mass[body]/(volumes[0] + volumes[1]) : 0;
    for (int side = 0; side < 2; side++)
        if (density > 0 && density*std::min(volumes[side], inertias[side]) < 100*mjMINVAL)
            return std::nullopt;
    return cut;
}

std::string SceneBuilder::Impl::cut_object(const std::string& name, const ObjectCut& cut, const mjModel* m,
                                           const std::optional<Eigen::Vector4d>& inside, WholeObject* whole)
{
    const std::string function_name = "Bad call in Simulator::cut_object";
    mjsBody* body = mjs_findBody(spec_, name.c_str());
    const std::vector<mjsElement*> geoms = body ? geoms_in(body) : std::vector<mjsElement*>();
    if (geoms.size() != cut.parts.size())
        throw std::invalid_argument(function_name + ". \"" + name + "\" cannot be cut: MuJoCo has joined its geometries with others.");
    const int body_id = mj_name2id(m, mjOBJ_BODY, name.c_str());

    // The mass of each part: that of its geometry, by its volume at each side. The faces of the section do not change the volumes from a
    // point of the plane, so it is also right if the surface is not closed
    const Vector3d on_plane = cut.distance*cut.normal;
    struct Shares { double mass[2] = {0, 0}; };
    std::vector<Shares> shares(geoms.size());
    double total = 0, totals[2] = {0, 0};
    Vector3d center = Vector3d::Zero();
    for (std::size_t i = 0; i < geoms.size(); i++)
    {
        const mjsGeom* geom = mjs_asGeom(geoms[i]);
        const CutPieces& pieces = cut.parts[i].pieces;
        const auto [front, front_center] = pieces.front.volume(on_plane);
        const double back = pieces.back.volume(on_plane).first;
        const double volume = std::abs(front) + std::abs(back);
        const double mass = std::isfinite(geom->mass) ? geom->mass : geom->density*volume;
        if (!(volume > 0) || !(mass > 0))
            continue;
        shares[i] = {{mass*std::abs(front)/volume, mass*std::abs(back)/volume}};
        center += shares[i].mass[0]*front_center;
        for (int side = 0; side < 2; side++)
            totals[side] += shares[i].mass[side];
        total += mass;
    }
    if (!(totals[0] > 0) || !(totals[1] > 0))
        throw std::invalid_argument(function_name + ". \"" + name + "\" cannot be cut there: one of the pieces would not have a mass.");
    center /= totals[0];
    const double factor = m->body_mass[body_id] > 0 ? m->body_mass[body_id]/total : 1;  // its body can say another one

    if (whole)
    {
        whole->geoms.clear();
        whole->inertia = *body;
        for (std::size_t i = 0; i < geoms.size(); i++)
        {
            GeomValues values = geom_values(mjs_asGeom(geoms[i]));
            if (mjs_getFrame(geoms[i]))
            {
                // Where it is in its body. MuJoCo moves the meshes to their centers
                const int id = m->body_geomadr[body_id] + static_cast<int>(i);
                mjtNum pos[3], quat[4];
                mju_copy3(pos, m->geom_pos + 3*id);
                mju_copy4(quat, m->geom_quat + 4*id);
                if (const int mesh = m->geom_dataid[id]; mesh >= 0 && m->geom_type[id] == mjGEOM_MESH)
                {
                    mjtNum inverse_pos[3], inverse_quat[4];
                    mju_negPose(inverse_pos, inverse_quat, m->mesh_pos + 3*mesh, m->mesh_quat + 4*mesh);
                    mju_mulPose(pos, quat, m->geom_pos + 3*id, m->geom_quat + 4*id, inverse_pos, inverse_quat);
                }
                std::copy(pos, pos + 3, values.values.pos);
                std::copy(quat, quat + 4, values.values.quat);
                values.values.alt.type = mjORIENTATION_QUAT;
                values.values.fromto[0] = std::numeric_limits<double>::quiet_NaN();
                std::copy(m->geom_size + 3*id, m->geom_size + 3*id + 3, values.values.size);
            }
            whole->geoms.push_back(std::move(values));
        }
    }

    // The new body is at its center of mass, with the axes of the object
    std::string base = name;
    if (const std::size_t end = base.find_last_not_of("0123456789");
        end != std::string::npos && end > 0 && end + 1 < base.size() && base[end] == '_')
        base.resize(end);
    std::string piece;
    for (int k = 2; piece.empty() || mjs_findElement(spec_, mjOBJ_BODY, piece.c_str()) || mjs_findElement(spec_, mjOBJ_GEOM, piece.c_str());
         k++)
        piece = base + "_" + std::to_string(k);
    mjsBody* new_body = mjs_addBody(world(), mjs_getSpecDefault(spec_));
    mjs_setName(new_body->element, piece.c_str());
    mjs_addFreeJoint(new_body);
    new_body->gravcomp = body->gravcomp;
    cut_pieces_[piece] = {name, center, cut.normal, cut.distance};
    const auto renamed = renamed_bodies_.find(name);
    copied_bodies_[piece] = renamed != renamed_bodies_.end() ? renamed->second : name;  // in the same layer

    auto add_mesh = [this, &base](const CutMesh& mesh, const bool& is_flat) {
        std::string mesh_name;
        for (int k = 1; mesh_name.empty() || mjs_findElement(spec_, mjOBJ_MESH, mesh_name.c_str()); k++)
            mesh_name = base + cut_mesh_suffix_ + std::to_string(k);
        mjsMesh* added = mjs_addMesh(spec_, nullptr);
        mjs_setName(added->element, mesh_name.c_str());
        added->inertia = is_flat ? mjMESH_INERTIA_SHELL : mjMESH_INERTIA_CONVEX;  // as the contacts
        write_mesh(mesh, added);
        return mesh_name;
    };
    bool has_name = false;  // the first geometry of the piece has the name of its body
    std::set<std::string> old_meshes;
    for (std::size_t i = 0; i < geoms.size(); i++)
    {
        const ObjectCut::Part& part = cut.parts[i];
        const GeomValues old = geom_values(mjs_asGeom(geoms[i]));
        const mjsMesh* old_mesh = mjs_asMesh(mjs_findElement(spec_, mjOBJ_MESH, old.mesh.c_str()));
        const std::string material = old.material.empty() && old_mesh ? mjs_getString(old_mesh->material) : old.material;
        const bool is_flat = old_mesh && old_mesh->inertia == mjMESH_INERTIA_SHELL;  // e.g., the section of a previous cut
        old_meshes.insert(old.mesh);
        for (const bool front : {true, false})
        {
            CutMesh mesh = front ? part.pieces.front : part.pieces.back;
            if (!front && !part.is_cut)
            {
                // It is all behind, so it stays as it is
                if (mesh.empty())
                    mjs_delete(spec_, geoms[i]);
                else
                    mjs_asGeom(geoms[i])->mass = factor*shares[i].mass[1];
                continue;
            }
            if (mesh.empty())
                continue;
            if (front)
                mesh.move(-center);
            GeomValues values = old;
            values.mesh = add_mesh(mesh, is_flat);
            values.material = material;
            values.values.type = mjGEOM_MESH;
            values.values.fitscale = 1;
            std::fill(values.values.size, values.values.size + 3, 0);
            values.values.mass = factor*shares[i].mass[front ? 0 : 1];
            mjsGeom* geom = nullptr;
            if (front)
            {
                geom = mjs_addGeom(new_body, nullptr);
                values.name = has_name ? "" : piece;
                has_name = true;
            }
            else if (mjs_getFrame(geoms[i]))
            {
                mjs_delete(spec_, geoms[i]);
                geom = mjs_addGeom(body, nullptr);
            }
            else
                geom = mjs_asGeom(geoms[i]);
            set_geom_values(values, geom);
            set_position(geom, Vector3d::Zero());
            if (!values.name.empty())
                mjs_setName(geom->element, values.name.c_str());

            // The section in its own color, a little outside, so that it covers that of the piece
            if (!inside || part.pieces.section.empty())
                continue;
            CutMesh section = part.pieces.section;
            Eigen::AlignedBox3d bounds;
            for (const Vector3d& vertex : section.vertices)
                bounds.extend(vertex);
            const Vector3d outside = (front ? -1 : 1)*std::min(2e-4, 1e-3*bounds.diagonal().norm())*cut.normal;
            section.move(outside - (front ? center : Vector3d(Vector3d::Zero())));
            if (front)
                for (CutMesh::Face& face : section.faces)
                {
                    std::swap(face[1], face[2]);
                    for (CutMesh::Corner& corner : face)
                        corner.normal = -corner.normal;
                }
            values.mesh = add_mesh(section, true);
            values.material.clear();
            for (int k = 0; k < 4; k++)
                values.values.rgba[k] = static_cast<float>((*inside)(k));
            values.values.contype = values.values.conaffinity = 0;
            values.values.mass = 0;
            geom = mjs_addGeom(front ? new_body : body, nullptr);
            set_geom_values(values, geom);
            set_position(geom, Vector3d::Zero());
        }
    }
    mjsBody automatic;
    mjs_defaultBody(&automatic);
    set_inertia(automatic, body);
    remove_cut_meshes(old_meshes);
    return piece;
}

void SceneBuilder::Impl::remove_cut_meshes(const std::set<std::string>& names)
{
    // Only those of the previous cuts. The mesh that the object had stays, since reset_simulation() gives it back
    std::set<std::string> used;
    for (mjsElement* e = mjs_firstElement(spec_, mjOBJ_GEOM); e; e = mjs_nextElement(spec_, e))
        used.insert(mjs_getString(mjs_asGeom(e)->meshname));
    for (const std::string& name : names)
        if (name.find(cut_mesh_suffix_) != std::string::npos && !used.count(name))
            if (mjsElement* mesh = mjs_findElement(spec_, mjOBJ_MESH, name.c_str()))
                mjs_delete(spec_, mesh);
}

void SceneBuilder::Impl::restore_object(const std::string& name, const WholeObject& whole)
{
    mjsBody* body = mjs_findBody(spec_, name.c_str());
    if (!body)
        return;
    std::set<std::string> old_meshes;
    // Those with the same name take the place of the old ones, so that what uses them (e.g., a sensor) stays
    std::map<std::string, mjsElement*> named;
    for (mjsElement* e : geoms_in(body))
    {
        old_meshes.insert(mjs_getString(mjs_asGeom(e)->meshname));
        if (const std::string geom_name = mjs_getString(mjs_getName(e)); !geom_name.empty() && !mjs_getFrame(e))
            named[geom_name] = e;
        else
            mjs_delete(spec_, e);
    }
    for (const GeomValues& values : whole.geoms)
    {
        const auto old = values.name.empty() ? named.end() : named.find(values.name);
        mjsGeom* geom = old != named.end() ? mjs_asGeom(old->second) : mjs_addGeom(body, nullptr);
        set_geom_values(values, geom);
        if (!values.material.empty() && !mjs_findElement(spec_, mjOBJ_MATERIAL, values.material.c_str()))
            mjs_setString(geom->material, "");  // it was removed meanwhile
        if (old != named.end())
            named.erase(old);
        else if (!values.name.empty() && !mjs_findElement(spec_, mjOBJ_GEOM, values.name.c_str()))
            mjs_setName(geom->element, values.name.c_str());
    }
    for (const auto& [geom_name, e] : named)
        mjs_delete(spec_, e);
    set_inertia(whole.inertia, body);
    remove_cut_meshes(old_meshes);
}

}

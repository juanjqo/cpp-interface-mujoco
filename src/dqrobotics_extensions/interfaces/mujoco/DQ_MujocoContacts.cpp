/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of cpp-interface-mujoco, an unofficial interface for C++20 between DQ Robotics
and MuJoCo: https://github.com/juanjqo/cpp-interface-mujoco
It uses DQ Robotics (https://dqrobotics.github.io) but is not part of DQ Robotics.
*/

#include "DQ_MujocoContacts.h"

namespace DQ_robotics_extensions
{

void find_contacts(const mjModel* m, const mjData* d, std::vector<BodyContact>& contacts)
{
    contacts.clear();
    for (int i = 0; i < d->ncon; i++)
    {
        const mjContact& c = d->contact[i];
        if (c.efc_address < 0)
            continue;
        BodyContact& contact = contacts.emplace_back();
        for (int k = 0; k < 2; k++)
            contact.bodies[k] = c.geom[k] < 0 ? -1 : m->geom_bodyid[c.geom[k]];
        mju_copy3(contact.point.data(), c.pos);
        mju_copy3(contact.normal.data(), c.frame);
        // In the frame of the contact, whose axes are the rows of c.frame: the normal and two tangents
        mjtNum force[6];
        mj_contactForce(m, d, i, force);
        mju_mulMatTVec3(contact.force.data(), c.frame, force);
        mju_mulMatTVec3(contact.torque.data(), c.frame, force + 3);
        contact.distance = c.dist;
    }
}

bool is_attached_to(const mjModel* m, int body, const int& ancestor)
{
    while (body > ancestor)  // the id of a parent is always lower
        body = m->body_parentid[body];
    return body == ancestor;
}

}  // namespace DQ_robotics_extensions

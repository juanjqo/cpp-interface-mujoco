/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// A library with a plugin of MuJoCo (not of mujoco_stage), for the tests of load_mujoco_plugins(): it pushes the first joint of a body
#include <mujoco/mujoco.h>

static void push(const mjModel* m, mjData* d, int instance, int)
{
    for (int b = 1; b < m->nbody; b++)
        if (m->body_plugin[b] == instance)
            d->qfrc_passive[m->body_dofadr[b]] += 1;
}

mjPLUGIN_LIB_INIT(push)
{
    mjpPlugin plugin;
    mjp_defaultPlugin(&plugin);
    plugin.name = "test.push";
    plugin.capabilityflags = mjPLUGIN_PASSIVE;
    plugin.nstate = [](const mjModel*, int) { return 0; };
    plugin.compute = push;
    mjp_registerPlugin(&plugin);
}

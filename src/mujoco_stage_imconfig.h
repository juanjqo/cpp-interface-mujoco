/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Dear ImGui configuration (IMGUI_USER_CONFIG, see CMakeLists.txt)

#pragma once

// Each simulator draws its GUI in its own viewer thread, so two simulators draw at the same time:
// the current ImGui context is per thread, not global.
struct ImGuiContext;
extern thread_local ImGuiContext* MujocoStageImGuiContext;
#define GImGui MujocoStageImGuiContext
// And that of ImPlot
struct ImPlotContext;
extern thread_local ImPlotContext* MujocoStageImPlotContext;
#define GImPlot MujocoStageImPlotContext

// The library never writes files on its own (imgui.ini, imgui_log.txt), and ImGui does not open URLs:
// the links of the About window use open_url() (OpenUrl.h)
#define IMGUI_DISABLE_DEFAULT_SHELL_FUNCTIONS
#define IMGUI_DISABLE_OBSOLETE_FUNCTIONS

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// The files that the user opens with the app in the Finder, e.g., with a double click. macOS does not give them as arguments
// of the program, but as events, also while it runs.

#pragma once
#include <string>
#include <vector>

/// Call it before the window is created: the first file comes while the app starts
void listen_to_opened_files();

/// Those opened since the last call. Call it from the main thread
std::vector<std::string> take_opened_files();

/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

// Internal header (not installed): what this library writes in the XML file of a scene that MuJoCo does not have

#pragma once
#include "mujoco/mujoco.h"
#include "mujoco/mjspec.h"

#include <map>
#include <string>
#include <vector>

namespace mujoco_stage
{

/**
 * They are custom texts of the model, which MuJoCo reads and ignores, so any program can load the file:
 *
 *     <custom>
 *       <text name="mujoco_stage_layer:obstacles" data="body:box; body:shelf"/>
 *       <text name="mujoco_stage_hidden_layers" data="obstacles"/>
 *       <text name="mujoco_stage_plugin:driver" data="address=192.168.1.10; gain=50"/>
 *     </custom>
 *
 * See BodyLayers.h, PluginSettings.h and SceneDrawings.h. If there is any, the file also has the version of this library that wrote it, in
 * mujoco_stage_version, and a comment for who reads it.
 */
using SceneTexts = std::map<std::string, std::string>;  // the data of each one, by its name

/// Removes them from a specification, and returns them
SceneTexts take_scene_texts(mjSpec* spec);
void add_scene_texts(mjSpec* spec, const SceneTexts& texts);
/// Adds the version to the texts, unless there is none, and the comment before them in the file
void add_version(SceneTexts& texts, const std::string& version);
std::string with_comment(const std::string& xml, const std::string& version);

// The data of a text is a list. Its items have %3B instead of ";", %25 instead of "%", and the codes of the spaces that would be lost and of < > & " '
std::string join_items(const std::vector<std::string>& items);
std::vector<std::string> split_items(const std::string& data);

}  // namespace mujoco_stage

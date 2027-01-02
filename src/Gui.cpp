/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Gui.h"
#include "ScaleObject.h"
#include "FitView.h"
#include "JointWires.h"
#include "LightWires.h"
#include "SensorWires.h"
#include "Cameras.h"
#include "Contacts.h"
#include "Logo.h"
#include "OpenUrl.h"
#include "Placement.h"
#include "PluginFile.h"
#include "PluginSettings.h"
#include "SaveFolder.h"
#include "SceneBuilderImpl.h"
#define IMGUI_DEFINE_MATH_OPERATORS
#include "imgui.h"
#include "imgui_internal.h"
#include "imgui_impl_opengl3.h"
#include "ImGuizmo.h"
#include "imoguizmo.hpp"
#include "implot.h"
#include "GLFW/glfw3.h"  // key codes and the OpenGL 1.1 functions (glClear, ...)
#include <algorithm>
#include <array>
#include <cctype>
#include <cfloat>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <set>

#ifndef GL_CLAMP_TO_EDGE  // of OpenGL 1.2: gl.h of Windows only has 1.1
#define GL_CLAMP_TO_EDGE 0x812F
#endif

// The current ImGui and ImPlot contexts of each thread (see mujoco_stage_imconfig.h)
thread_local ImGuiContext* MujocoStageImGuiContext = nullptr;
thread_local ImPlotContext* MujocoStageImPlotContext = nullptr;

// The font of the GUI, embedded by CMakeLists.txt
extern const unsigned char mujoco_stage_gui_font[];
extern const unsigned int mujoco_stage_gui_font_size;
// The drawings of the assistant (see tools/assistant/assistant.py)
extern const unsigned char mujoco_stage_assistant[];

namespace mujoco_stage
{

namespace
{
/**
 * @brief opengl_backend_mutex serializes the calls to ImGui's OpenGL backend. Its OpenGL loader is
 *        global: ImGui_ImplOpenGL3_Shutdown() of one simulator clears the function pointers that
 *        the viewer thread of another one is using (the other entry points load them again).
 */
std::mutex& opengl_backend_mutex()
{
    static std::mutex mutex;
    return mutex;
}

/**
 * @brief discard_backend_errors discards the OpenGL errors of ImGui's backend on macOS. It asks for the version and uses
 *        vertex array objects as in OpenGL 3, which are errors in the legacy context, although it draws well without them.
 *        Otherwise, the next mjr_makeContext() finds them and warns about them as if they were its own.
 */
void discard_backend_errors()
{
#ifdef __APPLE__
    // Not until there are none: without a current context, glGetError() can always return one
    for (int i = 0; i < 16 && glGetError() != GL_NO_ERROR; i++)
    {
    }
#endif
}

//--------------------------------------------------------------------------------------------------
// Style: a dark theme in the style of the editors of game engines and 3D tools
//--------------------------------------------------------------------------------------------------
constexpr float FONT_SIZE = 15.0f;

ImVec4 color(const unsigned int& rgb, const float& alpha = 1.0f)
{
    return ImVec4(((rgb >> 16) & 0xFF) / 255.0f, ((rgb >> 8) & 0xFF) / 255.0f, (rgb & 0xFF) / 255.0f, alpha);
}

const unsigned int ACCENT = 0x4FA3E0;
const unsigned int SELECTION = 0xFFB020;
const unsigned int SELECTION_BOX = 0xFFDC32;
const unsigned int MEASUREMENT = 0x59D9FF;  // the default color of Simulator::add_measurement()

const char* const STEPPED_BY_PROGRAM =
    "The program steps the simulation (trigger_next_simulation_step()),\n"
    "so it cannot be played or stepped from the GUI.";   // amber: stands out against the blue floor and robots
const ImU32 RECORDING = IM_COL32(225, 75, 70, 255);
const unsigned int BACKGROUND = 0x1F2125;  // also behind the 3D view while it is drawn
const ImU32 AXIS_COLORS[4] = {IM_COL32(200, 70, 70, 255),    // x: red
                              IM_COL32(95, 165, 60, 255),    // y: green
                              IM_COL32(65, 120, 205, 255),   // z: blue
                              IM_COL32(130, 130, 140, 255)}; // w (quaternions)
// Of the icons of the tools: those of the axes, brighter, and that of the ruler. What is selected has the color SELECTION
const ImU32 TOOL_AXIS_COLORS[3] = {IM_COL32(232, 84, 84, 255), IM_COL32(98, 196, 98, 255), IM_COL32(92, 150, 245, 255)};
const ImU32 TOOL_RULER = IM_COL32(64, 200, 170, 255);

/**
 * @brief glfw_to_imgui_key translates a GLFW key code (the keys that the GUI uses).
 */
ImGuiKey glfw_to_imgui_key(const int& key)
{
    if (key >= GLFW_KEY_A && key <= GLFW_KEY_Z)
        return static_cast<ImGuiKey>(ImGuiKey_A + (key - GLFW_KEY_A));
    if (key >= GLFW_KEY_0 && key <= GLFW_KEY_9)
        return static_cast<ImGuiKey>(ImGuiKey_0 + (key - GLFW_KEY_0));
    if (key >= GLFW_KEY_F1 && key <= GLFW_KEY_F12)
        return static_cast<ImGuiKey>(ImGuiKey_F1 + (key - GLFW_KEY_F1));
    switch (key)
    {
    case GLFW_KEY_TAB:           return ImGuiKey_Tab;
    case GLFW_KEY_LEFT:          return ImGuiKey_LeftArrow;
    case GLFW_KEY_RIGHT:         return ImGuiKey_RightArrow;
    case GLFW_KEY_UP:            return ImGuiKey_UpArrow;
    case GLFW_KEY_DOWN:          return ImGuiKey_DownArrow;
    case GLFW_KEY_PAGE_UP:       return ImGuiKey_PageUp;
    case GLFW_KEY_PAGE_DOWN:     return ImGuiKey_PageDown;
    case GLFW_KEY_HOME:          return ImGuiKey_Home;
    case GLFW_KEY_END:           return ImGuiKey_End;
    case GLFW_KEY_INSERT:        return ImGuiKey_Insert;
    case GLFW_KEY_DELETE:        return ImGuiKey_Delete;
    case GLFW_KEY_BACKSPACE:     return ImGuiKey_Backspace;
    case GLFW_KEY_SPACE:         return ImGuiKey_Space;
    case GLFW_KEY_ENTER:         return ImGuiKey_Enter;
    case GLFW_KEY_KP_ENTER:      return ImGuiKey_KeypadEnter;
    case GLFW_KEY_KP_5:          return ImGuiKey_Keypad5;
    case GLFW_KEY_ESCAPE:        return ImGuiKey_Escape;
    case GLFW_KEY_MINUS:         return ImGuiKey_Minus;
    case GLFW_KEY_PERIOD:        return ImGuiKey_Period;
    case GLFW_KEY_COMMA:         return ImGuiKey_Comma;
    case GLFW_KEY_KP_DIVIDE:     return ImGuiKey_KeypadDivide;
    case GLFW_KEY_SLASH:         return ImGuiKey_Slash;
    case GLFW_KEY_LEFT_CONTROL:  return ImGuiKey_LeftCtrl;
    case GLFW_KEY_RIGHT_CONTROL: return ImGuiKey_RightCtrl;
    case GLFW_KEY_LEFT_SHIFT:    return ImGuiKey_LeftShift;
    case GLFW_KEY_RIGHT_SHIFT:   return ImGuiKey_RightShift;
    case GLFW_KEY_LEFT_ALT:      return ImGuiKey_LeftAlt;
    case GLFW_KEY_RIGHT_ALT:     return ImGuiKey_RightAlt;
    case GLFW_KEY_LEFT_SUPER:    return ImGuiKey_LeftSuper;
    case GLFW_KEY_RIGHT_SUPER:   return ImGuiKey_RightSuper;
    default:                     return ImGuiKey_None;
    }
}

/**
 * @brief add_modifiers gives ImGui the state of the modifier keys (GLFW_MOD_* flags).
 */
void add_modifiers(ImGuiIO& io, const int& glfw_mods)
{
    io.AddKeyEvent(ImGuiMod_Ctrl, (glfw_mods & GLFW_MOD_CONTROL) != 0);
    io.AddKeyEvent(ImGuiMod_Shift, (glfw_mods & GLFW_MOD_SHIFT) != 0);
    io.AddKeyEvent(ImGuiMod_Alt, (glfw_mods & GLFW_MOD_ALT) != 0);
    io.AddKeyEvent(ImGuiMod_Super, (glfw_mods & GLFW_MOD_SUPER) != 0);
}

void hidden_but_collides()
{
    ImGui::PushStyleColor(ImGuiCol_Text, color(SELECTION));
    ImGui::TextWrapped("Hidden, but it still collides");
    ImGui::PopStyleColor();
}

std::string body_label(const mjModel* m, const int& body)
{
    const char* name = mj_id2name(m, mjOBJ_BODY, body);
    return (name && name[0]) ? name : "(body " + std::to_string(body) + ")";
}

// In the tree, leave out the words already in the name of the root body, e.g.,
// generic_humanoid_left_hip becomes left_hip under generic_humanoid_pelvis.
const char* scene_label(const std::string& name, const char* root)
{
    if (!root || !root[0])
        return name.c_str();
    std::size_t i = 0, start = 0;
    while (i < name.size() && name[i] == root[i])
    {
        if (name[i] == '_')
            start = i + 1;
        i++;
    }
    if (i == name.size())
        return name.c_str();
    if (!root[i] && name[i] == '_')
        start = i + 1;
    return start < name.size() ? name.c_str() + start : name.c_str();
}

std::string object_label(const mjModel* m, const mjtObj& type, const int& id, const char* kind)
{
    const char* name = mj_id2name(m, type, id);
    return (name && name[0]) ? name : "(" + std::string(kind) + " " + std::to_string(id) + ")";
}

bool contains_case_insensitive(const std::string& text, const char* pattern)
{
    auto lower = [](unsigned char c) { return static_cast<char>(std::tolower(c)); };
    std::string a(text), b(pattern);
    std::transform(a.begin(), a.end(), a.begin(), lower);
    std::transform(b.begin(), b.end(), b.begin(), lower);
    return a.find(b) != std::string::npos;
}

bool has_free_joint(const mjModel* m, const int& body)
{
    for (int j = m->body_jntadr[body]; j >= 0 && j < m->body_jntadr[body] + m->body_jntnum[body]; j++)
        if (m->jnt_type[j] == mjJNT_FREE)
            return true;
    return false;
}

bool has_single_dof(const mjModel* m, const int& joint)
{
    return m->jnt_type[joint] == mjJNT_HINGE || m->jnt_type[joint] == mjJNT_SLIDE;
}

struct Limb
{
    int body = 0;  // the first body of the chain, which names the limb
    std::vector<int> joints;
};

struct Robot
{
    int root = 0;  // the body attached to the world, which names the robot
    std::vector<Limb> limbs;
};

/**
 * @brief joints_by_robot splits the hinge and slide joints into robots (the subtrees attached to
 *        the world) and, in each robot, into limbs: the chains of the kinematic tree between the
 *        bodies where it branches into two or more chains with joints.
 */
std::vector<Robot> joints_by_robot(const mjModel* m)
{
    // MuJoCo lists the parents before their children
    std::vector<int> subtree_joints(m->nbody, 0);
    for (int j = 0; j < m->njnt; j++)
        if (has_single_dof(m, j))
            subtree_joints[m->jnt_bodyid[j]]++;
    std::vector<int> branches(m->nbody, 0);
    for (int b = m->nbody - 1; b > 0; b--)
    {
        subtree_joints[m->body_parentid[b]] += subtree_joints[b];
        if (subtree_joints[b] > 0)
            branches[m->body_parentid[b]]++;
    }
    std::vector<int> chain(m->nbody, 0);
    for (int b = 1; b < m->nbody; b++)
    {
        const int parent = m->body_parentid[b];
        chain[b] = (parent == 0 || branches[parent] > 1) ? b : chain[parent];
    }

    std::vector<Robot> robots;
    for (int j = 0; j < m->njnt; j++)
    {
        if (!has_single_dof(m, j))
            continue;
        const int b = m->jnt_bodyid[j];
        auto robot = std::find_if(robots.begin(), robots.end(),
                                  [&](const Robot& r) { return r.root == m->body_rootid[b]; });
        if (robot == robots.end())
            robot = robots.insert(robots.end(), Robot{m->body_rootid[b], {}});
        auto limb = std::find_if(robot->limbs.begin(), robot->limbs.end(),
                                 [&](const Limb& l) { return l.body == chain[b]; });
        if (limb == robot->limbs.end())
            limb = robot->limbs.insert(robot->limbs.end(), Limb{chain[b], {}});
        limb->joints.push_back(j);
    }
    return robots;
}

/**
 * @brief object_body returns the body that an object of the Scene panel is on, or -1 if it has none.
 */
int object_body(const mjModel* m, const int& type, const int& id)
{
    switch (type)
    {
    case mjOBJ_BODY:
    case mjOBJ_XBODY:  return id;
    case mjOBJ_JOINT:  return m->jnt_bodyid[id];
    case mjOBJ_SITE:   return m->site_bodyid[id];
    case mjOBJ_CAMERA: return m->cam_bodyid[id];
    case mjOBJ_LIGHT:  return m->light_bodyid[id];
    case mjOBJ_GEOM:   return m->geom_bodyid[id];
    case mjOBJ_SENSOR: return m->sensor_objid[id] >= 0 && m->sensor_objtype[id] != mjOBJ_SENSOR
                              ? object_body(m, m->sensor_objtype[id], m->sensor_objid[id]) : -1;
    case mjOBJ_ACTUATOR:
        return m->actuator_trntype[id] == mjTRN_JOINT || m->actuator_trntype[id] == mjTRN_JOINTINPARENT
               ? m->jnt_bodyid[m->actuator_trnid[2 * id]] : -1;
    default:           return -1;  // e.g., a tendon
    }
}

int object_count(const mjModel* m, const int& type)
{
    switch (type)
    {
    case mjOBJ_BODY:   return m->nbody;
    case mjOBJ_JOINT:  return m->njnt;
    case mjOBJ_SITE:   return m->nsite;
    case mjOBJ_CAMERA: return m->ncam;
    case mjOBJ_LIGHT:  return m->nlight;
    case mjOBJ_GEOM:   return m->ngeom;
    case mjOBJ_SENSOR: return m->nsensor;
    default:           return 0;
    }
}

/**
 * @brief sensor_robot returns the robot of a sensor: the root of the body of its object (a site,
 *        body, joint, ...), or 0 if it is in the world.
 */
int sensor_robot(const mjModel* m, const int& sensor)
{
    const int id = m->sensor_objid[sensor];
    if (id < 0)
        return 0;
    int body = 0;
    switch (m->sensor_objtype[sensor])
    {
    case mjOBJ_BODY:
    case mjOBJ_XBODY:  body = id; break;
    case mjOBJ_SITE:   body = m->site_bodyid[id]; break;
    case mjOBJ_JOINT:  body = m->jnt_bodyid[id]; break;
    case mjOBJ_GEOM:   body = m->geom_bodyid[id]; break;
    case mjOBJ_CAMERA: body = m->cam_bodyid[id]; break;
    case mjOBJ_ACTUATOR:
        if (m->actuator_trntype[id] == mjTRN_JOINT || m->actuator_trntype[id] == mjTRN_JOINTINPARENT)
            body = m->jnt_bodyid[m->actuator_trnid[2 * id]];
        break;
    default: break;
    }
    return m->body_rootid[body];
}

std::string home_folder()
{
#ifdef _WIN32
    const char* home = std::getenv("USERPROFILE");
#else
    const char* home = std::getenv("HOME");
#endif
    return home ? home : "";
}

/// The folder as it is usually written: ~/models
std::string short_folder(const std::string& folder)
{
    const std::string home = home_folder();
    if (home.size() > 1 && folder.rfind(home, 0) == 0
        && (folder.size() == home.size() || folder[home.size()] == '/' || folder[home.size()] == '\\'))
        return "~" + folder.substr(home.size());
    return folder;
}

std::string lower_case(std::string text)
{
    for (char& c : text)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return text;
}

/**
 * @brief can_open checks whether a file has the extension of the models, or that of the recordings of a simulation.
 */
bool can_open(const std::filesystem::path& file)
{
    std::string extension = file.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](const unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return extension == ".xml" || extension == ".mjrec";
}

bool is_model(const std::filesystem::path& file)
{
    return can_open(file) && lower_case(file.extension().string()) == ".xml";
}

bool is_mesh(const std::filesystem::path& file)
{
    const std::string extension = lower_case(file.extension().string());
    return extension == ".stl" || extension == ".obj" || extension == ".msh";
}

bool is_image(const std::filesystem::path& file)
{
    return lower_case(file.extension().string()) == ".png";  // the only format of MuJoCo
}

bool is_font(const std::filesystem::path& file)
{
    const std::string extension = lower_case(file.extension().string());
    return extension == ".ttf" || extension == ".otf";
}

/**
 * @brief is_saving whether the dialog is to write a model, and not to choose one.
 */
template <typename Action>
bool is_saving(const Action& action)
{
    return action == Action::SAVE || action == Action::SAVE_ROBOT;
}

/**
 * @brief is_shown whether the dialog shows a file, for each of its uses.
 */
template <typename Action>
bool is_shown(const Action& action, const std::filesystem::path& file)
{
    return action == Action::LIBRARY_FOLDER ? false : action == Action::PLUGIN ? is_plugin_file(file) : action == Action::TEXTURE ? is_image(file) : action == Action::ADD_MESH ? is_mesh(file)
           : action == Action::FONT ? is_font(file)
           : action == Action::OPEN ? can_open(file) : is_model(file);
}

/**
 * @brief name_of_model is the name of a file, or that of its folder for the files scene.xml, etc. of many robots. That of an
 *        environment has no prefix, as when it is an asset.
 */
std::string name_of_model(const std::filesystem::path& file)
{
    const std::string name = file.stem().string(), folder = file.parent_path().filename().string();
    return (name.rfind("scene", 0) == 0 || name == "robot" || name == "model") && !folder.empty() ? folder
           : without_environment_prefix(name);
}

/**
 * @brief read_mesh_box reads the box around a mesh, in the frame and the units of its file.
 * @throws std::runtime_error If it is not valid, with MuJoCo's message
 */
void read_mesh_box(const std::string& file, mjtNum low[3], mjtNum high[3])
{
    const std::unique_ptr<mjSpec, void (*)(mjSpec*)> spec(mj_makeSpec(), mj_deleteSpec);
    mjsMesh* mesh = mjs_addMesh(spec.get(), nullptr);
    mjs_setName(mesh->element, "mesh");
    mjs_setString(mesh->file, std::filesystem::absolute(file).string().c_str());
    // Without the convex hull nor the volume, which are slower
    mesh->inertia = mjMESH_INERTIA_SHELL;
    mjsGeom* geom = mjs_addGeom(mjs_findBody(spec.get(), "world"), nullptr);
    geom->type = mjGEOM_MESH;
    geom->contype = geom->conaffinity = 0;
    mjs_setString(geom->meshname, "mesh");
    const std::unique_ptr<mjModel, void (*)(mjModel*)> m(mj_compile(spec.get(), nullptr), mj_deleteModel);
    if (!m)
        throw std::runtime_error(mjs_getError(spec.get()));
    for (int v = 0; v < m->nmeshvert; v++)
    {
        // MuJoCo moves the vertices to the center of the mesh
        const mjtNum vertex[3] = {m->mesh_vert[3 * v], m->mesh_vert[3 * v + 1], m->mesh_vert[3 * v + 2]};
        mjtNum p[3];
        mju_rotVecQuat(p, vertex, m->mesh_quat);
        mju_addTo3(p, m->mesh_pos);
        for (int k = 0; k < 3; k++)
        {
            low[k] = v == 0 ? p[k] : std::min(low[k], p[k]);
            high[k] = v == 0 ? p[k] : std::max(high[k], p[k]);
        }
    }
}

constexpr float OBJECT_COLOR[4] = {0.75f, 0.75f, 0.78f, 1.0f};  // of those that are added

// The units of the files of meshes, which do not say theirs
constexpr struct { const char* name; double scale; } MESH_UNITS[] = {
    {"Meters", 1}, {"Centimeters", 0.01}, {"Millimeters", 0.001}, {"Inches", 0.0254}};

enum class Icon { PLAY, PAUSE, STEP, RESET, SAVE_STATE, RESTORE_STATE, SELECT, MOVE, ROTATE, SCALE, WORLD_AXES, LOCAL_AXES, FIT, SCREENSHOT, RECORD, STOP_RECORDING,
                  BACK, FORWARD, UP, STAR, STAR_ON, EYE, EYE_CLOSED, VIEW_WIREFRAME, VIEW_NORMAL, VIEW_DYNAMIC, VIEW_COLLISION, VIEW_REALISTIC,
                  CAMERA_ZOOM, CAMERA_MOVE, CAMERA_ROTATE, PERSPECTIVE, ORTHOGRAPHIC, CAMERA_VIEW, OBJECTS, SENSORS, JOINTS, RULER };

constexpr float ICON_BUTTON_WIDTH = 1.4f;  // of its height
constexpr float LARGE_TOOLS = 1.35f;       // the size of the large buttons of the bars of the 3D view

void draw_star(const ImVec2& center, const float& radius, const ImU32& col, const bool& filled)
{
    ImVec2 points[10];
    for (int i = 0; i < 10; i++)
    {
        const float angle = IM_PI * (0.2f * static_cast<float>(i) - 0.5f);
        points[i] = center + ImVec2(std::cos(angle), std::sin(angle)) * (i % 2 == 0 ? radius : 0.45f * radius);
    }
    if (filled)
        ImGui::GetWindowDrawList()->AddConcavePolyFilled(points, 10, col);
    else
        ImGui::GetWindowDrawList()->AddPolyline(points, 10, col, std::max(1.0f, 0.13f * radius), ImDrawFlags_Closed);
}

// From corner to corner, with its marks
void draw_ruler(ImDrawList* draw, const ImVec2& c, const float& r, const ImU32& col, const ImU32& marks)
{
    const float t = std::max(1.0f, 0.18f * r);
    const ImVec2 along = ImVec2(0.7071f, -0.7071f) * r, side = ImVec2(0.7071f, 0.7071f) * r;
    const ImVec2 corners[4] = {c - 1.2f * along - 0.45f * side, c + 1.2f * along - 0.45f * side,
                               c + 1.2f * along + 0.45f * side, c - 1.2f * along + 0.45f * side};
    draw->AddPolyline(corners, 4, col, t, ImDrawFlags_Closed);
    for (const float& mark : {-0.6f, 0.0f, 0.6f})
        draw->AddLine(c + mark * along - 0.45f * side, c + mark * along + (mark == 0 ? 0.1f : -0.1f) * side, marks, t);
}

// A convex polygon with round corners, whose centers are these points, clockwise
void fill_rounded(ImDrawList* draw, const std::vector<ImVec2>& centers, const float& radius, const ImU32& col)
{
    const std::size_t n = centers.size();
    const auto normal = [&](const std::size_t& i) {  // the angle of what is outside of the side that starts in a point
        const ImVec2 side = centers[(i + 1) % n] - centers[i];
        return std::atan2(-side.x, side.y);
    };
    for (std::size_t i = 0; i < n; i++)
    {
        const float from = normal((i + n - 1) % n);
        float to = normal(i);
        if (to < from)
            to += 2 * IM_PI;
        draw->PathArcTo(centers[i], radius, from, to, 6);
    }
    draw->PathFillConvex(col);
}

/**
 * @brief icon_button draws a button with a vector icon (the font has no icons).
 * @param size Of its height, with respect to that of the other widgets.
 */
bool icon_button(const char* id, const Icon& icon, const char* tooltip, const bool& enabled = true,
                 const bool& selected = false, const float& size = 1)
{
    const float h = size * ImGui::GetFrameHeight();
    ImGui::BeginDisabled(!enabled);
    const bool pressed = ImGui::InvisibleButton(id, ImVec2(ICON_BUTTON_WIDTH * h, h));
    const bool hovered = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
    ImGui::EndDisabled();

    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImVec2 a = ImGui::GetItemRectMin();
    const ImVec2 b = ImGui::GetItemRectMax();
    if (selected)
        draw->AddRectFilled(a, b, ImGui::GetColorU32(ImGuiCol_Header), ImGui::GetStyle().FrameRounding);
    else if (hovered && enabled)
        draw->AddRectFilled(a, b, ImGui::GetColorU32(ImGui::IsItemActive() ? ImGuiCol_ButtonActive
                                                                           : ImGuiCol_ButtonHovered),
                            ImGui::GetStyle().FrameRounding);
    const ImU32 col = ImGui::GetColorU32(enabled ? ImGuiCol_Text : ImGuiCol_TextDisabled);
    const ImU32 yellow = enabled ? ImGui::GetColorU32(color(SELECTION)) : col;
    const ImU32 red = enabled ? TOOL_AXIS_COLORS[0] : col, green = enabled ? TOOL_AXIS_COLORS[1] : col, blue = enabled ? TOOL_AXIS_COLORS[2] : col;
    const ImU32 dark = ImGui::GetColorU32(color(BACKGROUND));  // of what is drawn over a filled shape
    const ImVec2 c = (a + b) * 0.5f;
    const float r = h * 0.26f;
    switch (icon)
    {
    case Icon::PLAY:
        fill_rounded(draw, {c + ImVec2(-0.6f, -0.85f) * r, c + ImVec2(0.95f, 0) * r, c + ImVec2(-0.6f, 0.85f) * r}, 0.3f * r, green);
        break;
    case Icon::PAUSE:
        for (const float x : {-0.55f, 0.55f})
            draw->AddRectFilled(c + ImVec2(x - 0.32f, -1.1f) * r, c + ImVec2(x + 0.32f, 1.1f) * r, yellow, 0.22f * r);
        break;
    case Icon::STEP:
        fill_rounded(draw, {c + ImVec2(-0.95f, -0.8f) * r, c + ImVec2(0.3f, 0) * r, c + ImVec2(-0.95f, 0.8f) * r}, 0.27f * r, green);
        draw->AddRectFilled(c + ImVec2(0.8f, -1.07f) * r, c + ImVec2(1.27f, 1.07f) * r, col, 0.2f * r);
        break;
    case Icon::RESET:  // an arrow that goes back to the start
    {
        const float radius = 0.95f * r, tip_angle = -0.75f * IM_PI;
        draw->PathArcTo(c, radius, tip_angle + 0.12f * IM_PI, tip_angle + 1.68f * IM_PI, 28);
        draw->PathStroke(blue, std::max(1.5f, 0.3f * r));
        const ImVec2 out(std::cos(tip_angle), std::sin(tip_angle)), back(-out.y, out.x), middle = c + out * radius;
        fill_rounded(draw, {middle - back * (0.38f * r), middle + out * (0.48f * r) + back * (0.38f * r), middle - out * (0.48f * r) + back * (0.38f * r)},
                     0.12f * r, blue);
        break;
    }
    case Icon::SAVE_STATE:     // a bookmark with a plus
    case Icon::RESTORE_STATE:  // one with an arrow that goes back to it
    {
        const bool restore = icon == Icon::RESTORE_STATE;
        const ImVec2 middle = c + ImVec2(restore ? 0.5f * r : 0, 0);
        draw->AddRectFilled(middle + ImVec2(-0.8f, -1.2f) * r, middle + ImVec2(0.8f, 0.3f) * r, yellow, 0.25f * r, ImDrawFlags_RoundTop);
        const ImVec2 tail[5] = {middle + ImVec2(-0.8f, 0.25f) * r, middle + ImVec2(0.8f, 0.25f) * r, middle + ImVec2(0.8f, 1.25f) * r,
                                middle + ImVec2(0, 0.62f) * r, middle + ImVec2(-0.8f, 1.25f) * r};
        draw->AddConcavePolyFilled(tail, 5, yellow);
        const float t = std::max(1.5f, 0.24f * r);
        if (restore)
        {
            const float y = -0.3f * r;
            draw->AddLine(c + ImVec2(-0.9f * r, y), middle + ImVec2(0.4f * r, y), dark, 2.6f * t);
            draw->AddLine(c + ImVec2(-0.9f * r, y), middle + ImVec2(0.4f * r, y), col, t);
            fill_rounded(draw, {c + ImVec2(-1.35f * r, y), c + ImVec2(-0.75f * r, y - 0.42f * r), c + ImVec2(-0.75f * r, y + 0.42f * r)}, 0.1f * r, col);
        }
        else
        {
            const ImVec2 plus = middle + ImVec2(0, -0.32f * r);
            draw->AddLine(plus - ImVec2(0.42f * r, 0), plus + ImVec2(0.42f * r, 0), dark, t);
            draw->AddLine(plus - ImVec2(0, 0.42f * r), plus + ImVec2(0, 0.42f * r), dark, t);
        }
        break;
    }
    case Icon::SELECT:  // a mouse pointer in a dashed frame
    {
        ImVec2 points[7] = {ImVec2(0.75f, 0.15f), ImVec2(0.1f, 0.15f),   ImVec2(0.45f, 0.9f),   ImVec2(0.15f, 1.05f),
                            ImVec2(-0.2f, 0.3f),  ImVec2(-0.65f, 0.75f), ImVec2(-0.65f, -1.05f)};  // clockwise, or it is not filled well
        for (ImVec2& point : points)
            point = c + (point * 0.75f + ImVec2(0.08f, 0)) * r;
        draw->AddConcavePolyFilled(points, 7, col);
        const float t = std::max(1.0f, 0.17f * r), side = 1.25f * r;
        for (const auto& [from, to] : {std::pair(-1.0f, -0.6f), std::pair(-0.2f, 0.2f), std::pair(0.6f, 1.0f)})
            for (const float border : {-side, side})
            {
                draw->AddLine(c + ImVec2(from * side, border), c + ImVec2(to * side, border), yellow, t);
                draw->AddLine(c + ImVec2(border, from * side), c + ImVec2(border, to * side), yellow, t);
            }
        break;
    }
    case Icon::MOVE:  // four arrows, along two axes
    {
        const float t = std::max(1.5f, 0.22f * r);
        draw->AddLine(c + ImVec2(-0.75f * r, 0), c + ImVec2(0.75f * r, 0), red, t);
        draw->AddLine(c + ImVec2(0, -0.75f * r), c + ImVec2(0, 0.75f * r), green, t);
        const float l = 1.15f * r, w = 0.38f * r, s = 0.62f * r;
        draw->AddTriangleFilled(c + ImVec2(l, 0), c + ImVec2(s, -w), c + ImVec2(s, w), red);
        draw->AddTriangleFilled(c + ImVec2(-l, 0), c + ImVec2(-s, w), c + ImVec2(-s, -w), red);
        draw->AddTriangleFilled(c + ImVec2(0, -l), c + ImVec2(w, -s), c + ImVec2(-w, -s), green);
        draw->AddTriangleFilled(c + ImVec2(0, l), c + ImVec2(-w, s), c + ImVec2(w, s), green);
        draw->AddCircleFilled(c, 0.22f * r, col);
        break;
    }
    case Icon::SCREENSHOT:  // a photo camera
    {
        const ImVec2 lens = c + ImVec2(0, 0.18f * r);
        draw->AddRectFilled(c + ImVec2(-0.6f, -1.1f) * r, c + ImVec2(0.6f, 0) * r, col, 0.25f * r);
        draw->AddRectFilled(c + ImVec2(-1.35f, -0.75f) * r, c + ImVec2(1.35f, 1.05f) * r, col, 0.3f * r);
        draw->AddCircleFilled(lens, 0.68f * r, dark);
        draw->AddCircleFilled(lens, 0.44f * r, blue);
        draw->AddCircleFilled(c + ImVec2(0.98f, -0.4f) * r, 0.15f * r, dark);
        break;
    }
    case Icon::RECORD:
        draw->AddCircle(c, 1.12f * r, col, 0, std::max(1.5f, 0.2f * r));
        draw->AddCircleFilled(c, 0.72f * r, enabled ? RECORDING : col);
        break;
    case Icon::STOP_RECORDING:
        draw->AddCircle(c, 1.12f * r, enabled ? RECORDING : col, 0, std::max(1.5f, 0.2f * r));
        draw->AddRectFilled(c - ImVec2(0.5f, 0.5f) * r, c + ImVec2(0.5f, 0.5f) * r, enabled ? RECORDING : col, 0.18f * r);
        break;
    case Icon::ROTATE:  // an orbit with an arrow
    {
        const float t = std::max(1.5f, 0.22f * r);
        draw->AddEllipse(c, ImVec2(1.2f * r, 0.65f * r), blue, 0.0f, 32, t);
        draw->AddCircleFilled(c, 0.22f * r, col);
        const ImVec2 tip = c + ImVec2(0.2f * r, 0.65f * r);
        draw->AddTriangleFilled(tip + ImVec2(0.35f * r, 0), tip + ImVec2(-0.15f * r, -0.32f * r),
                                tip + ImVec2(-0.15f * r, 0.32f * r), blue);
        break;
    }
    case Icon::SCALE:  // a small box that becomes a large one
    {
        const float t = std::max(1.5f, 0.2f * r);
        draw->AddRect(c + ImVec2(-r, -r), c + ImVec2(r, r), col, 0.0f, t, 0);
        draw->AddRectFilled(c + ImVec2(-r, 0.05f * r), c + ImVec2(-0.05f * r, r), col);
        const ImVec2 tip = c + ImVec2(0.6f * r, -0.6f * r);
        draw->AddLine(c + ImVec2(0.1f * r, -0.1f * r), tip, yellow, t);
        draw->AddTriangleFilled(tip, tip + ImVec2(-0.65f * r, 0), tip + ImVec2(0, 0.65f * r), yellow);
        break;
    }
    case Icon::WORLD_AXES:  // three axes, and a small W
    case Icon::LOCAL_AXES:  // the same ones, out of a cube, and a small L
    {
        const bool is_local = icon == Icon::LOCAL_AXES;
        const float t = std::max(1.5f, 0.18f * r), l = 1.35f * r;
        const ImVec2 origin = c + ImVec2(-0.45f * r, is_local ? 0.0f : 0.25f * r);
        for (const auto& [d, axis] : {std::pair(ImVec2(-0.87f, 0.5f), red), std::pair(ImVec2(0.87f, 0.5f), green), std::pair(ImVec2(0, -1), blue)})
        {
            const ImVec2 tip = origin + d * l, side(-d.y, d.x);
            draw->AddLine(origin + d * (is_local ? 0.65f * r : 0.0f), tip - d * (0.3f * r), axis, t);
            draw->AddTriangleFilled(tip, tip - d * (0.5f * r) + side * (0.32f * r), tip - d * (0.5f * r) - side * (0.32f * r), axis);
        }
        if (is_local)
        {
            ImVec2 hexagon[6];
            for (int k = 0; k < 6; k++)
                hexagon[k] = origin + ImVec2(std::sin(IM_PI * static_cast<float>(k) / 3), -std::cos(IM_PI * static_cast<float>(k) / 3)) * (0.7f * r);
            draw->AddConvexPolyFilled(hexagon, 6, col);
        }
        const float font_size = 0.7f * size * ImGui::GetFontSize();
        const char* letter = is_local ? "L" : "W";
        const float width = ImGui::GetFont()->CalcTextSizeA(font_size, FLT_MAX, 0, letter).x;
        draw->AddText(ImGui::GetFont(), font_size, ImVec2(b.x - width - 0.06f * h, a.y + 0.02f * h), col, letter);
        break;
    }
    case Icon::FIT:  // an object inside the corners of a frame
    {
        const float t = std::max(1.5f, 0.2f * r), l = 0.5f * r;
        for (const ImVec2& corner : {ImVec2(-r, -r), ImVec2(r, -r), ImVec2(r, r), ImVec2(-r, r)})
        {
            const ImVec2 line[3] = {c + corner + ImVec2(corner.x > 0 ? -l : l, 0), c + corner,
                                    c + corner + ImVec2(0, corner.y > 0 ? -l : l)};
            draw->AddPolyline(line, 3, yellow, t);
        }
        draw->AddCircleFilled(c, 0.42f * r, col);
        break;
    }
    case Icon::BACK:
    case Icon::FORWARD:
    case Icon::UP:  // an arrow
    {
        const float t = std::max(1.5f, 0.22f * r);
        const ImVec2 along = icon == Icon::BACK ? ImVec2(-r, 0) : (icon == Icon::FORWARD ? ImVec2(r, 0) : ImVec2(0, -r));
        const ImVec2 side(-along.y, along.x);
        const ImVec2 head[3] = {c + along * 0.1f + side * 0.75f, c + along * 0.9f, c + along * 0.1f - side * 0.75f};
        draw->AddLine(c - along * 0.9f, c + along * 0.85f, col, t);
        draw->AddPolyline(head, 3, col, t);
        break;
    }
    case Icon::STAR:
        draw_star(c, 1.2f * r, col, false);
        break;
    case Icon::STAR_ON:
        draw_star(c, 1.2f * r, ImGui::GetColorU32(color(SELECTION)), true);
        break;
    case Icon::EYE:
    case Icon::EYE_CLOSED:
    {
        const float t = std::max(1.0f, 0.16f * r);
        const ImVec2 corner(1.3f * r, 0);
        const ImU32 eye = icon == Icon::EYE ? col : ImGui::GetColorU32(ImGuiCol_TextDisabled);
        draw->AddBezierQuadratic(c - corner, c + ImVec2(0, 1.5f * r), c + corner, eye, t);
        if (icon == Icon::EYE)
        {
            draw->AddBezierQuadratic(c - corner, c - ImVec2(0, 1.5f * r), c + corner, eye, t);
            draw->AddCircleFilled(c, 0.38f * r, eye);
        }
        else  // its eyelashes
            for (const float x : {-0.75f, 0.0f, 0.75f})
                draw->AddLine(c + ImVec2(x * r, (0.75f - 0.45f * x * x) * r), c + ImVec2(1.3f * x * r, (1.25f - 0.45f * x * x) * r), eye, t);
        break;
    }
    case Icon::VIEW_WIREFRAME:  // a globe
    {
        const float t = std::max(1.0f, 0.16f * r);
        draw->AddCircle(c, 1.15f * r, col, 0, t);
        draw->AddEllipse(c, ImVec2(0.5f * r, 1.15f * r), col, 0.0f, 0, t);
        draw->AddLine(c + ImVec2(-1.15f * r, 0), c + ImVec2(1.15f * r, 0), col, t);
        break;
    }
    case Icon::VIEW_NORMAL:  // a solid ball
        draw->AddCircleFilled(c, 1.15f * r, col);
        break;
    case Icon::VIEW_DYNAMIC:  // the symbol of the center of mass
        draw->AddCircle(c, 1.15f * r, col, 0, std::max(1.0f, 0.16f * r));
        for (const float start : {0.0f, IM_PI})
        {
            draw->PathLineTo(c);
            draw->PathArcTo(c, 1.15f * r, start, start + IM_PI * 0.5f);
            draw->PathFillConvex(col);
        }
        break;
    case Icon::VIEW_COLLISION:  // a ball in a box, which is what collides
    {
        const float t = std::max(1.0f, 0.16f * r);
        const ImVec2 low = c + ImVec2(-1.2f * r, -0.62f * r), high = c + ImVec2(0.62f * r, 1.2f * r);  // its front face
        const ImVec2 depth(0.58f * r, -0.58f * r);
        const ImVec2 top_right(high.x, low.y);
        const float* teal = COLLISION_COLOR;  // that of the geometries in this mode
        draw->AddCircleFilled(c, 0.88f * r, enabled ? ImGui::GetColorU32(ImVec4(teal[0], teal[1], teal[2], teal[3])) : col);
        draw->AddRect(low, high, col, 0.0f, t);
        const ImVec2 back[] = {low, low + depth, top_right + depth, high + depth, high};
        draw->AddPolyline(back, 5, col, t);
        draw->AddLine(top_right, top_right + depth, col, t);
        break;
    }
    case Icon::VIEW_REALISTIC:  // a shiny ball
        draw->AddCircle(c, 1.15f * r, col, 0, std::max(1.0f, 0.16f * r));
        draw->PathArcTo(c, 1.15f * r, -IM_PI * 0.15f, IM_PI * 0.85f);
        draw->PathArcTo(c - ImVec2(0.35f * r, 0.35f * r), 1.05f * r, IM_PI * 0.75f, -IM_PI * 0.05f);
        draw->PathFillConcave(col);
        draw->AddCircleFilled(c - ImVec2(0.4f * r, 0.4f * r), 0.22f * r, col);
        break;
    case Icon::CAMERA_ZOOM:  // a magnifier
    {
        const float t = std::max(1.0f, 0.2f * r);
        const ImVec2 lens = c - ImVec2(0.25f * r, 0.25f * r);
        draw->AddCircle(lens, 0.85f * r, col, 0, t);
        draw->AddLine(lens - ImVec2(0.4f * r, 0), lens + ImVec2(0.4f * r, 0), col, t);
        draw->AddLine(lens - ImVec2(0, 0.4f * r), lens + ImVec2(0, 0.4f * r), col, t);
        draw->AddLine(lens + ImVec2(0.65f * r, 0.65f * r), c + ImVec2(1.05f * r, 1.05f * r), col, 2 * t);
        break;
    }
    case Icon::CAMERA_MOVE:  // the hand of a capybara, as that of Cappy: a thumb and three short fingers. With the wrist, it is not a footprint
    {
        auto finger = [&](const float& x, const float& y, const float& tip_x, const float& tip_y, const float& radius) {
            draw->AddLine(c + ImVec2(x * r, y * r), c + ImVec2(tip_x * r, tip_y * r), col, 2 * radius * r);
            draw->AddCircleFilled(c + ImVec2(tip_x * r, tip_y * r), radius * r, col);
        };
        finger(-0.3f, 0.55f, -1.0f, 0.1f, 0.27f);  // the thumb
        finger(-0.3f, 0.1f, -0.5f, -0.68f, 0.27f);
        finger(0.1f, 0.0f, 0.12f, -0.9f, 0.28f);
        finger(0.5f, 0.15f, 0.74f, -0.6f, 0.26f);
        draw->AddEllipseFilled(c + ImVec2(0.08f * r, 0.4f * r), ImVec2(0.76f * r, 0.6f * r), col);
        draw->AddRectFilled(c + ImVec2(-0.34f * r, 0.5f * r), c + ImVec2(0.5f * r, 1.2f * r), col, 0.2f * r);
        break;
    }
    case Icon::CAMERA_ROTATE:  // two curved arrows around a point, as the cursor
    {
        const float t = std::max(1.5f, 0.22f * r);
        draw->AddCircleFilled(c, 0.22f * r, col);
        for (const float half : {0.0f, IM_PI})
        {
            const float end = half + IM_PI * 1.7f;
            draw->PathArcTo(c, 0.95f * r, half + IM_PI * 1.08f, end, 16);
            draw->PathStroke(col, t);
            const ImVec2 out(std::cos(end), std::sin(end)), along(-out.y, out.x), tip = c + out * (0.95f * r);
            draw->AddTriangleFilled(tip + along * (0.55f * r), tip - out * (0.42f * r), tip + out * (0.42f * r), col);
        }
        break;
    }
    case Icon::PERSPECTIVE:  // a grid that is seen so: its far side is shorter
    case Icon::ORTHOGRAPHIC:
    {
        const float t = std::max(1.0f, 0.16f * r), far = icon == Icon::PERSPECTIVE ? 0.5f * r : r, h = icon == Icon::PERSPECTIVE ? 0.75f * r : r;
        for (const float x : {-1.0f, -1.0f / 3, 1.0f / 3, 1.0f})
            draw->AddLine(c + ImVec2(x * far, -h), c + ImVec2(x * 1.15f * r, h), col, t);
        // The rows of a grid in perspective are nearer to each other when they are farther
        for (const float s : {0.0f, 1.0f / 3, 2.0f / 3, 1.0f})
        {
            const float y = s * far / (s * far + (1 - s) * 1.15f * r);  // from the near side to the far one
            const float half = 1.15f * r + (far - 1.15f * r) * (1 - y);
            draw->AddLine(c + ImVec2(-half, -h + 2 * h * y), c + ImVec2(half, -h + 2 * h * y), col, t);
        }
        break;
    }
    case Icon::OBJECTS:  // the ball of VIEW_NORMAL, with the lines of VIEW_WIREFRAME
    {
        const float t = std::max(1.0f, 0.18f * r);
        const ImU32 lines = ImGui::GetColorU32(color(BACKGROUND));
        draw->AddCircleFilled(c, 1.15f * r, col);
        draw->AddEllipse(c, ImVec2(0.5f * r, 1.15f * r), lines, 0.0f, 0, t);
        draw->AddLine(c + ImVec2(-1.15f * r, 0), c + ImVec2(1.15f * r, 0), lines, t);
        break;
    }
    case Icon::SENSORS:  // the waves of the Scene panel
    {
        const ImVec2 corner = c + ImVec2(-0.85f * r, 0.85f * r);
        draw->AddCircleFilled(corner, 0.3f * r, col);
        for (const float& radius : {1.0f, 1.75f})
        {
            draw->PathArcTo(corner, radius * r, -0.5f * IM_PI, 0);
            draw->PathStroke(col, std::max(1.0f, 0.24f * r));
        }
        break;
    }
    case Icon::JOINTS:  // an axis with an arrow around it
    {
        const float t = std::max(1.0f, 0.2f * r), end = 1.72f * IM_PI;
        const ImVec2 radius(1.1f * r, 0.5f * r);
        draw->AddLine(c - ImVec2(0, 1.2f * r), c + ImVec2(0, 0.25f * r), col, t);
        draw->AddLine(c + ImVec2(0, 0.75f * r), c + ImVec2(0, 1.2f * r), col, t);
        draw->PathEllipticalArcTo(c, radius, 0.0f, -0.3f * IM_PI, 1.15f * IM_PI, 24);
        draw->PathStroke(col, t);
        const ImVec2 tip = c + ImVec2(radius.x * std::cos(end), radius.y * std::sin(end));
        draw->AddTriangleFilled(tip + ImVec2(-0.6f * r, -0.1f * r), tip + ImVec2(0.05f * r, -0.4f * r), tip + ImVec2(0.05f * r, 0.45f * r), col);
        break;
    }
    case Icon::RULER:
        draw_ruler(draw, c, r, enabled ? TOOL_RULER : col, col);
        break;
    case Icon::CAMERA_VIEW:  // as in the Scene panel
        draw->AddRectFilled(c + ImVec2(-1.15f * r, -0.68f * r), c + ImVec2(0.4f * r, 0.68f * r), col, 0.22f * r);
        draw->AddTriangleFilled(c + ImVec2(0.5f * r, 0), c + ImVec2(1.15f * r, -0.65f * r), c + ImVec2(1.15f * r, 0.65f * r), col);
        break;
    }
    if (hovered && tooltip)
        ImGui::SetTooltip("%s", tooltip);
    return pressed && enabled;
}

// DockSpace draws each tab with the colors saved by Begin() of its panel in the previous frame.
// Change only the label, leaving the text inside the panel alone.
void dock_tab_labels(ImGuiDockNode* node)
{
    if (!node)
        return;
    if (node->IsSplitNode())
    {
        for (ImGuiDockNode* child : node->ChildNodes)
            dock_tab_labels(child);
        return;
    }
    const ImGuiContext& context = *ImGui::GetCurrentContext();
    for (ImGuiWindow* panel : node->Windows)
    {
        const bool hovered = context.HoveredWindow == node->HostWindow && panel->DC.DockTabItemRect.Contains(context.IO.MousePos);
        const bool active = node->SelectedTabId == panel->TabId || hovered || context.ActiveId == panel->TabId;
        panel->DockStyle.Colors[ImGuiWindowDockStyleCol_Text] = ImGui::ColorConvertFloat4ToU32(color(active ? 0xEBEDF0 : 0xA1A7B0));
    }
}

// Only the section headers are grey. Lists and menus keep the blue of the selection.
bool property_header(const char* name)
{
    ImGui::PushStyleColor(ImGuiCol_Header, color(0x2B2D31));
    ImGui::PushStyleColor(ImGuiCol_HeaderHovered, color(0x36393F));
    ImGui::PushStyleColor(ImGuiCol_HeaderActive, color(0x3E4249));
    const bool open = ImGui::CollapsingHeader(name, ImGuiTreeNodeFlags_DefaultOpen);
    ImGui::PopStyleColor(3);
    return open;
}

// A wide color sample. The picker keeps the numeric fields and the original color.
bool material_color(float rgba[4])
{
    const ImGuiColorEditFlags flags = ImGuiColorEditFlags_AlphaBar | ImGuiColorEditFlags_AlphaPreviewHalf;
    ImGui::PushID("##color");
    ImVec4& original = ImGui::GetCurrentContext()->ColorPickerRef;
    const ImVec4 sample(rgba[0], rgba[1], rgba[2], rgba[3]);
    bool changed = false;
    if (ImGui::ColorButton("##sample", sample, flags, ImVec2(ImGui::CalcItemWidth(), ImGui::GetFrameHeight())))
    {
        original = sample;
        ImGui::OpenPopup("picker");
    }
    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* rgb = ImGui::AcceptDragDropPayload(IMGUI_PAYLOAD_TYPE_COLOR_3F))
        {
            std::copy_n(static_cast<const float*>(rgb->Data), 3, rgba);
            changed = true;
        }
        if (const ImGuiPayload* color = ImGui::AcceptDragDropPayload(IMGUI_PAYLOAD_TYPE_COLOR_4F))
        {
            std::copy_n(static_cast<const float*>(color->Data), 4, rgba);
            changed = true;
        }
        ImGui::EndDragDropTarget();
    }
    ImGui::OpenPopupOnItemClick("context", ImGuiPopupFlags_MouseButtonRight);
    ImGui::ColorEditOptionsPopup(rgba, flags);
    if (ImGui::BeginPopup("picker"))
    {
        ImGui::SetNextItemWidth(12 * ImGui::GetFrameHeight());
        changed |= ImGui::ColorPicker4("##picker", rgba, flags | ImGuiColorEditFlags_DisplayMask_, &original.x);
        ImGui::EndPopup();
    }
    ImGui::PopID();
    return changed;
}

// Right-align actions in Properties, leaving space for a second button if they fit together.
float action_width(const char* text)
{
    return ImGui::CalcTextSize(text).x + 2 * ImGui::GetStyle().FramePadding.x;
}

bool property_button(const char* text, const float& extra = 0)
{
    const float width = action_width(text);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.0f, ImGui::GetContentRegionAvail().x - width - extra));
    return ImGui::Button(text);
}

// The same axis tag for editable and read-only values. Keep the letter as well as the color.
void axis_tag(const ImVec2& p, const float& width, const char* name, const ImU32& axis)
{
    const float h = ImGui::GetFrameHeight();
    const float stripe = std::max(1.0f, std::round(0.10f * h));
    const ImVec2 size = ImGui::CalcTextSize(name);
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(p, p + ImVec2(stripe, h), axis, ImGui::GetStyle().FrameRounding, ImDrawFlags_RoundLeft);
    draw->AddText(p + ImVec2((width + stripe - size.x) * 0.5f, (h - size.y) * 0.5f), ImGui::GetColorU32(ImGuiCol_Text), name);
}

/**
 * @brief vector_row shows a labeled row of read-only values, each with a colored axis tag.
 */
void vector_row(const char* label, const mjtNum* values, const int& n, const char* const* names,
                const ImU32* colors)
{
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    const float label_width = ImGui::GetFontSize() * 6.0f;
    ImGui::SameLine(label_width);
    const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
    const float width = std::max(10.0f, (ImGui::GetContentRegionAvail().x - spacing * (n - 1)) / n);
    const float h = ImGui::GetFrameHeight();
    const float rounding = ImGui::GetStyle().FrameRounding;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    for (int i = 0; i < n; i++)
    {
        if (i > 0)
            ImGui::SameLine(0, spacing);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float tag = h * 0.9f;
        draw->AddRectFilled(p, p + ImVec2(width, h), ImGui::GetColorU32(ImGuiCol_FrameBg), rounding);
        axis_tag(p, tag, names[i], colors[i]);
        char text[32];
        std::snprintf(text, sizeof(text), "%.4f", values[i]);
        const ImVec2 text_size = ImGui::CalcTextSize(text);
        draw->PushClipRect(p + ImVec2(tag, 0), p + ImVec2(width, h), true);
        draw->AddText(p + ImVec2(tag + std::max(0.0f, (width - tag - text_size.x) * 0.5f), (h - text_size.y) * 0.5f),
                      ImGui::GetColorU32(ImGuiCol_Text), text);
        draw->PopClipRect();
        ImGui::Dummy(ImVec2(width, h));
    }
}

//--------------------------------------------------------------------------------------------------
// Matrices for ImGuizmo: 4x4, column-major (OpenGL)
//--------------------------------------------------------------------------------------------------

/**
 * @brief camera_matrices computes the view and projection matrices of the camera of the 3D view,
 *        as mjr_render() sets them.
 */
void camera_matrices(const mjvGLCamera& camera, const float& aspect_ratio, float view[16], float projection[16])
{
    const float* f = camera.forward;
    const float* u = camera.up;
    const float* p = camera.pos;
    const float r[3] = {f[1] * u[2] - f[2] * u[1], f[2] * u[0] - f[0] * u[2], f[0] * u[1] - f[1] * u[0]};
    auto dot = [](const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    const float v[16] = {r[0], u[0], -f[0], 0,
                         r[1], u[1], -f[1], 0,
                         r[2], u[2], -f[2], 0,
                         -dot(r, p), -dot(u, p), dot(f, p), 1};
    std::copy(v, v + 16, view);

    // mjr_render() matches the width of the frustum to the aspect ratio of the viewport
    const float half_width = camera.frustum_width ? camera.frustum_width
                                                  : 0.5f * aspect_ratio * (camera.frustum_top - camera.frustum_bottom);
    const float l = camera.frustum_center - half_width, rt = camera.frustum_center + half_width;
    const float b = camera.frustum_bottom, t = camera.frustum_top;
    const float n = camera.frustum_near, fr = camera.frustum_far;
    std::fill(projection, projection + 16, 0.0f);
    if (camera.orthographic)
    {
        projection[0] = 2 / (rt - l);
        projection[5] = 2 / (t - b);
        projection[10] = -2 / (fr - n);
        projection[12] = -(rt + l) / (rt - l);
        projection[13] = -(t + b) / (t - b);
        projection[14] = -(fr + n) / (fr - n);
        projection[15] = 1;
    }
    else
    {
        projection[0] = 2 * n / (rt - l);
        projection[5] = 2 * n / (t - b);
        projection[8] = (rt + l) / (rt - l);
        projection[9] = (t + b) / (t - b);
        projection[10] = -(fr + n) / (fr - n);
        projection[11] = -1;
        projection[14] = -2 * fr * n / (fr - n);
    }
}

void pose_to_matrix(const mjtNum pos[3], const mjtNum quat[4], float matrix[16])
{
    mjtNum rotation[9];  // row-major
    mju_quat2Mat(rotation, quat);
    for (int row = 0; row < 3; row++)
    {
        for (int col = 0; col < 3; col++)
            matrix[4 * col + row] = static_cast<float>(rotation[3 * row + col]);
        matrix[12 + row] = static_cast<float>(pos[row]);
        matrix[4 * row + 3] = 0;
    }
    matrix[15] = 1;
}

void matrix_to_pose(const float matrix[16], mjtNum pos[3], mjtNum quat[4])
{
    mjtNum rotation[9];
    for (int row = 0; row < 3; row++)
    {
        for (int col = 0; col < 3; col++)
            rotation[3 * row + col] = matrix[4 * col + row];
        pos[row] = matrix[12 + row];
    }
    mju_mat2Quat(quat, rotation);
    mju_normalize4(quat);
}

//--------------------------------------------------------------------------------------------------
// Euler angles: XYZ about the fixed world axes (first X, then Y, then Z: R = Rz*Ry*Rx), in degrees.
// The convention of Blender's and Omniverse's default, and of ROS's roll, pitch and yaw.
//--------------------------------------------------------------------------------------------------

void quat_to_euler_xyz(const mjtNum q[4], mjtNum euler[3])
{
    const mjtNum w = q[0], x = q[1], y = q[2], z = q[3];
    const mjtNum degrees = 180.0 / mjPI;
    euler[0] = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * degrees;
    euler[1] = std::asin(std::clamp(2 * (w * y - z * x), -1.0, 1.0)) * degrees;
    euler[2] = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * degrees;
}

void euler_xyz_to_quat(const mjtNum euler[3], mjtNum q[4])
{
    const mjtNum radians = mjPI / 180.0;
    mjtNum qx[4] = {std::cos(0.5 * euler[0] * radians), std::sin(0.5 * euler[0] * radians), 0, 0};
    mjtNum qy[4] = {std::cos(0.5 * euler[1] * radians), 0, std::sin(0.5 * euler[1] * radians), 0};
    mjtNum qz[4] = {std::cos(0.5 * euler[2] * radians), 0, 0, std::sin(0.5 * euler[2] * radians)};
    mjtNum qzy[4];
    mju_mulQuat(qzy, qz, qy);
    mju_mulQuat(q, qzy, qx);
}

// Whether two unit quaternions are the same orientation (q and -q are)
bool same_orientation(const mjtNum a[4], const mjtNum b[4])
{
    const mjtNum dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    return std::abs(dot) > 1 - 1e-9;
}

/**
 * @brief edit_row shows a labeled row of editable values, each with a colored axis tag: drag a
 *        value, or double-click (Ctrl + click) it to type one.
 */
struct EditState
{
    bool edited = false;  // a value changed in this frame
    bool active = false;  // a value is being edited
};
void edit_row(const char* label, mjtNum* values, const int& n, const char* const* names, const ImU32* colors,
              const float& speed, const char* format, EditState& state)
{
    ImGui::PushID(label);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
    const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
    const float width = std::max(10.0f, (ImGui::GetContentRegionAvail().x - spacing * (n - 1)) / n);
    const float h = ImGui::GetFrameHeight();
    const float tag = h * 0.9f;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    for (int i = 0; i < n; i++)
    {
        if (i > 0)
            ImGui::SameLine(0, spacing);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float rounding = ImGui::GetStyle().FrameRounding;
        draw->AddRectFilled(p, p + ImVec2(tag + rounding, h), ImGui::GetColorU32(ImGuiCol_FrameBg), rounding, ImDrawFlags_RoundLeft);
        axis_tag(p, tag, names[i], colors[i]);
        ImGui::Dummy(ImVec2(tag, h));
        ImGui::SameLine(0, 0);
        ImGui::PushID(i);
        ImGui::SetNextItemWidth(std::max(10.0f, width - tag));
        ImGui::DragScalar("##value", ImGuiDataType_Double, &values[i], speed, nullptr, nullptr, format,
                          ImGuiSliderFlags_NoRoundToFormat);
        state.edited = state.edited || ImGui::IsItemEdited();
        state.active = state.active || ImGui::IsItemActive();
        ImGui::PopID();
    }
    ImGui::PopID();
}

/// Whether a plugin has settings, for the Plugins panel
template <typename Plugins>
bool has_settings(const Plugins& plugins)
{
    return std::any_of(plugins.begin(), plugins.end(), [](const auto& plugin) { return !plugin.settings.empty() || !plugin.items.empty(); });
}

/// Whether a body is on another one, or is that one
bool is_on(const mjModel* m, int b, const int& other)
{
    while (b > 0 && b != other)
        b = m->body_parentid[b];
    return b == other;
}

/// The joint of a body that an actuator can move, or -1
int actuated_joint(const mjModel* m, const int& b)
{
    for (int j = m->body_jntadr[b]; j >= 0 && j < m->body_jntadr[b] + m->body_jntnum[b]; j++)
        if (has_single_dof(m, j) && mj_id2name(m, mjOBJ_JOINT, j))
            return j;
    return -1;
}

/**
 * @brief joint_problem says why a joint cannot be added to a body, and what to do. It is empty if it can. The same for the next ones.
 * @param is_fixed The body is free, and is fixed first (see MujocoGui::_is_fixed_by_joint()).
 */
std::string joint_problem(const mjModel* m, const int& body, const bool& is_fixed)
{
    if (body <= 0)
        return "The world does not move: select a body first";
    if (!mj_id2name(m, mjOBJ_BODY, body))
        return "The body has no name in the model";
    if (has_free_joint(m, body) && !is_fixed)
        return "This body is free: it is not joined to anything.\nDrop it on the body that carries it, in the Scene panel";
    if (m->body_mocapid[body] >= 0)
        return "This body is kinematic: make it fixed first";
    return "";
}

const char* const FIXED_BY_JOINT = ".\nThe body is free: it is first fixed to the world, where it is now.\n"
                                   "To join it to another body, drop it on that one before, in the Scene panel";

std::string actuator_problem(const mjModel* m, const int& joint)
{
    return joint >= 0 && mj_id2name(m, mjOBJ_JOINT, joint) && has_single_dof(m, joint)
           ? "" : "An actuator moves a hinge or a slide joint: add one first, or select it";
}

std::string geometry_problem(const mjModel* m, const int& body)
{
    if (body <= 0)
        return "Select first the body that will have it.\nTo add a separate object to the world, see Object";
    return mj_id2name(m, mjOBJ_BODY, body) ? "" : "The body has no name in the model";
}

std::string connection_problem(const mjModel* m, const int& body)
{
    if (body <= 0)
        return "Select first one of the two bodies";
    return mj_id2name(m, mjOBJ_BODY, body) ? "" : "The body has no name in the model";
}

/**
 * @brief joint_frame returns the frame in which the anchor and the axis of a joint are given: that of its body, before this joint and the
 *        next ones of the same body move it, as mj_kinematics() does.
 */
void joint_frame(const mjModel* m, const MujocoGui::State& s, const int& joint, mjtNum pos[3], mjtNum quat[4])
{
    const int b = m->jnt_bodyid[joint], parent = m->body_parentid[b];
    mju_mulPose(pos, quat, s.xpos.data() + 3 * parent, s.xquat.data() + 4 * parent, m->body_pos + 3 * b, m->body_quat + 4 * b);
    move_by_joints(m, s.qpos.data(), b, joint, pos, quat);
}

/**
 * @brief scalar_row draws a label and a field to drag a non-negative value, or type it with a
 *        double-click, as edit_row().
 */
bool scalar_row(const char* label, double* value, const float& speed, const char* format)
{
    ImGui::PushID(label);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(label);
    ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
    ImGui::SetNextItemWidth(-FLT_MIN);
    const double low = 0.0, high = 1e6;
    const bool changed = ImGui::DragScalar("##value", ImGuiDataType_Double, value, speed, &low, &high, format,
                                           ImGuiSliderFlags_AlwaysClamp | ImGuiSliderFlags_NoRoundToFormat);
    ImGui::PopID();
    return changed;
}

// How many numbers give the size of a shape
int shape_sizes(const int& type)
{
    return type == mjGEOM_SPHERE ? 1 : type == mjGEOM_CAPSULE || type == mjGEOM_CYLINDER ? 2 : 3;
}

// Whether a body is an object, or a link of a robot, with only one geometry, which can be changed
bool is_object(const mjModel* m, const int& b)
{
    return b > 0 && m->body_geomnum[b] == 1;
}

// Whether it carries others. The bodies are in depth-first order
bool has_children(const mjModel* m, const int& b)
{
    return b + 1 < m->nbody && m->body_parentid[b + 1] == b;
}

/**
 * @brief drawn_color returns the color of a geometry as MuJoCo draws it: that of its material, unless it has its own one.
 */
const float* drawn_color(const mjModel* m, const int& g)
{
    const float* rgba = m->geom_rgba + 4 * g;
    const bool default_color = rgba[0] == 0.5f && rgba[1] == 0.5f && rgba[2] == 0.5f && rgba[3] == 1.0f;
    return default_color && m->geom_matid[g] >= 0 ? m->mat_rgba + 4 * m->geom_matid[g] : rgba;
}

// Keep a whole field as one item for its tooltip, including its label and units.
struct StatusText
{
    const char* text;
    ImU32 color;
    const char* reserve = nullptr;  // Room for digits so that the next field stays in place
};

void status_field(std::initializer_list<StatusText> parts)
{
    const float h = ImGui::GetFontSize();
    ImVec2 pos = ImGui::GetCursorScreenPos();
    const float start = pos.x;
    pos.y = std::floor(ImGui::GetWindowPos().y + (ImGui::GetWindowHeight() - h) * 0.5f);
    for (const StatusText& part : parts)
    {
        const float width = ImGui::CalcTextSize(part.text).x;
        if (part.reserve)
            pos.x += std::max(0.0f, ImGui::CalcTextSize(part.reserve).x - width);
        ImGui::GetWindowDrawList()->AddText(pos, part.color, part.text);
        pos.x += width;
    }
    ImGui::Dummy(ImVec2(pos.x - start, h));
}

void status_separator()
{
    const float h = ImGui::GetFontSize();
    const float x = ImGui::GetCursorScreenPos().x;
    const float y = ImGui::GetWindowPos().y + ImGui::GetWindowHeight() * 0.5f;
    ImGui::GetWindowDrawList()->AddLine(ImVec2(x, y - 0.32f * h), ImVec2(x, y + 0.32f * h),
                                        ImGui::GetColorU32(ImGuiCol_Border), ImGui::GetStyle().SeparatorTextBorderSize);
    ImGui::Dummy(ImVec2(1, h));
}

float status_badge_width(const char* text)
{
    return std::ceil(ImGui::CalcTextSize(text).x + 1.35f * ImGui::GetFontSize());
}

void status_badge(const char* text, const ImVec4& tint)
{
    const float h = ImGui::GetFontSize();
    const float width = status_badge_width(text);
    const float x = ImGui::GetCursorScreenPos().x;
    const float y = ImGui::GetWindowPos().y + ImGui::GetWindowHeight() * 0.5f;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(ImVec2(x, y - 0.59f * h), ImVec2(x + width, y + 0.59f * h),
                        ImGui::GetColorU32(ImVec4(tint.x, tint.y, tint.z, 0.14f)), 0.25f * h);
    draw->AddCircleFilled(ImVec2(x + 0.5f * h, y), 0.18f * h, ImGui::GetColorU32(tint));
    draw->AddText(ImVec2(x + h, std::floor(y - 0.5f * h)), ImGui::GetColorU32(ImGuiCol_Text), text);
    ImGui::Dummy(ImVec2(width, h));
}
}  // namespace


//--------------------------------------------------------------------------------------------------
// State
//--------------------------------------------------------------------------------------------------

void MujocoGui::State::copy(const mjModel* m, const mjData* d)
{
    time = d->time;
    qpos.assign(d->qpos, d->qpos + m->nq);
    qvel.assign(d->qvel, d->qvel + m->nv);
    xpos.assign(d->xpos, d->xpos + 3 * m->nbody);
    xquat.assign(d->xquat, d->xquat + 4 * m->nbody);
    sensordata.assign(d->sensordata, d->sensordata + m->nsensordata);
    joint_anchor.assign(d->xanchor, d->xanchor + 3 * m->njnt);
    joint_axis.assign(d->xaxis, d->xaxis + 3 * m->njnt);
    site_pos.assign(d->site_xpos, d->site_xpos + 3 * m->nsite);
    site_mat.assign(d->site_xmat, d->site_xmat + 9 * m->nsite);
    site_local_pos.assign(m->site_pos, m->site_pos + 3 * m->nsite);
    site_local_quat.assign(m->site_quat, m->site_quat + 4 * m->nsite);
    camera_local_pos.assign(m->cam_pos, m->cam_pos + 3 * m->ncam);
    camera_local_quat.assign(m->cam_quat, m->cam_quat + 4 * m->ncam);
    camera_pos.assign(d->cam_xpos, d->cam_xpos + 3 * m->ncam);
    camera_mat.assign(d->cam_xmat, d->cam_xmat + 9 * m->ncam);
    light_pos.assign(d->light_xpos, d->light_xpos + 3 * m->nlight);
    light_dir.assign(d->light_xdir, d->light_xdir + 3 * m->nlight);
    light_local_pos.assign(m->light_pos, m->light_pos + 3 * m->nlight);
    light_local_dir.assign(m->light_dir, m->light_dir + 3 * m->nlight);
    contacts = d->ncon;
    constraints = static_cast<int>(d->nefc);
    solver_iterations = 0;
    if (d->nefc > 0)
        for (int k = 0; k < std::clamp(d->nisland, 1, static_cast<int>(mjNISLAND)); k++)
            solver_iterations = std::max(solver_iterations, d->solver_niter[k]);
}

void MujocoGui::StepTimes::install_clock()
{
    // Once, before the simulations with a window step: MuJoCo reads mjcb_time at each step of any simulation
    static std::once_flag once;
    std::call_once(once, [] {
        if (!mjcb_time)
            mjcb_time = []() -> mjtNum {
                return std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
            };
    });
}

void MujocoGui::StepTimes::add(const double& step_us, const mjTimerStat* before, const mjTimerStat* after)
{
    steps++;
    total += step_us;
    total_squares += step_us*step_us;
    slowest = std::max(slowest, step_us);
    // Fractions of the step, since the clock given by the program can have other units
    auto duration = [&](const int& timer) { return std::max(0.0, after[timer].duration - before[timer].duration); };
    const double step = duration(mjTIMER_STEP);
    if (step <= 0)
        return;  // no clock
    const double us = step_us/step;
    collisions += us*duration(mjTIMER_POS_COLLISION);
    constraints += us*(duration(mjTIMER_POS_MAKE) + duration(mjTIMER_POS_PROJECT));
    solver += us*duration(mjTIMER_CONSTRAINT);
}

void MujocoGui::StepTimes::add(const StepTimes& other)
{
    steps += other.steps;
    total += other.total;
    total_squares += other.total_squares;
    collisions += other.collisions;
    constraints += other.constraints;
    solver += other.solver;
    slowest = std::max(slowest, other.slowest);
}

double MujocoGui::StepTimes::mean() const
{
    return steps > 0 ? total/steps : 0;
}

double MujocoGui::StepTimes::standard_deviation() const
{
    return steps > 1 ? std::sqrt(std::max(0.0, total_squares - total*total/steps)/(steps - 1)) : 0;
}


//--------------------------------------------------------------------------------------------------
// Construction
//--------------------------------------------------------------------------------------------------

MujocoGui::MujocoGui(const float& content_scale, MessageLog& messages, const FileHistory& file_history,
                     const RobotLibrary& robots)
    : content_scale_(content_scale > 0 ? content_scale : 1.0f),
      last_frame_(std::chrono::steady_clock::now()),
      messages_(messages),
      file_history_(file_history),
      robots_(robots)
{
    IMGUI_CHECKVERSION();
    ImGuiContext* previous = ImGui::GetCurrentContext();
    context_ = ImGui::CreateContext();
    ImGui::SetCurrentContext(context_);
    ImPlotContext* previous_plot = ImPlot::GetCurrentContext();
    plot_context_ = ImPlot::CreateContext();
    ImPlot::SetCurrentContext(plot_context_);

    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;  // the library writes no files: the layout starts as the default one
    io.LogFilename = nullptr;
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.ConfigWindowsMoveFromTitleBarOnly = true;
    io.BackendPlatformName = "mujoco_stage_glfw";

    ImFontConfig font;
    font.FontDataOwnedByAtlas = false;  // static data
    io.Fonts->AddFontFromMemoryTTF(const_cast<unsigned char*>(mujoco_stage_gui_font),
                                   static_cast<int>(mujoco_stage_gui_font_size), FONT_SIZE, &font);
    _apply_style();

    ImPlot::SetCurrentContext(previous_plot);
    ImGui::SetCurrentContext(previous);
}

MujocoGui::~MujocoGui()
{
    ImGui::SetCurrentContext(context_);
    if (renderer_initialized_)
    {
        std::lock_guard<std::mutex> lock(opengl_backend_mutex());
        ImGui_ImplOpenGL3_Shutdown();
        for (const auto& [name, window] : camera_windows_)
            if (window.texture)
                glDeleteTextures(1, &window.texture);
        for (const ViewCell& cell : view_cells_)
            if (cell.view.texture)
                glDeleteTextures(1, &cell.view.texture);
        for (const unsigned int& texture : unused_textures_)
            glDeleteTextures(1, &texture);
        for (const auto& [object, image] : library_images_)
            if (image.texture)
                glDeleteTextures(1, &image.texture);
    }
    ImPlot::DestroyContext(plot_context_);
    ImGui::DestroyContext(context_);
}

void MujocoGui::_apply_style()
{
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowPadding = ImVec2(10, 8);
    style.FramePadding = ImVec2(6, 4);
    style.ItemSpacing = ImVec2(8, 5);
    style.ItemInnerSpacing = ImVec2(5, 4);
    style.IndentSpacing = 14;
    style.ScrollbarSize = 11;
    style.GrabMinSize = 9;
    style.WindowBorderSize = 1;
    style.ChildBorderSize = 0;
    style.PopupBorderSize = 1;
    style.FrameBorderSize = 0;
    style.TabBorderSize = 0;
    style.TabBarOverlineSize = 2;
    style.TabMinWidthShrink = 40;  // the tabs of a narrow panel shrink to fit, instead of hiding some of them
    style.TabCloseButtonMinWidthSelected = 0;  // only under the mouse, to leave room for the name
    style.WindowRounding = 0;
    style.ChildRounding = 2;
    style.FrameRounding = 3;
    style.PopupRounding = 3;
    style.ScrollbarRounding = 6;
    style.GrabRounding = 2;
    style.TabRounding = 3;
    style.WindowTitleAlign = ImVec2(0.0f, 0.5f);
    style.WindowMenuButtonPosition = ImGuiDir_None;
    style.SeparatorTextBorderSize = 1;
    style.SeparatorTextPadding = ImVec2(0, 3);
    style.DockingSeparatorSize = 2;
    style.DockingNodeHasCloseButton = false;  // each tab has its own
    style.TreeLinesFlags = ImGuiTreeNodeFlags_DrawLinesToNodes;
    style.TreeLinesSize = 1;

    ImVec4* c = style.Colors;
    c[ImGuiCol_Text]                      = color(0xD5D8DC);
    c[ImGuiCol_TextDisabled]              = color(0x80858D);
    c[ImGuiCol_WindowBg]                  = color(BACKGROUND);
    c[ImGuiCol_ChildBg]                   = color(BACKGROUND, 0.0f);
    c[ImGuiCol_PopupBg]                   = color(0x26292E, 0.98f);
    c[ImGuiCol_Border]                    = color(0x33363C);
    c[ImGuiCol_BorderShadow]              = color(0x000000, 0.0f);
    c[ImGuiCol_FrameBg]                   = color(0x2A2D32);
    c[ImGuiCol_FrameBgHovered]            = color(0x32363C);
    c[ImGuiCol_FrameBgActive]             = color(0x393E45);
    c[ImGuiCol_TitleBg]                   = color(0x17181B);
    c[ImGuiCol_TitleBgActive]             = color(0x17181B);
    c[ImGuiCol_TitleBgCollapsed]          = color(0x17181B);
    c[ImGuiCol_MenuBarBg]                 = color(0x17181B);
    c[ImGuiCol_ScrollbarBg]               = color(BACKGROUND, 0.0f);
    c[ImGuiCol_ScrollbarGrab]             = color(0x3A3E45);
    c[ImGuiCol_ScrollbarGrabHovered]      = color(0x464B53);
    c[ImGuiCol_ScrollbarGrabActive]       = color(0x50565F);
    c[ImGuiCol_CheckMark]                 = color(ACCENT);
    c[ImGuiCol_SliderGrab]                = color(ACCENT, 0.8f);
    c[ImGuiCol_SliderGrabActive]          = color(ACCENT);
    c[ImGuiCol_Button]                    = color(0x2D3035);
    c[ImGuiCol_ButtonHovered]             = color(0x383C42);
    c[ImGuiCol_ButtonActive]              = color(0x2F5F86);
    c[ImGuiCol_Header]                    = color(0x2C4F70);
    c[ImGuiCol_HeaderHovered]             = color(0x2E3238);
    c[ImGuiCol_HeaderActive]              = color(0x33597E);
    c[ImGuiCol_Separator]                 = color(0x33363C);
    c[ImGuiCol_SeparatorHovered]          = color(ACCENT, 0.6f);
    c[ImGuiCol_SeparatorActive]           = color(ACCENT);
    c[ImGuiCol_ResizeGrip]                = color(0x3A3E45, 0.0f);
    c[ImGuiCol_ResizeGripHovered]         = color(ACCENT, 0.6f);
    c[ImGuiCol_ResizeGripActive]          = color(ACCENT);
    c[ImGuiCol_InputTextCursor]           = color(0xD5D8DC);
    c[ImGuiCol_Tab]                       = color(0x17181B);
    c[ImGuiCol_TabHovered]                = color(0x30343B);
    c[ImGuiCol_TabSelected]               = color(BACKGROUND);
    c[ImGuiCol_TabSelectedOverline]       = color(ACCENT);
    c[ImGuiCol_TabDimmed]                 = color(0x17181B);
    c[ImGuiCol_TabDimmedSelected]         = color(BACKGROUND);
    c[ImGuiCol_TabDimmedSelectedOverline] = color(0x52667A);
    c[ImGuiCol_DockingPreview]            = color(ACCENT, 0.45f);
    c[ImGuiCol_DockingEmptyBg]            = color(BACKGROUND);
    c[ImGuiCol_PlotLines]                 = color(ACCENT);
    c[ImGuiCol_PlotLinesHovered]          = color(0x7FC0F0);
    c[ImGuiCol_PlotHistogram]             = color(0x3A6E99);
    c[ImGuiCol_PlotHistogramHovered]      = color(ACCENT);
    c[ImGuiCol_TableHeaderBg]             = color(0x24272B);
    c[ImGuiCol_TableBorderStrong]         = color(0x33363C);
    c[ImGuiCol_TableBorderLight]          = color(0x2A2D32);
    c[ImGuiCol_TableRowBg]                = color(0x000000, 0.0f);
    c[ImGuiCol_TableRowBgAlt]             = color(0xFFFFFF, 0.025f);
    c[ImGuiCol_TextLink]                  = color(ACCENT);
    c[ImGuiCol_TextSelectedBg]            = color(ACCENT, 0.35f);
    c[ImGuiCol_TreeLines]                 = color(0x3A3E45);
    c[ImGuiCol_DragDropTarget]            = color(ACCENT);
    c[ImGuiCol_NavCursor]                 = color(ACCENT);
    c[ImGuiCol_ModalWindowDimBg]          = color(0x000000, 0.5f);

    // The plots: the first line is what is measured, and the second one, the command
    ImPlotStyle& plot = ImPlot::GetStyle();
    const ImVec4 lines[] = {color(ACCENT), color(SELECTION), color(0x5FBE6E), color(0xE0645C), color(0xB48AE0),
                            color(0x4FC9C4), color(0xE58AB8), color(0xC9C36A)};
    plot.Colormap = ImPlot::AddColormap("mujoco_stage", lines, IM_ARRAYSIZE(lines));
    plot.Colors[ImPlotCol_FrameBg] = color(BACKGROUND, 0.0f);
    plot.Colors[ImPlotCol_PlotBg] = color(0x2A2D32);
    plot.Colors[ImPlotCol_PlotBorder] = color(0x33363C);
    plot.Colors[ImPlotCol_LegendBg] = color(0x2A2D32, 0.7f);
    plot.Colors[ImPlotCol_LegendBorder] = color(0x000000, 0.0f);
    plot.Colors[ImPlotCol_AxisText] = color(0x9BA0A8);
    plot.PlotPadding = ImVec2(12, 2) * content_scale_;  // the last time fits
    plot.LabelPadding = ImVec2(4, 3) * content_scale_;
    plot.LegendPadding = ImVec2(4, 4) * content_scale_;
    plot.LegendInnerPadding = ImVec2(3, 2) * content_scale_;
    plot.LegendSpacing = ImVec2(6, 0) * content_scale_;
    plot.PlotMinSize = ImVec2(60, 40) * content_scale_;
    plot.MajorTickLen = plot.MinorTickLen = ImVec2(0, 0);

    // High-DPI displays: larger fonts and sizes
    style.ScaleAllSizes(content_scale_);
    style.FontScaleDpi = content_scale_;
    style.FontSizeBase = FONT_SIZE;
}


//--------------------------------------------------------------------------------------------------
// Main thread: events and requests
//--------------------------------------------------------------------------------------------------

void MujocoGui::_push(const Event& event)
{
    std::lock_guard<std::mutex> lock(events_mutex_);
    // The events are only dropped if no frame is drawn for a long time (e.g., the GUI is hidden)
    if (events_.size() > 4096)
        events_.clear();
    events_.push_back(event);
}

void MujocoGui::on_mouse_button(const int& button, const bool& down, const int& glfw_mods)
{
    _push({Event::Type::MOUSE_BUTTON, button, down ? 1 : 0, static_cast<double>(glfw_mods), 0});
}

void MujocoGui::on_mouse_move(const double& x, const double& y)
{
    _push({Event::Type::MOUSE_MOVE, 0, 0, x, y});
}

void MujocoGui::on_scroll(const double& dx, const double& dy)
{
    _push({Event::Type::SCROLL, 0, 0, dx, dy});
}

void MujocoGui::on_key(const int& glfw_key, const int& glfw_mods, const bool& down)
{
    _push({Event::Type::KEY, glfw_key, glfw_mods, down ? 1.0 : 0.0, 0});
}

void MujocoGui::on_char(const unsigned int& codepoint)
{
    _push({Event::Type::CHAR, static_cast<int>(codepoint), 0, 0, 0});
}

void MujocoGui::on_focus(const bool& focused)
{
    _push({Event::Type::FOCUS, focused ? 1 : 0, 0, 0, 0});
}

MujocoGui::Requests MujocoGui::take_requests()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    Requests requests = requests_;
    requests_ = Requests();
    return requests;
}

std::vector<MujocoGui::Call> MujocoGui::take_calls()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    return std::exchange(calls_, {});
}

void MujocoGui::_call(std::function<void(Simulator&)> run, const std::string& error)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    calls_.push_back({std::move(run), error});
}

void MujocoGui::_undo()
{
    _call([](Simulator& sim) { sim.undo(); }, "The change was not undone");
}

void MujocoGui::_redo()
{
    _call([](Simulator& sim) { sim.redo(); }, "The change was not redone");
}

MujocoGui::CaptureRequest MujocoGui::take_capture_request()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    const CaptureRequest request = capture_request_;
    capture_request_ = CaptureRequest();
    return request;
}

void MujocoGui::show_message(const std::string& text, const std::string& details, const bool& is_error)
{
    messages_.add(is_error ? MessageLog::MESSAGE::FAILURE : MessageLog::MESSAGE::INFO, text, details);
    std::lock_guard<std::mutex> lock(requests_mutex_);
    message_ = {text, details, is_error, std::chrono::steady_clock::now()};
}

void MujocoGui::_request_capture(const CaptureRequest::Action& action,
                                 const std::function<void(const std::string&)>& save)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    capture_request_ = {action, capture_only_view_, save};
    message_ = Message();  // of the previous one
}

MujocoGui::FileRequest MujocoGui::take_file_request()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    return std::exchange(file_request_, FileRequest());
}

void MujocoGui::set_document(const Document& document)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    document_ = document;
}

void MujocoGui::file_saved(const bool& saved)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    save_result_ = saved ? SaveResult::SAVED : SaveResult::FAILED;
}

void MujocoGui::ask_to_quit()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    quit_asked_ = true;
}

void MujocoGui::open_file(const std::string& file)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    file_to_open_ = file;
}

void MujocoGui::on_drop(const std::vector<std::string>& files)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    dropped_files_ = files;
}

void MujocoGui::_request_file(const FileRequest::Action& action, const std::string& file)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    file_request_ = {action, file, robot_to_save_};
    message_ = Message();  // of the previous one
}

void MujocoGui::_save_state()
{
    _call([this](Simulator& sim) {
        const Simulator::SimulationState state = sim.get_state();
        {
            std::lock_guard<std::mutex> lock(requests_mutex_);
            saved_state_ = state;
        }
        char text[64];
        std::snprintf(text, sizeof(text), "State saved at t = %.3f s", state.time());
        show_message(text, "Go back to it with F9, or in the Simulation menu", false);
    }, "The state was not saved");
}

void MujocoGui::_restore_state()
{
    if (const Simulator::SimulationState state = _saved_state(); !state.empty())
        _call([state](Simulator& sim) { sim.set_state(state); }, "The state was not restored");
}

Simulator::SimulationState MujocoGui::_saved_state()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    return saved_state_;
}

void MujocoGui::clear_saved_state()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    saved_state_ = Simulator::SimulationState();
}

MujocoGui::Document MujocoGui::_document()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    return document_;
}

std::vector<MujocoGui::SceneEdit> MujocoGui::take_scene_edits()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    return std::exchange(scene_edits_, {});
}

void MujocoGui::_request_edit(const SceneEdit& edit)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    scene_edits_.push_back(edit);
}

void MujocoGui::_request(const Requests& request)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    if (request.toggle_simulation)
        requests_.toggle_simulation = !requests_.toggle_simulation;
    if (request.step)
        requests_.step = true;
    if (request.reset)
    {
        requests_.reset = true;
        requests_.reset_keyframe = request.reset_keyframe;
    }
    if (request.replay_time)
        requests_.replay_time = request.replay_time;  // only the last one
}


//--------------------------------------------------------------------------------------------------
// Viewer thread: frames
//--------------------------------------------------------------------------------------------------

void MujocoGui::_process_events()
{
    std::vector<Event> events;
    {
        std::lock_guard<std::mutex> lock(events_mutex_);
        events.swap(events_);
    }
    ImGuiIO& io = ImGui::GetIO();
    for (const Event& e : events)
    {
        if (e.type != Event::Type::FOCUS)  // another window can take it
            last_input_ = ImGui::GetTime();
        switch (e.type)
        {
        case Event::Type::MOUSE_BUTTON:
            // The modifiers first: Ctrl + drag is the perturbation of a body
            add_modifiers(io, static_cast<int>(e.x));
            // GLFW and ImGui number the left, right and middle buttons alike
            if (e.a >= 0 && e.a < ImGuiMouseButton_COUNT)
                io.AddMouseButtonEvent(e.a, e.b != 0);
            break;
        case Event::Type::MOUSE_MOVE:
            io.AddMousePosEvent(static_cast<float>(e.x), static_cast<float>(e.y));
            break;
        case Event::Type::SCROLL:
            io.AddMouseWheelEvent(static_cast<float>(e.x), static_cast<float>(e.y));
            break;
        case Event::Type::KEY:
        {
            // X11 gives the modifiers before the key: a modifier key changes its own (as in
            // imgui_impl_glfw)
            int mods = e.b;
            const bool down = e.x != 0;
            auto set = [&](const int& flag) { mods = down ? (mods | flag) : (mods & ~flag); };
            if (e.a == GLFW_KEY_LEFT_CONTROL || e.a == GLFW_KEY_RIGHT_CONTROL)
                set(GLFW_MOD_CONTROL);
            else if (e.a == GLFW_KEY_LEFT_SHIFT || e.a == GLFW_KEY_RIGHT_SHIFT)
                set(GLFW_MOD_SHIFT);
            else if (e.a == GLFW_KEY_LEFT_ALT || e.a == GLFW_KEY_RIGHT_ALT)
                set(GLFW_MOD_ALT);
            else if (e.a == GLFW_KEY_LEFT_SUPER || e.a == GLFW_KEY_RIGHT_SUPER)
                set(GLFW_MOD_SUPER);
            add_modifiers(io, mods);
            const ImGuiKey key = glfw_to_imgui_key(e.a);
            if (key != ImGuiKey_None)
                io.AddKeyEvent(key, e.x != 0);
            break;
        }
        case Event::Type::CHAR:
            io.AddInputCharacter(static_cast<unsigned int>(e.a));
            break;
        case Event::Type::FOCUS:
            io.AddFocusEvent(e.a != 0);
            break;
        }
    }
}

mjrRect MujocoGui::begin_frame(const Frame& frame)
{
    ImGui::SetCurrentContext(context_);
    ImPlot::SetCurrentContext(plot_context_);
    std::unique_lock<std::mutex> backend_lock(opengl_backend_mutex());
    if (!renderer_initialized_)
    {
#ifdef __APPLE__
        ImGui_ImplOpenGL3_Init("#version 120");  // MuJoCo needs a legacy (OpenGL 2.1) context on macOS
#else
        ImGui_ImplOpenGL3_Init(nullptr);
#endif
        renderer_initialized_ = true;
    }

    ImGuiIO& io = ImGui::GetIO();
    const int window_width = std::max(1, frame.window_width);
    const int window_height = std::max(1, frame.window_height);
    io.DisplaySize = ImVec2(static_cast<float>(window_width), static_cast<float>(window_height));
    const float scale_x = static_cast<float>(frame.framebuffer_width) / window_width;
    const float scale_y = static_cast<float>(frame.framebuffer_height) / window_height;
    io.DisplayFramebufferScale = ImVec2(scale_x, scale_y);
    const auto now = std::chrono::steady_clock::now();
    io.DeltaTime = std::max(1e-4f, std::chrono::duration<float>(now - last_frame_).count());
    last_frame_ = now;
    _process_events();

    ImGui_ImplOpenGL3_NewFrame();
    discard_backend_errors();  // also those of ImGui_ImplOpenGL3_Init()
    backend_lock.unlock();
    ImGui::NewFrame();
    ImGuizmo::BeginFrame();
    const ImGuiID active_item = ImGui::GetActiveID();
    // The item that a click activates is seen in the next frame, and a slider already moves with the click
    const bool clicked = ImGui::IsMouseClicked(ImGuiMouseButton_Left);
    if (clicked || (active_item != 0 && active_item != active_item_ && !clicked_))
        interaction_++;
    active_item_ = active_item;
    clicked_ = clicked;

    // The bars first: the dock space fills the rest of the window
    _shortcuts(frame);
    if (show_menu_bar_)
        _menu_bar(frame);
    if (show_status_bar_)
        _status_bar(frame);
    const ImGuiID dockspace_id = ImHashStr("MujocoStageDockSpace");
    if (reset_layout_)
    {
        _dock_layout(dockspace_id);
        reset_layout_ = false;
    }
    _fit_library();
    dock_tab_labels(ImGui::DockBuilderGetNode(dockspace_id));
    // A panel can be docked beside the 3D view, but not over it
    ImGui::DockSpaceOverViewport(dockspace_id, ImGui::GetMainViewport(),
                                 ImGuiDockNodeFlags_PassthruCentralNode | ImGuiDockNodeFlags_NoDockingOverCentralNode);

    if (selected_body_ >= frame.m->nbody)
        selected_body_ = -1;  // the scene was edited
    _update_object(frame.m);
    _update_measurement(frame);
    _update_caption(frame);
    gizmo_ = GizmoInput();  // set by the Properties panel or the gizmo
    joint_ = JointInput();
    site_ = ElementValues();
    harness_ = HarnessInput();
    trajectory_ = TrajectoryInput();
    smoke_ = flame_ = laser_ = EffectInput();
    camera_ = CameraInput();
    _scene_panel(frame);
    _properties_panel(frame);
    _joints_panel(frame);
    _finish_joint_slider();
    _sensors_panel(frame);
    _visualization_panel(frame);
    _profiler_panel(frame);
    _physics_panel(frame);
    _plugins_panel();
    _layers_panel(frame);
    _plots_panel(frame);
    _messages_panel();
    _library_panel(frame);
    _about_window();
    _help_window(frame.m);
    _file_windows(frame);
    _finish_object_edit();
    wants_mouse_ = io.WantCaptureMouse;

    // The 3D view is drawn in the free (central) area of the dock space
    ImRect view_rect(ImVec2(0, 0), io.DisplaySize);
    if (ImGuiDockNode* central = ImGui::DockBuilderGetCentralNode(dockspace_id))
        if (central->Size.x > 0 && central->Size.y > 0)
            view_rect = ImRect(central->Pos, central->Pos + central->Size);
    // The time of a recording, below the 3D view
    if (frame.replay.active)
    {
        const float height = ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().WindowPadding.y;
        if (view_rect.GetHeight() > 2 * height)
        {
            view_rect.Max.y = std::floor(view_rect.Max.y - height);
            const float bar_rect[4] = {view_rect.Min.x, view_rect.Max.y, view_rect.Max.x, view_rect.Max.y + height};
            _replay_bar(frame, bar_rect);
        }
    }

    // The gizmo, the navigation gizmo and the toolbar, over the 3D view
    float overlay_rect[4] = {view_rect.Min.x, view_rect.Min.y, view_rect.Max.x, view_rect.Max.y};
    _view_cells(frame, overlay_rect);
    view_rect = ImRect(overlay_rect[0], overlay_rect[1], overlay_rect[2], overlay_rect[3]);
    _viewport_overlay(frame, overlay_rect);
    if (!show_status_bar_)
        _credit(overlay_rect);
    if (show_tools_)
        _viewport_toolbar(frame, overlay_rect);
    if (show_view_modes_)
        _view_mode_toolbar(frame, overlay_rect);
    _navigation_buttons(frame, overlay_rect);
    _camera_windows(frame, overlay_rect);
    _update_assistant(frame);
    _assistant(frame, overlay_rect);
    _update_library_drag(frame, overlay_rect);
    _drag_caption(frame, overlay_rect);
    wants_mouse_ = io.WantCaptureMouse || gizmo_hovered_;

    // A click in the 3D view selects the body under the cursor. Only a click: a drag moves the
    // camera, and a press on a panel (or the gizmo) is for the panel.
    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
        click_in_view_ = !io.WantCaptureMouse && !gizmo_hovered_ && !io.KeyCtrl && view_rect.Contains(io.MousePos);
    if (ImGui::IsMouseReleased(ImGuiMouseButton_Left))
    {
        if (click_in_view_ && io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Left]
                                  < io.MouseDragThreshold * io.MouseDragThreshold)
        {
            const ImVec2 p = io.MouseClickedPos[ImGuiMouseButton_Left];
            pick_.relx = (p.x - view_rect.Min.x) / view_rect.GetWidth();
            pick_.rely = (view_rect.Max.y - p.y) / view_rect.GetHeight();  // from the bottom
            pick_.aspect_ratio = view_rect.GetWidth() / view_rect.GetHeight();
            pick_requested_ = true;
        }
        click_in_view_ = false;
    }

    // Ctrl + drag in the 3D view: MuJoCo's perturbation of the selected body
    perturb_ = PerturbInput();
    if (perturb_button_ < 0)
    {
        if (selected_body_ > 0 && io.KeyCtrl && !io.WantCaptureMouse && !gizmo_hovered_
            && view_rect.Contains(io.MousePos))
        {
            for (const ImGuiMouseButton button : {ImGuiMouseButton_Left, ImGuiMouseButton_Right})
            {
                if (!ImGui::IsMouseClicked(button))
                    continue;
                perturb_button_ = button;
                perturb_.start = true;
                perturb_.body = selected_body_;
                perturb_.active = button == ImGuiMouseButton_Left ? mjPERT_ROTATE : mjPERT_TRANSLATE;
                // Held at the clicked point, if the body was selected in the 3D view, or at its origin
                if (picked_body_ == selected_body_)
                    mju_copy3(perturb_.localpos, picked_point_);
                break;
            }
        }
    }
    else if (!ImGui::IsMouseDown(perturb_button_) || selected_body_ <= 0)
    {
        perturb_.end = true;
        perturb_button_ = -1;
    }
    else if (ImGui::IsMousePosValid() && (io.MouseDelta.x != 0 || io.MouseDelta.y != 0))
    {
        if (perturb_button_ == ImGuiMouseButton_Right)
            perturb_.action = io.KeyShift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
        else
            perturb_.action = io.KeyShift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
        perturb_.dx = io.MouseDelta.x / view_rect.GetHeight();
        perturb_.dy = io.MouseDelta.y / view_rect.GetHeight();
    }
    has_selection_ = selected_body_ > 0;

    view_size_[0] = view_rect.GetWidth();
    view_size_[1] = view_rect.GetHeight();

    // In pixels, for mjr_render(). OpenGL counts the rows from the bottom.
    mjrRect view = {static_cast<int>(view_rect.Min.x * scale_x),
                    frame.framebuffer_height - static_cast<int>(view_rect.Max.y * scale_y),
                    static_cast<int>(view_rect.GetWidth() * scale_x),
                    static_cast<int>(view_rect.GetHeight() * scale_y)};

    // Clear the whole window: mjr_render() only draws the 3D view
    const ImVec4 background = color(BACKGROUND);
    glViewport(0, 0, frame.framebuffer_width, frame.framebuffer_height);
    glDisable(GL_SCISSOR_TEST);
    glClearColor(background.x, background.y, background.z, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    return view;
}

void MujocoGui::render()
{
    ImGui::SetCurrentContext(context_);
    ImGui::Render();
    std::lock_guard<std::mutex> lock(opengl_backend_mutex());
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    discard_backend_errors();
}

void MujocoGui::select_body(const int& body, const mjtNum local_point[3])
{
    selected_body_ = body > 0 ? body : -1;  // the world (e.g., the floor) clears the selection
    object_ = Object();
    selected_measurement_.clear();
    selected_caption_ = CaptionId();
    reveal_selection_ = selected_body_ > 0;
    has_selection_ = selected_body_ > 0;
    picked_body_ = selected_body_;
    mju_copy3(picked_point_, local_point);
}

void MujocoGui::update_body_ids(const std::function<int(const int&)>& new_id)
{
    scene_expansion_.update_ids(new_id);  // the tree may not be drawn to supply them
    for (int* body : {&selected_body_, &picked_body_, &gizmo_body_, &transform_body_})
        if (*body >= 0)
            *body = body == &transform_body_ && transform_type_ != mjOBJ_BODY ? -1 : new_id(*body);
    has_selection_ = selected_body_ > 0;
    if (object_.name.empty() || (object_.type == mjOBJ_JOINT && selected_body_ < 0))
        object_ = Object();  // it cannot be found by its name, or its body is gone
    if (transform_body_ < 0)
    {
        // The body whose pose was being edited is gone
        transform_holding_ = false;
        transform_editing_ = false;
    }
}

void MujocoGui::clear_selection()
{
    object_ = Object();
    selected_measurement_.clear();
    selected_caption_ = CaptionId();
    added_.clear();
    update_body_ids([](const int&) { return -1; });
}

void MujocoGui::deselect()
{
    selected_body_ = -1;
    object_ = Object();
    selected_measurement_.clear();
    selected_caption_ = CaptionId();
    focus_caption_text_ = false;
    has_selection_ = false;
}

bool& MujocoGui::panel(const Simulator::PANEL& panel)
{
    using PANEL = Simulator::PANEL;
    switch (panel)
    {
    case PANEL::SCENE:         return show_scene_;
    case PANEL::PROPERTIES:    return show_properties_;
    case PANEL::JOINTS:        return show_joints_;
    case PANEL::SENSORS:       return show_sensors_;
    case PANEL::VISUALIZATION: return show_visualization_;
    case PANEL::PROFILER:      return show_profiler_;
    case PANEL::PLOTS:         return show_plots_;
    case PANEL::MESSAGES:      return show_messages_;
    case PANEL::LIBRARY:       return show_library_;
    case PANEL::PHYSICS:       return show_physics_;
    case PANEL::ASSISTANT:     return show_assistant_;
    case PANEL::LAYERS:        return show_layers_;
    case PANEL::PLUGINS:       return show_plugins_;
    case PANEL::TOOLS:         return show_tools_;
    case PANEL::VIEW_MODES:    return show_view_modes_;
    case PANEL::MENU_BAR:      return show_menu_bar_;
    case PANEL::STATUS_BAR:    return show_status_bar_;
    case PANEL::NAVIGATION_GIZMO: break;
    }
    return show_navigation_;
}

void MujocoGui::reset_panels()
{
    show_scene_ = show_properties_ = show_joints_ = show_sensors_ = show_visualization_ = show_profiler_ = true;
    show_messages_ = show_plugins_ = true;
    show_tools_ = show_view_modes_ = show_menu_bar_ = show_status_bar_ = true;
    show_library_ = show_physics_ = editor_panels_;
    show_layers_ = false;
    layers_frames_ = 0;
    library_in_front_ = false;
    reset_layout_ = true;
    camera_windows_moved_ = true;
    set_view_layout(nullptr, Simulator::LAYOUT::SINGLE, {});
}

void MujocoGui::read_library_folder(const std::string& folder)
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    library_reads_.insert(folder);
}

void MujocoGui::set_editor(const bool& flag)
{
    editor_panels_ = show_library_ = show_physics_ = flag;
    show_assistant_ = flag && file_history_.assistant();
    assistant_.set_seen(file_history_.tips());
}

void MujocoGui::select_site(const mjModel* m, const int& site)
{
    _select(m, mjOBJ_SITE, site);
    reveal_selection_ = true;
    has_selection_ = false;
    picked_body_ = -1;
}

void MujocoGui::select_object(const mjModel* m, const mjtObj& type, const int& id)
{
    _select(m, type, id);
    reveal_selection_ = true;
    has_selection_ = selected_body_ > 0;
}

void MujocoGui::scene_edit_failed()
{
    draft_ = ObjectDraft();
}

void MujocoGui::scene_edited(const SceneEdit& edit, const std::string& name, const mjModel* m)
{
    if (!draft_.changed)
        draft_ = ObjectDraft();
    if (edit.action == SceneEdit::Action::REMOVE || edit.action == SceneEdit::Action::RENAME)
        added_.erase({edit.type, edit.name});
    for (const std::string& body : edit.bodies)  // of a model that was added, or that was undone
        if (edit.action == SceneEdit::Action::REMOVE)
            added_.erase({mjOBJ_BODY, body});
        else
            added_.insert({mjOBJ_BODY, body});
    if (edit.action == SceneEdit::Action::REMOVE)
        return;
    if (edit.action == SceneEdit::Action::RENAME && edit.type == mjOBJ_CAMERA)
    {
        if (const auto size = camera_sizes_.find(edit.name); size != camera_sizes_.end())
            camera_sizes_[name] = size->second;
        for (ViewCell& cell : view_cells_)
            if (cell.camera == edit.name)
                _show_camera(cell, name);
        if (const auto window = camera_windows_.find(edit.name); window != camera_windows_.end() && window->second.open)
        {
            show_camera_window(edit.name, false);
            show_camera_window(name, true);
            show_camera_depth(name, window->second.depth, window->second.controls);
        }
    }
    const bool is_color = edit.action == SceneEdit::Action::SET_COLOR;
    if (edit.action == SceneEdit::Action::ADD_GEOMETRY || edit.action == SceneEdit::Action::EDIT_GEOMETRY
        || edit.action == SceneEdit::Action::REMOVE_GEOMETRY)  // found by its body
    {
        const int body = mj_name2id(m, mjOBJ_BODY, name.c_str());
        if (body >= 0 && edit.action != SceneEdit::Action::REMOVE_GEOMETRY && edit.geometries.at(0) < m->body_geomnum[body])
            select_object(m, mjOBJ_GEOM, m->body_geomadr[body] + edit.geometries[0]);
        else if (body >= 0)
            select_object(m, mjOBJ_BODY, body);
        return;
    }
    if (edit.action != SceneEdit::Action::SET_MATERIAL && edit.action != SceneEdit::Action::SET_TEXTURE
        && !is_color)  // also those of the model have one
        added_.insert({edit.type, name});
    int id = mj_name2id(m, edit.type, name.c_str());
    if (edit.type == mjOBJ_ACTUATOR)  // it is with the properties of its joint
    {
        if (id >= 0 && (m->actuator_trntype[id] == mjTRN_JOINT || m->actuator_trntype[id] == mjTRN_JOINTINPARENT))
            select_object(m, mjOBJ_JOINT, m->actuator_trnid[2 * id]);
        return;
    }
    if (is_color && edit.type == mjOBJ_GEOM && edit.geometries.size() == 1)  // found by its body
        if (const int body = mj_name2id(m, mjOBJ_BODY, name.c_str()); body >= 0 && edit.geometries[0] < m->body_geomnum[body])
            id = m->body_geomadr[body] + edit.geometries[0];
    if (id < 0)
        return;
    select_object(m, edit.type, id);
}

int MujocoGui::pick_site(const mjModel* m, const mjData* d, const mjvOption& opt, const mjvScene& scn, const Pick& pick,
                         const mjtNum* point)
{
    // The ray under the mouse
    mjtNum start[3], ray[3];
    ray_of_view(scn, pick.relx, pick.rely, pick.aspect_ratio, start, ray);

    int nearest = -1;
    mjtNum nearest_distance = std::numeric_limits<mjtNum>::max();
    if (point)
    {
        mjtNum to_point[3];
        mju_sub3(to_point, point, start);
        nearest_distance = mju_dot3(to_point, ray);
    }
    for (int i = 0; i < m->nsite; i++)
    {
        if (!opt.sitegroup[std::clamp(m->site_group[i], 0, mjNGROUP - 1)] || m->site_rgba[4 * i + 3] == 0)
            continue;  // it is not drawn
        const mjtNum distance = mju_rayGeom(d->site_xpos + 3 * i, d->site_xmat + 9 * i, m->site_size + 3 * i, start, ray,
                                            m->site_type[i], nullptr);
        if (distance >= 0 && distance < nearest_distance)
        {
            nearest = i;
            nearest_distance = distance;
        }
    }
    return nearest;
}

bool MujocoGui::take_pick(Pick& pick)
{
    if (!pick_requested_)
        return false;
    pick = pick_;
    pick_requested_ = false;
    return true;
}

void MujocoGui::highlight_selection(const mjModel* m, mjvScene& scn) const
{
    const int root = selected_body_;
    const bool is_body = root > 0 && root < m->nbody;
    const bool with_children = _selection_with_children();
    if (!is_body && object_.type != mjOBJ_GEOM)
        return;  // a site has a mark over it (_object_overlay()), and its own color
    for (int i = 0; i < m->nlight && is_body; i++)
        if (m->light_type[i] == mjLIGHT_IMAGE && m->light_bodyid[i] == root)
            return;  // an environment: it would be the whole view
    const ImVec4 highlight = color(SELECTION);
    // The object whose properties are being edited, as it will be
    const char* name = is_body ? mj_id2name(m, mjOBJ_BODY, root) : nullptr;
    const int edited = name && (draft_.changed || draft_.sent) && draft_.edit.name == name && is_object(m, root)
                               && draft_.edit.action != SceneEdit::Action::EDIT_JOINT && draft_.edit.action != SceneEdit::Action::EDIT_ACTUATOR
                               && draft_.edit.action != SceneEdit::Action::EDIT_GEOMETRY
                       ? m->body_geomadr[root] : -1;
    // The geometries whose color is being changed
    std::set<int> colored;
    if (const SceneEdit& edit = draft_.edit;
        (draft_.changed || draft_.sent) && edit.action == SceneEdit::Action::SET_COLOR)
    {
        if (edit.geometries.empty())
            colored.insert(mj_name2id(m, mjOBJ_GEOM, edit.name.c_str()));
        else if (const int body = mj_name2id(m, mjOBJ_BODY, edit.name.c_str()); body >= 0)
            for (const int& k : edit.geometries)
                colored.insert(m->body_geomadr[body] + k);
    }
    for (int i = 0; i < scn.ngeom; i++)
    {
        mjvGeom& geom = scn.geoms[i];
        bool tint = true;
        if (is_body)
        {
            if (geom.objtype != mjOBJ_GEOM || geom.objid < 0 || geom.objid >= m->ngeom)
                continue;  // decorations: frames, contacts, labels, ...
            // MuJoCo numbers the bodies in tree order (a parent before its children)
            int body = m->geom_bodyid[geom.objid];
            tint = with_children || body == root;
            if (!tint && !draft_.changed && !draft_.sent)
                continue;
            while (body > root)
                body = m->body_parentid[body];
            if (body != root)
                continue;
        }
        else if (geom.objtype != object_.type || geom.objid != object_.id || geom.category == mjCAT_DECOR)
            continue;
        else if ((draft_.changed || draft_.sent) && draft_.edit.action == SceneEdit::Action::EDIT_GEOMETRY && _can_edit_geometry(m, geom.objid))
        {
            // The geometry as it will be: it is drawn from its place now, which tells where its body is
            const SceneEdit edit = _geometry_edit(m, geom.objid);
            mjtNum pos[3], quat[4], mat[9], inverse_pos[3], inverse_quat[4], body_pos[3], body_quat[4], new_pos[3], new_quat[4];
            std::copy(geom.pos, geom.pos + 3, pos);
            std::copy(geom.mat, geom.mat + 9, mat);
            mju_mat2Quat(quat, mat);
            mju_negPose(inverse_pos, inverse_quat, m->geom_pos + 3 * geom.objid, m->geom_quat + 4 * geom.objid);
            mju_mulPose(body_pos, body_quat, pos, quat, inverse_pos, inverse_quat);
            mju_copy3(new_pos, edit.pos);
            mju_copy4(new_quat, edit.quat);
            if (const int mesh = m->geom_type[geom.objid] == mjGEOM_MESH ? m->geom_dataid[geom.objid] : -1; mesh >= 0)
                mju_mulPose(new_pos, new_quat, edit.pos, edit.quat, m->mesh_pos + 3 * mesh, m->mesh_quat + 4 * mesh);
            mju_mulPose(pos, quat, body_pos, body_quat, new_pos, new_quat);
            mju_quat2Mat(mat, quat);
            std::copy(pos, pos + 3, geom.pos);
            std::copy(mat, mat + 9, geom.mat);
            if (edit.new_shape)
            {
                const bool is_round = shape_sizes(edit.shape) < 3;
                geom.type = edit.shape;
                geom.size[0] = static_cast<float>(edit.size[0]);
                geom.size[1] = static_cast<float>(edit.size[is_round ? 0 : 1]);
                geom.size[2] = static_cast<float>(edit.size[edit.shape == mjGEOM_SPHERE ? 0 : is_round ? 1 : 2]);
            }
        }
        if (colored.count(geom.objid))
        {
            std::copy(draft_.edit.rgba, draft_.edit.rgba + 4, geom.rgba);
            continue;  // with its color, not that of the selection
        }
        if (is_body && geom.objid == edited)
        {
            const SceneEdit& edit = draft_.edit;
            if (edit.new_shape)
            {
                const bool is_round = shape_sizes(edit.shape) < 3;
                geom.type = edit.shape;
                geom.size[0] = static_cast<float>(edit.size[0]);
                geom.size[1] = static_cast<float>(edit.size[is_round ? 0 : 1]);
                geom.size[2] = static_cast<float>(edit.size[edit.shape == mjGEOM_SPHERE ? 0 : is_round ? 1 : 2]);
            }
            if (edit.new_color)
            {
                std::copy(edit.rgba, edit.rgba + 4, geom.rgba);
                continue;  // with its color, not that of the selection
            }
        }
        if (mjtNum change[9]; is_body && geom.type != mjGEOM_MESH && _is_scaled(m, root, change))
        {
            mjtNum from[3], to[3], mat[9], in_axes[9], factors[3], size[3];
            for (int k = 0; k < 3; k++)
                from[k] = geom.pos[k] - scale_pos_[k], size[k] = m->geom_size[3 * geom.objid + k];
            mju_mulMatVec3(to, change, from);
            for (int k = 0; k < 3; k++)
                geom.pos[k] = static_cast<float>(scale_pos_[k] + to[k]);
            std::copy(geom.mat, geom.mat + 9, mat);
            mju_mulMatTMat(in_axes, scale_mat_, mat, 3, 3, 3);
            factors_of_shape(in_axes, draft_.edit.size, factors);
            scale_size(geom.type, factors, size);
            const int sizes = shape_sizes(geom.type);
            for (int k = 0; k < 3; k++)
                geom.size[k] = static_cast<float>(size[sizes == 3 ? k : sizes == 2 && k == 2 ? 1 : 0]);
        }
        if (!tint)
            continue;  // edits still preview the whole branch
        // Mostly the selection color, so that the hue does not mix with that of the geom (blue and
        // amber would make gray), with some of the geom's color to keep its shading and texture
        geom.emission += 0.2f;
        geom.rgba[0] = 0.35f * geom.rgba[0] + 0.65f * highlight.x;
        geom.rgba[1] = 0.35f * geom.rgba[1] + 0.65f * highlight.y;
        geom.rgba[2] = 0.35f * geom.rgba[2] + 0.65f * highlight.z;
    }
}

bool MujocoGui::_is_scaled(const mjModel* m, const int& body, mjtNum mat[9]) const
{
    const SceneEdit& edit = draft_.edit;
    const char* name = body > 0 && body < m->nbody ? mj_id2name(m, mjOBJ_BODY, body) : nullptr;
    if ((!draft_.changed && !draft_.sent) || edit.action != SceneEdit::Action::SCALE || !name || edit.name != name)
        return false;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            mat[3 * i + j] = 0;
            for (int k = 0; k < 3; k++)
                mat[3 * i + j] += scale_mat_[3 * i + k] * edit.size[k] * scale_mat_[3 * j + k];
        }
    return true;
}

/**
 * @brief _manipulate draws the handles of Move or Rotate at a pose, and changes it if they are dragged. The angle of Rotate is counted from where the
 *        drag started, with whole degrees while Shift is down (see TurnSteps), and it is written where the drag started.
 * @return true if the pose changed.
 */
bool MujocoGui::_manipulate(const float view[16], const float projection[16], mjtNum pos[3], mjtNum quat[4])
{
    const ImGuizmo::MODE mode = gizmo_local_ ? ImGuizmo::LOCAL : ImGuizmo::WORLD;
    float matrix[16], change[16];
    pose_to_matrix(pos, quat, matrix);
    if (tool_ == Tool::MOVE)
    {
        const bool is_moved = ImGuizmo::Manipulate(view, projection, ImGuizmo::TRANSLATE, mode, matrix);
        if (is_moved)
            matrix_to_pose(matrix, pos, quat);
        return is_moved;
    }

    const bool has_change = ImGuizmo::Manipulate(view, projection, ImGuizmo::ROTATE, mode, matrix, change);
    const bool is_dragged = ImGuizmo::IsUsing();
    if (is_dragged && !turn_.active)
    {
        turn_ = Turn();
        turn_.active = true;
        mju_copy4(turn_.start, quat);
    }
    const bool is_last = turn_.active && !is_dragged;  // the button was released: this is the last change
    if (!turn_.active || (is_last && !has_change))
    {
        turn_.active = false;
        return false;
    }

    double degrees = 0;
    if (has_change)
    {
        mjtNum unused[3], turned[4];  // in the world, with the noise of float values
        matrix_to_pose(change, unused, turned);
        if (mju_norm3(turn_.axis) == 0)
        {
            // That of the ring that is dragged: an axis of the world or of the object, or the direction of the view for the outer one
            mjtNum axes[9], best = 0;
            const mjtNum world[4] = {1, 0, 0, 0}, to_eye[3] = {view[2], view[6], view[10]};
            mju_quat2Mat(axes, gizmo_local_ ? turn_.start : world);
            for (int k = 0; k < 4; k++)
            {
                mjtNum axis[3] = {axes[k % 3], axes[3 + k % 3], axes[6 + k % 3]};
                if (k == 3)
                    mju_copy3(axis, to_eye);
                const mjtNum along = std::abs(mju_dot3(axis, turned + 1));
                if (along > best*(1 + 1e-3))  // the first ones have priority
                {
                    best = along;
                    mju_copy3(turn_.axis, axis);
                }
            }
            mju_normalize3(turn_.axis);
        }
        degrees = 2*std::atan2(mju_dot3(turn_.axis, turned + 1), turned[0])*180/mjPI;
    }
    const ImGuiIO& io = ImGui::GetIO();
    const bool is_turned = turn_.steps.update(degrees, io.DeltaTime, io.KeyShift);
    if (is_turned)
    {
        mjtNum rotation[4];
        mju_axisAngle2Quat(rotation, turn_.axis, turn_.steps.angle()*mjPI/180);
        mju_mulQuat(quat, rotation, turn_.start);
        mju_normalize4(quat);
    }
    turn_.active = is_dragged;

    char text[32];
    std::snprintf(text, sizeof(text), io.KeyShift ? "%.0f deg" : "%.2f deg", turn_.steps.angle() + 0.0);
    const ImVec2 padding = ImVec2(4, 2)*content_scale_, corner = io.MouseClickedPos[0] + ImVec2(14, 14)*content_scale_;
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(corner - padding, corner + ImGui::CalcTextSize(text) + padding, ImGui::GetColorU32(color(BACKGROUND, 0.75f)), 3*content_scale_);
    draw->AddText(corner, ImGui::GetColorU32(ImGuiCol_Text), text);
    return is_turned;
}

void MujocoGui::_viewport_overlay(const Frame& frame, const float view_rect[4])
{
    gizmo_hovered_ = false;
    moved_element_ = MovedElement();
    const mjModel* m = frame.m;
    const ImVec2 origin(view_rect[0], view_rect[1]);
    const ImVec2 size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    if (size.x <= 0 || size.y <= 0)
        return;

    // The camera of the 3D view
    const mjvGLCamera camera = mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1);
    float view[16], projection[16];
    camera_matrices(camera, size.x / size.y, view, projection);

    // ImGuizmo draws in a transparent window over the 3D view (below the panels)
    ImGui::SetNextWindowPos(origin);
    ImGui::SetNextWindowSize(size);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs
                                   | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoSavedSettings
                                   | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoBringToFrontOnFocus
                                   | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav;
    ImGui::Begin("##viewport_overlay", nullptr, flags);
    ImGuizmo::SetDrawlist();
    ImGuizmo::SetRect(origin.x, origin.y, size.x, size.y);
    ImGuizmo::SetOrthographic(camera.orthographic != 0);
    ImGuizmo::AllowAxisFlip(false);
    ImGuizmo::SetGizmoSizeClipSpace(0.16f);
    ImGuizmo::Style& style = ImGuizmo::GetStyle();
    style.TranslationLineThickness = 3.0f * content_scale_;
    style.TranslationLineArrowSize = 7.0f * content_scale_;
    style.RotationLineThickness = 3.0f * content_scale_;
    style.RotationOuterLineThickness = 2.5f * content_scale_;
    style.CenterCircleSize = 4.0f * content_scale_;  // below that of _selection_mark()
    const ImVec4 x_color = ImGui::ColorConvertU32ToFloat4(AXIS_COLORS[0]);
    const ImVec4 y_color = ImGui::ColorConvertU32ToFloat4(AXIS_COLORS[1]);
    const ImVec4 z_color = ImGui::ColorConvertU32ToFloat4(AXIS_COLORS[2]);
    style.Colors[ImGuizmo::DIRECTION_X] = style.Colors[ImGuizmo::PLANE_X] = x_color;
    style.Colors[ImGuizmo::DIRECTION_Y] = style.Colors[ImGuizmo::PLANE_Y] = y_color;
    style.Colors[ImGuizmo::DIRECTION_Z] = style.Colors[ImGuizmo::PLANE_Z] = z_color;
    style.Colors[ImGuizmo::SELECTION] = color(SELECTION);
    // How far it is moved, beside the handles: _move_guide_label() writes where it is instead, and _manipulate(), the angle
    const float text_alpha = tool_ == Tool::MOVE && !frame.move_guide_view ? 1.0f : 0.0f;
    style.Colors[ImGuizmo::TEXT] = ImVec4(1, 1, 1, text_alpha);
    style.Colors[ImGuizmo::TEXT_SHADOW] = ImVec4(0, 0, 0, text_alpha);

    _selection_box(frame, view_rect, view, projection);
    _measurement_outline(frame, view_rect, view, projection);
    _object_overlay(frame, view_rect, view, projection);
    _drop_overlay(view_rect, view, projection);
    _measure_overlay(frame, view_rect, view, projection);

    // The gizmo of the selected body, if the gizmo can move it (not while it is dragged with Ctrl)
    const int b = selected_body_;
    const bool has_pose = b > 0 && 3 * b + 2 < static_cast<int>(frame.state.xpos.size());
    const bool show_gizmo = (tool_ == Tool::MOVE || tool_ == Tool::ROTATE) && has_pose && perturb_button_ < 0
                            && object_.id < 0 && _can_move_body(m, b);
    bool dragging = false;
    if (show_gizmo)
    {
        mjtNum pos[3], quat[4];
        mju_copy3(pos, frame.state.xpos.data() + 3 * b);
        mju_copy4(quat, frame.state.xquat.data() + 4 * b);
        ImGuizmo::PushID(b);
        if (_manipulate(view, projection, pos, quat))
        {
            gizmo_.moved = true;
            gizmo_.body = b;
            mju_copy3(gizmo_.pos, pos);
            mju_copy4(gizmo_.quat, quat);
        }
        dragging = ImGuizmo::IsUsing();
        if (dragging && tool_ == Tool::MOVE)
            moved_element_ = {mjOBJ_BODY, b};
        gizmo_hovered_ = ImGuizmo::IsOver() || dragging;
        ImGuizmo::PopID();
    }
    // Or that of the selected site, camera or light
    const int i = object_.id;
    const bool is_camera = object_.type == mjOBJ_CAMERA;
    const bool is_light = object_.type == mjOBJ_LIGHT;
    const std::vector<mjtNum>& positions = is_camera ? frame.state.camera_pos : is_light ? frame.state.light_pos
                                                                                         : frame.state.site_pos;
    const std::vector<mjtNum>& rotations = is_camera ? frame.state.camera_mat : frame.state.site_mat;
    // Not through the camera itself, nor with one that moves by itself to look at a body
    const bool can_move = object_.type == mjOBJ_SITE || (is_light && m->light_mode[i] == mjCAMLIGHT_FIXED)
                          || (is_camera && m->cam_mode[i] == mjCAMLIGHT_FIXED
                              && !(frame.cam.type == mjCAMERA_FIXED && frame.cam.fixedcamid == i));
    if ((tool_ == Tool::MOVE || tool_ == Tool::ROTATE) && can_move && !object_.name.empty() && 3 * i + 2 < static_cast<int>(positions.size()))
    {
        const int body = object_body(m, object_.type, i);
        mjtNum pos[3], quat[4], inverse_pos[3], inverse_quat[4];
        if (is_light)
            light_quat(frame.state.light_dir.data() + 3 * i, quat);
        else
            mju_mat2Quat(quat, rotations.data() + 9 * i);
        mju_copy3(pos, positions.data() + 3 * i);
        ImGuizmo::PushID(m->nbody + i + (is_camera ? m->nsite : is_light ? m->nsite + m->ncam : 0));
        if (_manipulate(view, projection, pos, quat))
        {
            mju_negPose(inverse_pos, inverse_quat, frame.state.xpos.data() + 3 * body, frame.state.xquat.data() + 4 * body);
            mju_mulPose(site_.pos, site_.quat, inverse_pos, inverse_quat, pos, quat);
            mju_normalize4(site_.quat);
            site_.moved = true;
            site_.type = static_cast<mjtObj>(object_.type);
            site_.id = i;
        }
        if (ImGuizmo::IsUsing() && tool_ == Tool::MOVE)
            moved_element_ = {object_.type, i};
        gizmo_hovered_ = ImGuizmo::IsOver() || ImGuizmo::IsUsing();
        ImGuizmo::PopID();
    }
    _joint_gizmo(frame, view, projection);
    _geometry_gizmo(frame, view, projection);
    if (tool_ == Tool::SCALE)
        _scale_gizmo(frame, view_rect, view, projection);
    else
        scaling_ = false;
    _selection_mark(frame, view_rect, view, projection);
    _move_guide_label(frame, view_rect, view, projection);
    if (dragging)
        gizmo_body_ = b;
    else if (gizmo_dragging_)
    {
        gizmo_.end = true;
        gizmo_.body = gizmo_body_;
    }
    gizmo_dragging_ = dragging;
    ImGui::End();

    // The navigation gizmo (ImOGuizmo), in the top-right corner: the axes of the world, as in
    // Blender. Click an axis to look along it, or drag it to turn the camera (not for the cameras of
    // the model, which are fixed).
    if (show_navigation_ && frame.cam.type != mjCAMERA_FIXED)
    {
        const float gizmo_size = 120.0f * content_scale_;
        const ImVec2 position(origin.x + size.x - gizmo_size - 4 * content_scale_, origin.y + 4 * content_scale_);
        ImGui::SetNextWindowPos(position);
        ImGui::SetNextWindowSize(ImVec2(gizmo_size, gizmo_size));
        ImGui::Begin("##navigation", nullptr, flags);
        ImOGuizmo::SetRect(position.x, position.y, gizmo_size);
        ImOGuizmo::SetDrawList();
        ImOGuizmo::config.positiveRadiusScale = 0.095f;  // the labels (X, Y, Z) fit in the circles
        ImOGuizmo::config.negativeRadiusScale = 0.06f;
        ImOGuizmo::config.lineThicknessScale = 0.02f;
        auto darker = [](const ImU32& c) {
            const ImVec4 v = ImGui::ColorConvertU32ToFloat4(c);
            return ImGui::GetColorU32(ImVec4(0.55f * v.x, 0.55f * v.y, 0.55f * v.z, 1.0f));
        };
        ImOGuizmo::config.xCircleFrontColor = AXIS_COLORS[0];
        ImOGuizmo::config.yCircleFrontColor = AXIS_COLORS[1];
        ImOGuizmo::config.zCircleFrontColor = AXIS_COLORS[2];
        ImOGuizmo::config.xCircleBackColor = darker(AXIS_COLORS[0]);
        ImOGuizmo::config.yCircleBackColor = darker(AXIS_COLORS[1]);
        ImOGuizmo::config.zCircleBackColor = darker(AXIS_COLORS[2]);

        // It reacts to a release over an axis: only if the press was on it (not after a drag of the
        // camera that ends there)
        const ImGuiIO& io = ImGui::GetIO();
        const ImVec2 center = position + ImVec2(gizmo_size, gizmo_size) * 0.5f;
        const float radius = 0.5f * gizmo_size * ImOGuizmo::config.hoverCircleRadiusScale;
        const ImVec2 offset = io.MousePos - center;
        const bool inside = offset.x * offset.x + offset.y * offset.y <= radius * radius;
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
            navigation_pressed_ = inside && !gizmo_hovered_;
        const bool button = ImGui::IsMouseDown(ImGuiMouseButton_Left) || ImGui::IsMouseReleased(ImGuiMouseButton_Left);
        const bool interactive = navigation_pressed_ || !button;

        float new_view[16];
        std::copy(view, view + 16, new_view);
        // The length of its axes follows the projection: a square one with a field of view of 90
        // degrees (as ImOGuizmo recommends), instead of the camera's
        const float near = 0.1f, far = 1000.0f;
        const float gizmo_projection[16] = {1, 0, 0, 0,
                                            0, 1, 0, 0,
                                            0, 0, -(far + near) / (far - near), -1,
                                            0, 0, -2 * far * near / (far - near), 0};
        // The pivot is the point the camera looks at; MuJoCo's z axis is up (y, z, x: right handed)
        if (ImOGuizmo::DrawGizmo(new_view, gizmo_projection,
                                 interactive ? static_cast<float>(frame.cam.distance) : 0.0f,
                                 ImOGuizmo::CoordinateSystem::YZX))
        {
            // The new direction of the camera, as MuJoCo's azimuth and elevation
            const double fx = -new_view[2], fy = -new_view[6], fz = -new_view[10];
            const double norm = std::sqrt(fx * fx + fy * fy + fz * fz);
            if (norm > 1e-6)
            {
                camera_.changed = true;
                camera_.azimuth = std::atan2(fy, fx) * 180.0 / mjPI;
                camera_.elevation = std::clamp(std::asin(fz / norm) * 180.0 / mjPI, -89.5, 89.5);
            }
        }
        gizmo_hovered_ = gizmo_hovered_ || (interactive && inside) || ImOGuizmo::internal::interaction.dragging;
        if (ImGui::IsMouseReleased(ImGuiMouseButton_Left))
            navigation_pressed_ = false;
        ImGui::End();
    }
}

void MujocoGui::read_joint(const mjModel* m, const int& joint, SceneEdit& edit)
{
    const int dof = m->jnt_dofadr[joint];
    mju_copy3(edit.pos, m->jnt_pos + 3 * joint);
    mju_copy3(edit.joint.axis, m->jnt_axis + 3 * joint);
    edit.joint.type = m->jnt_type[joint] == mjJNT_HINGE   ? SceneBuilder::JOINT::HINGE
                      : m->jnt_type[joint] == mjJNT_SLIDE ? SceneBuilder::JOINT::SLIDE
                                                          : SceneBuilder::JOINT::BALL;
    edit.joint.limited = m->jnt_limited[joint] != 0;
    std::copy(m->jnt_range + 2 * joint, m->jnt_range + 2 * joint + 2, edit.joint.range);
    edit.joint.damping = m->dof_damping[dof];
    edit.joint.friction = m->dof_frictionloss[dof];
    edit.joint.armature = m->dof_armature[dof];
}

/**
 * @brief _joint_edit returns the values of a joint: those that are being edited, or those of the model.
 */
MujocoGui::SceneEdit MujocoGui::_joint_edit(const mjModel* m, const int& joint) const
{
    const char* name = mj_id2name(m, mjOBJ_JOINT, joint);
    if (name && (draft_.changed || draft_.sent) && draft_.edit.action == SceneEdit::Action::EDIT_JOINT && draft_.edit.name == name)
        return draft_.edit;
    SceneEdit edit;
    edit.action = SceneEdit::Action::EDIT_JOINT;
    edit.type = mjOBJ_JOINT;
    edit.name = name ? name : "";
    read_joint(m, joint, edit);
    return edit;
}

/**
 * @brief _joint_gizmo moves and turns the axis of the selected joint, in the body that it moves. The scene changes when the mouse is released,
 *        since it is compiled again. Until then, only the axis moves (see _object_overlay()).
 */
void MujocoGui::_joint_gizmo(const Frame& frame, const float view[16], const float projection[16])
{
    const mjModel* m = frame.m;
    const int j = object_.id;
    const State& s = frame.state;
    const bool is_move = tool_ == Tool::MOVE;
    if ((!is_move && tool_ != Tool::ROTATE) || j < 0 || object_.type != mjOBJ_JOINT || !_was_added(m, mjOBJ_JOINT, j)
        || (!is_move && m->jnt_type[j] == mjJNT_BALL) || frame.replay.active || static_cast<int>(s.qpos.size()) < m->nq
        || static_cast<int>(s.xquat.size()) < 4 * m->nbody)
    {
        joint_dragging_ = false;
        return;
    }
    SceneEdit edit = _joint_edit(m, j);
    mjtNum frame_pos[3], frame_quat[4], inverse[4], pos[3], quat[4], axis[3];
    joint_frame(m, s, j, frame_pos, frame_quat);
    mju_negQuat(inverse, frame_quat);
    mju_rotVecQuat(pos, edit.pos, frame_quat);
    mju_addTo3(pos, frame_pos);
    if (!joint_dragging_)
    {
        mju_rotVecQuat(axis, edit.joint.axis, frame_quat);
        mju_quatZ2Vec(joint_quat_, axis);
    }
    mju_copy4(quat, joint_quat_);
    ImGuizmo::PushID(m->nbody + m->nsite + m->ncam + m->nlight + j);
    if (_manipulate(view, projection, pos, quat))
    {
        // Without the noise of the float values of the gizmo
        auto clean = [](mjtNum values[3]) {
            for (int k = 0; k < 3; k++)
                values[k] = std::abs(values[k]) < 1e-6 ? 0 : values[k];
        };
        if (is_move)
        {
            mju_subFrom3(pos, frame_pos);
            mju_rotVecQuat(edit.pos, pos, inverse);
            clean(edit.pos);
        }
        else
        {
            const mjtNum z[3] = {0, 0, 1};
            mju_copy4(joint_quat_, quat);
            mju_normalize4(joint_quat_);
            mju_rotVecQuat(axis, z, joint_quat_);
            mju_rotVecQuat(edit.joint.axis, axis, inverse);
            clean(edit.joint.axis);
            mju_normalize3(edit.joint.axis);
        }
        edit.joint.new_axis = true;
        draft_ = ObjectDraft();
        draft_.edit = edit;
        draft_.changed = true;
    }
    joint_dragging_ = ImGuizmo::IsUsing();
    if (joint_dragging_ && is_move)
    {
        moved_element_ = {mjOBJ_JOINT, j};
        mju_rotVecQuat(pos, edit.pos, frame_quat);
        mju_add3(moved_element_.pos, pos, frame_pos);
    }
    gizmo_hovered_ = gizmo_hovered_ || ImGuizmo::IsOver() || joint_dragging_;
    ImGuizmo::PopID();
}

void MujocoGui::read_geometry(const mjModel* m, const int& geom, SceneEdit& edit)
{
    edit.shape = static_cast<mjtGeom>(m->geom_type[geom]);
    mju_copy3(edit.size, m->geom_size + 3 * geom);
    mju_copy3(edit.pos, m->geom_pos + 3 * geom);
    mju_copy4(edit.quat, m->geom_quat + 4 * geom);
    if (const int mesh = edit.shape == mjGEOM_MESH ? m->geom_dataid[geom] : -1; mesh >= 0)
    {
        // MuJoCo centers the mesh: this is the pose of the origin of its file
        mjtNum inverse_pos[3], inverse_quat[4];
        mju_negPose(inverse_pos, inverse_quat, m->mesh_pos + 3 * mesh, m->mesh_quat + 4 * mesh);
        mju_mulPose(edit.pos, edit.quat, m->geom_pos + 3 * geom, m->geom_quat + 4 * geom, inverse_pos, inverse_quat);
    }
}

/**
 * @brief _can_edit_geometry whether a geometry can be changed by its number in its body: the user can change the body.
 */
bool MujocoGui::_can_edit_geometry(const mjModel* m, const int& geom) const
{
    return geom >= 0 && geom < m->ngeom && m->geom_bodyid[geom] > 0 && _was_added(m, mjOBJ_BODY, m->geom_bodyid[geom])
           && m->geom_type[geom] != mjGEOM_HFIELD;
}

/**
 * @brief _geometry_edit returns the shape and the pose of a geometry: those that are being edited, or those of the model.
 */
MujocoGui::SceneEdit MujocoGui::_geometry_edit(const mjModel* m, const int& geom) const
{
    const int body = m->geom_bodyid[geom];
    SceneEdit edit;
    edit.action = SceneEdit::Action::EDIT_GEOMETRY;
    edit.type = mjOBJ_GEOM;
    edit.name = mj_id2name(m, mjOBJ_BODY, body);
    edit.geometries = {geom - m->body_geomadr[body]};
    if ((draft_.changed || draft_.sent) && draft_.edit.action == edit.action && draft_.edit.name == edit.name
        && draft_.edit.geometries == edit.geometries)
        return draft_.edit;
    read_geometry(m, geom, edit);
    return edit;
}

/**
 * @brief _geometry_gizmo moves and turns the selected geometry in its body. As with a joint, the scene changes when the mouse is released.
 */
void MujocoGui::_geometry_gizmo(const Frame& frame, const float view[16], const float projection[16])
{
    const mjModel* m = frame.m;
    const int g = object_.id;
    const State& s = frame.state;
    if ((tool_ != Tool::MOVE && tool_ != Tool::ROTATE) || g < 0 || object_.type != mjOBJ_GEOM || !_can_edit_geometry(m, g) || frame.replay.active
        || static_cast<int>(s.xquat.size()) < 4 * m->nbody)
    {
        geometry_dragging_ = false;
        return;
    }
    SceneEdit edit = _geometry_edit(m, g);
    const mjtNum *body_pos = s.xpos.data() + 3 * m->geom_bodyid[g], *body_quat = s.xquat.data() + 4 * m->geom_bodyid[g];
    mjtNum pos[3], quat[4], inverse_pos[3], inverse_quat[4];
    mju_mulPose(pos, quat, body_pos, body_quat, edit.pos, edit.quat);
    ImGuizmo::PushID(m->nbody + m->nsite + m->ncam + m->nlight + m->njnt + g);
    if (_manipulate(view, projection, pos, quat))
    {
        mju_negPose(inverse_pos, inverse_quat, body_pos, body_quat);
        mju_mulPose(edit.pos, edit.quat, inverse_pos, inverse_quat, pos, quat);
        mju_normalize4(edit.quat);
        for (mjtNum& value : edit.pos)  // without the noise of the float values of the gizmo
            value = std::abs(value) < 1e-6 ? 0 : value;
        edit.has_pose = true;
        draft_ = ObjectDraft();
        draft_.edit = edit;
        draft_.changed = true;
    }
    geometry_dragging_ = ImGuizmo::IsUsing();
    if (geometry_dragging_ && tool_ == Tool::MOVE)
    {
        SceneEdit now;
        read_geometry(m, g, now);
        mjtNum in_body[3];
        mju_sub3(in_body, edit.pos, now.pos);
        moved_element_ = {mjOBJ_GEOM, g};
        mju_rotVecQuat(moved_element_.shift, in_body, body_quat);
        mju_mulPose(moved_element_.pos, quat, body_pos, body_quat, edit.pos, edit.quat);
    }
    gizmo_hovered_ = gizmo_hovered_ || ImGuizmo::IsOver() || geometry_dragging_;
    ImGuizmo::PopID();
}

/**
 * @brief _has_fit_target tells if _fit_view() shows what is selected, instead of the whole scene.
 */
bool MujocoGui::_has_fit_target(const mjModel* m) const
{
    return (object_.id >= 0 ? object_body(m, object_.type, object_.id) : selected_body_) > 0
           || (object_.id >= 0 && !object_.name.empty()
               && (object_.type == mjOBJ_SITE || object_.type == mjOBJ_CAMERA || object_.type == mjOBJ_LIGHT
                   || (object_.type == mjOBJ_GEOM && m->geom_type[object_.id] != mjGEOM_PLANE)));
}

/**
 * @brief _fit_view moves the camera to see the selected object whole, or the whole scene if nothing is selected.
 */
void MujocoGui::_fit_view(const mjModel* m)
{
    using ELEMENT = SceneBuilder::ELEMENT;
    std::string name;
    ELEMENT type = ELEMENT::BODY;
    if (_has_fit_target(m))
    {
        if (object_.id >= 0 && !object_.name.empty())
        {
            if (object_.type == mjOBJ_SITE || object_.type == mjOBJ_CAMERA || object_.type == mjOBJ_LIGHT)
                type = object_.type == mjOBJ_SITE ? ELEMENT::SITE : object_.type == mjOBJ_CAMERA ? ELEMENT::CAMERA : ELEMENT::LIGHT;
            if (type != ELEMENT::BODY || object_.type == mjOBJ_GEOM)
                name = object_.name;
        }
        // The body of what has no name or no place, e.g., a joint. A body without a name is found by the one that carries it
        for (int b = object_.id >= 0 ? object_body(m, object_.type, object_.id) : selected_body_; name.empty() && b > 0;
             b = m->body_parentid[b])
            if (const char* body = mj_id2name(m, mjOBJ_BODY, b))
                name = body;
    }
    _call([name, type](Simulator& sim) {
        constexpr double TIME = 0.3;  // s, to see where the camera goes
        sim.fit_view(name, TIME, type);
    }, "The view was not changed");
}

void MujocoGui::_viewport_toolbar(const Frame& frame, const float view_rect[4])
{
    // The tools of the gizmo, in the top-left corner of the 3D view. They can be larger, if they fit in it
    const float margin = 6.0f * content_scale_;
    const float size = std::clamp((view_rect[3] - view_rect[1] - 2 * margin) / (9.5f * ImGui::GetFrameHeight()), 1.0f, frame.large_tools ? LARGE_TOOLS : 1.0f);
    ImGui::SetNextWindowPos(ImVec2(view_rect[0] + margin, view_rect[1] + margin));
    ImGui::SetNextWindowBgAlpha(0.85f);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize
                                   | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing
                                   | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(4, 4));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 4.0f * content_scale_);
    if (ImGui::Begin("##viewport_toolbar", nullptr, flags))
    {
        if (icon_button("##select", Icon::SELECT, "Select (Q)", true, tool_ == Tool::SELECT, size))
            _choose_tool(Tool::SELECT);
        if (icon_button("##move", Icon::MOVE, "Move (W)", true, tool_ == Tool::MOVE, size))
            _choose_tool(Tool::MOVE);
        if (icon_button("##rotate", Icon::ROTATE, "Rotate (R)\nHold Shift to turn in whole degrees: 1 by 1 if the mouse is slow, 5 by 5 if it is fast", true, tool_ == Tool::ROTATE, size))
            _choose_tool(Tool::ROTATE);
        if (icon_button("##axes", gizmo_local_ ? Icon::LOCAL_AXES : Icon::WORLD_AXES,
                        gizmo_local_ ? "Local axes: Move and Rotate follow those of the object.\nClick to use those of the world"
                                     : "World axes: Move and Rotate follow those of the world.\nClick to use those of the object", true, false, size))
            gizmo_local_ = !gizmo_local_;
        ImGui::Separator();
        if (icon_button("##scale", Icon::SCALE, "Scale (S)\nDrag an axis of an object or a site, or the center for all of them.\n"
                        "Not the robots, the floors nor the environments", true, tool_ == Tool::SCALE, size))
            _choose_tool(Tool::SCALE);
        ImGui::Separator();
        if (icon_button("##measure", Icon::RULER, "Measure (M)\nClick two objects, to see the distance between them.\n"
                        "The Scene panel has them, to change or delete them", true, tool_ == Tool::MEASURE, size))
            _choose_tool(Tool::MEASURE);
        ImGui::Separator();
        if (icon_button("##fit", Icon::FIT, _has_fit_target(frame.m) ? "Fit the selected object to the view (F)"
                                                                     : "Fit the whole scene to the view (F)", true, false, size))
            _fit_view(frame.m);
    }
    const float right = ImGui::GetWindowPos().x + ImGui::GetWindowWidth();
    ImGui::End();
    if (frame.local_body)
    {
        ImGui::SetNextWindowPos(ImVec2(right + margin, view_rect[1] + margin));
        ImGui::SetNextWindowBgAlpha(0.85f);
        if (ImGui::Begin("##local_view", nullptr, flags))
        {
            if (ImGui::Button("Local View"))
                local_view_ = 0;
            ImGui::SetItemTooltip("%s\nLeave Local View (/)", body_label(frame.m, frame.local_body).c_str());
        }
        ImGui::End();
    }
    ImGui::PopStyleVar(2);
}

/**
 * @brief _view_mode_toolbar draws the buttons that show the cameras and the lights, the sensors, and the joints, in any mode, and those of
 *        Simulator::set_view_mode(), as those of Blender: a row in the
 *        top-right corner of the 3D view, beside the navigation gizmo, or below it if the view is narrow.
 */
void MujocoGui::_view_mode_toolbar(const Frame& frame, const float view_rect[4])
{
    using VIEW_MODE = Simulator::VIEW_MODE;
    const float margin = 6.0f * content_scale_;
    const ImVec2 padding(2, 2);
    const float spacing = 1;
    const float gap = 7.0f * content_scale_;  // between those buttons and the modes
    const float buttons = 8 * ICON_BUTTON_WIDTH * ImGui::GetFrameHeight(), others = 6 * spacing + gap + 2 * padding.x;
    const float largest = frame.large_tools ? LARGE_TOOLS : 1.0f;
    ImVec2 corner(view_rect[2] - margin, view_rect[1] + margin);  // the top-right one of the row
    const ImGuiWindow* tools = show_tools_ ? ImGui::FindWindowByName("##viewport_toolbar") : nullptr;
    const float left = view_rect[0] + 2 * margin + (tools ? tools->Size.x : 0);
    if (show_navigation_ && frame.cam.type != mjCAMERA_FIXED)  // the navigation gizmo is there
    {
        const float navigation = 124.0f * content_scale_;
        if (corner.x - navigation - buttons - others > left)
            corner.x -= navigation;
        else
            corner.y += navigation;
    }
    const float size = std::clamp((corner.x - left - others) / buttons, 1.0f, largest);  // as large as it fits
    ImGui::SetNextWindowPos(corner, ImGuiCond_Always, ImVec2(1, 0));
    ImGui::SetNextWindowBgAlpha(0.85f);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize
                                   | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing
                                   | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, padding);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 4.0f * content_scale_);
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(spacing, 0));
    if (ImGui::Begin("##view_mode_toolbar", nullptr, flags))
    {
        auto button = [&](const char* id, const Icon& icon, const VIEW_MODE& mode, const char* tooltip,
                          const bool& enabled = true) {
            if (icon_button(id, icon, tooltip, enabled, frame.view_mode == mode, size))
                _call([mode](Simulator& sim) { sim.set_view_mode(mode); }, "The view mode was not changed");
        };
        const bool objects = frame.cameras_view || frame.lights_view;
        if (icon_button("##objects", Icon::OBJECTS,
                        objects ? "The cameras and the lights are drawn, in any mode\nClick: hide them, except the selected one"
                                : "Draw the cameras and the lights, in any mode", true, objects, size))
            _call([objects](Simulator& sim) {
                sim.set_view_option(Simulator::VIEW_OPTION::CAMERAS, !objects);
                sim.set_view_option(Simulator::VIEW_OPTION::LIGHTS, !objects);
            });
        ImGui::SameLine();
        const bool sensors = frame.sensors_view;
        if (icon_button("##sensors", Icon::SENSORS,
                        sensors ? "The sensors are drawn, in any mode, also through the bodies\nClick: hide them and their sites, except the selected one"
                                : "Draw the sensors and their sites, in any mode", true, sensors, size))
            _call([sensors](Simulator& sim) { sim.set_view_option(Simulator::VIEW_OPTION::SENSORS, !sensors); });
        ImGui::SameLine();
        const bool joints = frame.joints_view;
        if (icon_button("##joints", Icon::JOINTS,
                        joints ? "The joints are drawn, in any mode, also through the bodies\nClick: hide them, except the selected one"
                               : "Draw the axes of the joints, in any mode, also through the bodies", true, joints, size))
            _call([joints](Simulator& sim) { sim.set_view_option(Simulator::VIEW_OPTION::JOINT_AXES, !joints); });
        ImGui::SameLine(0, gap);
        const float x = ImGui::GetItemRectMax().x + 0.5f * gap, y = ImGui::GetItemRectMin().y, height = ImGui::GetItemRectSize().y;
        ImGui::GetWindowDrawList()->AddLine(ImVec2(x, y + 0.2f * height), ImVec2(x, y + 0.8f * height), ImGui::GetColorU32(ImGuiCol_Separator));
        button("##wireframe", Icon::VIEW_WIREFRAME, VIEW_MODE::WIREFRAME, "Wireframe");
        ImGui::SameLine();
        button("##normal", Icon::VIEW_NORMAL, VIEW_MODE::NORMAL, "Normal");
        ImGui::SameLine();
        button("##dynamic", Icon::VIEW_DYNAMIC, VIEW_MODE::DYNAMIC,
               "Dynamic: how each body moves\n"
               "Green: by the physics\nPurple: by the program (kinematic)\nGray: it is fixed\n"
               "It shows the centers of mass and the support polygons\n(see the Visualization panel)");
        ImGui::SameLine();
        button("##collision", Icon::VIEW_COLLISION, VIEW_MODE::COLLISION,
               "Collision: only the geometries that can collide,\nand the meshes as their convex hulls");
        ImGui::SameLine();
        const bool filament = Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT);
        button("##realistic", Icon::VIEW_REALISTIC, VIEW_MODE::REALISTIC,
               frame.local_body ? "Leave Local View to use Realistic"
               : filament ? "Realistic: with a physically based renderer (Filament)"
                          : "Realistic: it needs a library built with MUJOCO_STAGE_BUILD_FILAMENT (and Vulkan, on Linux)",
               filament && !frame.local_body);
    }
    ImGui::End();
    ImGui::PopStyleVar(3);
}

/**
 * @brief _navigation_buttons draws the buttons that zoom, move and rotate the camera while they are held, that of its projection and the
 *        one that looks from the cameras of the model, below the navigation gizmo, as those of Blender. They change only the view: what
 *        adds objects is in the Add menu. The main thread moves the camera (see Simulator::Impl::mouse_move()), as with a drag in the 3D view.
 */
void MujocoGui::_navigation_buttons(const Frame& frame, const float view_rect[4])
{
    VIEW_BUTTON held = VIEW_BUTTON::NONE;
    const float margin = 6.0f * content_scale_, spacing = 1;
    const ImVec2 padding(2, 2);
    const float buttons = 5 * ImGui::GetFrameHeight(), others = 4 * spacing + 2 * padding.y;
    // From a camera of the model, which does not move, only the last button is left. It stays in the same place, to click it again
    const bool from_camera = frame.cam.type == mjCAMERA_FIXED;
    ImVec2 corner(view_rect[2] - margin, view_rect[1] + margin + 124.0f * content_scale_);  // the top-right one of the column
    if (const ImGuiWindow* modes = ImGui::FindWindowByName("##view_mode_toolbar"); show_view_modes_ && modes && modes->Pos.y + 1 > corner.y)
        corner.y = modes->Pos.y + modes->Size.y + margin;  // they are below the gizmo, in a narrow view
    if (show_navigation_ && corner.y + buttons + others + margin <= view_rect[3])
    {
        const float size = std::clamp((view_rect[3] - margin - corner.y - others) / buttons, 1.0f, frame.large_tools ? LARGE_TOOLS : 1.0f);
        if (from_camera)
            corner.y += 4 * (size * ImGui::GetFrameHeight() + spacing);
        ImGui::SetNextWindowPos(corner, ImGuiCond_Always, ImVec2(1, 0));
        ImGui::SetNextWindowBgAlpha(0.85f);
        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize
                                       | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing
                                       | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, padding);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 4.0f * content_scale_);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, spacing));
        if (ImGui::Begin("##navigation_buttons", nullptr, flags))
        {
            auto button = [&](const char* id, const Icon& icon, const VIEW_BUTTON& kind, const char* tooltip, const bool& enabled = true) {
                auto is_held = [id]() { return ImGui::GetActiveID() == ImGui::GetID(id); };
                icon_button(id, icon, is_held() ? nullptr : tooltip, enabled, is_held(), size);
                if (is_held())
                    held = kind;
            };
            if (!from_camera)
            {
                button("##zoom", Icon::CAMERA_ZOOM, VIEW_BUTTON::ZOOM,
                       "Zoom: hold it, and drag up or down\nAlso with the wheel, or the middle button in the 3D view");
                const bool follows = frame.cam.type == mjCAMERA_TRACKING;
                button("##pan", Icon::CAMERA_MOVE, VIEW_BUTTON::MOVE,
                       follows ? "The camera follows a body, so it cannot be moved"
                               : "Move the camera: hold it, and drag\nAlso with the right button in the 3D view (with Shift: horizontally)",
                       !follows);
                button("##orbit", Icon::CAMERA_ROTATE, VIEW_BUTTON::ROTATE,
                       "Rotate the camera: hold it, and drag\nAlso with the left button in the 3D view");
                const bool orthographic = frame.cam.orthographic;
                if (icon_button("##projection", orthographic ? Icon::ORTHOGRAPHIC : Icon::PERSPECTIVE,
                                orthographic ? "Orthographic view: what is far looks as large as what is near\nClick (or 5): in perspective"
                                             : "View in perspective\nClick (or 5): orthographic, to align objects or to compare their sizes",
                                true, orthographic, size))
                    _call([orthographic](Simulator& sim) { sim.set_orthographic_view(!orthographic); });
            }
            _camera_button(frame, size);
        }
        ImGui::End();
        ImGui::PopStyleVar(3);
    }
    held_view_button_ = held;
}

/**
 * @brief _camera_button draws the button that looks from a camera of the model, and goes back to the free view. With several cameras, it
 *        opens a list of them.
 */
void MujocoGui::_camera_button(const Frame& frame, const float& size)
{
    const mjModel* m = frame.m;
    const bool from_camera = frame.cam.type == mjCAMERA_FIXED;
    std::vector<std::string> names;  // a camera without a name cannot be asked for
    for (int i = 0; i < m->ncam; i++)
        if (const char* name = mj_id2name(m, mjOBJ_CAMERA, i))
            names.emplace_back(name);
    const char* seen_from = from_camera ? mj_id2name(m, mjOBJ_CAMERA, frame.cam.fixedcamid) : nullptr;
    const std::string from = "You are looking from the camera " + std::string(seen_from ? seen_from : "of the model") + "\nClick: ";
    const std::string tooltip = from_camera      ? from + (names.size() > 1 ? "another one, or the free view" : "back to the free view")
                                : names.empty()  ? "The scene has no cameras to look from (Add > Sensor > Camera)"
                                : names.size() == 1 ? "Look from the camera " + names[0]
                                                    : "Look from a camera of the scene";
    auto look_from = [this](const std::string& name) { _call([name](Simulator& sim) { sim.set_view_camera(name); }); };
    if (icon_button("##camera_view", Icon::CAMERA_VIEW, ImGui::IsPopupOpen("##cameras") ? nullptr : tooltip.c_str(),
                    from_camera || !names.empty(), from_camera, size))
    {
        if (names.size() > 1)
            ImGui::OpenPopup("##cameras");
        else
            look_from(from_camera ? "" : names[0]);
    }
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8, 8) * content_scale_);
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8, 4) * content_scale_);
    if (ImGui::BeginPopup("##cameras"))
    {
        if (ImGui::MenuItem("Free view", nullptr, !from_camera))
            look_from("");
        ImGui::Separator();
        for (const std::string& name : names)
        {
            ImGui::PushID(name.c_str());
            if (ImGui::MenuItem(name.c_str(), nullptr, seen_from && name == seen_from))
                look_from(name);
            ImGui::PopID();
        }
        ImGui::EndPopup();
    }
    ImGui::PopStyleVar(2);
}

/// The mouse moved the camera. Main thread
void MujocoGui::on_view_drag(const int& action)
{
    if (action == mjMOUSE_ROTATE_V || action == mjMOUSE_ROTATE_H)
        view_rotated_ = true;
    else if (action == mjMOUSE_MOVE_V || action == mjMOUSE_MOVE_H)
        view_moved_ = true;
}

void MujocoGui::_dock_layout(const unsigned int& dockspace_id)
{
    // Scene, joints and sensors (tabs) and visualization on the left, properties and profiler on the
    // right, and the 3D view in the center
    // Without the bars of this frame: WorkSize has those of the previous one, and the first frame has none
    const ImVec2 work_size = static_cast<ImGuiViewportP*>(ImGui::GetMainViewport())->GetBuildWorkRect().GetSize();
    ImGui::DockBuilderRemoveNode(dockspace_id);
    ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
    ImGui::DockBuilderSetNodeSize(dockspace_id, work_size);
    // Widths for the contents of the panels, but at most a share of the window
    const float width = std::max(1.0f, work_size.x);
    const float left_ratio = std::clamp(300.0f * content_scale_ / width, 0.15f, 0.28f);
    const float right_ratio = std::clamp(340.0f * content_scale_ / (width * (1 - left_ratio)), 0.2f, 0.4f);
    ImGuiID center = dockspace_id;
    // The plots, below all of them: without plots, the others take their place. A row of plots fits
    const float plots_height = std::clamp(13*ImGui::GetFontSize()/std::max(1.0f, work_size.y), 0.25f, 0.45f);
    const ImGuiID bottom = ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, plots_height, nullptr, &center);
    const ImGuiID left = ImGui::DockBuilderSplitNode(center, ImGuiDir_Left, left_ratio, nullptr, &center);
    const ImGuiID right = ImGui::DockBuilderSplitNode(center, ImGuiDir_Right, right_ratio, nullptr, &center);
    // The messages and the library, below the 3D view: the panels of the sides keep their height, and the plots have their own
    // place. A few lines fit, or a row of images. The place of the plots is not in the center anymore.
    const float center_height = std::max(1.0f, work_size.y * (1 - plots_height));
    const float messages_height = std::clamp((show_library_ ? 15.0f : 10.5f) * ImGui::GetFontSize() / center_height, 0.2f, 0.45f);
    const ImGuiID below_view = ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, messages_height, nullptr, &center);
    ImGuiID left_top = left;
    const ImGuiID left_bottom = ImGui::DockBuilderSplitNode(left_top, ImGuiDir_Down, 0.45f, nullptr, &left_top);
    ImGuiID right_top = right;
    const ImGuiID right_bottom = ImGui::DockBuilderSplitNode(right_top, ImGuiDir_Down, 0.50f, nullptr, &right_top);
    ImGui::DockBuilderDockWindow("Scene", left_top);
    ImGui::DockBuilderDockWindow("Visualization", left_bottom);
    ImGui::DockBuilderDockWindow("Layers", left_bottom);
    ImGui::DockBuilderDockWindow("Properties", right_top);
    ImGui::DockBuilderDockWindow("Joints", left_top);
    ImGui::DockBuilderDockWindow("Sensors", left_top);
    ImGui::DockBuilderDockWindow("Profiler", right_bottom);
    ImGui::DockBuilderDockWindow("Physics", right_bottom);
    ImGui::DockBuilderDockWindow("Plugins", right_bottom);
    ImGui::DockBuilderDockWindow("Plots", bottom);
    ImGui::DockBuilderDockWindow("Messages", below_view);
    ImGui::DockBuilderDockWindow("Library", below_view);
    ImGui::DockBuilderFinish(dockspace_id);
    library_node_ = below_view;
    library_height_ = ImGui::DockBuilderGetNode(below_view)->SizeRef.y;
}

/**
 * @brief _fit_library gives the library a share of the height of the window, also when the window is maximized: ImGui keeps the
 *        pixels of the panels, and gives the rest to the 3D view. It stops when the user changes the height, until the layout is reset.
 */
void MujocoGui::_fit_library()
{
    if (library_node_ == 0 || !show_library_)
        return;
    ImGuiDockNode* node = ImGui::DockBuilderGetNode(library_node_);
    const ImGuiDockNode* parent = node ? node->ParentNode : nullptr;
    // The user moved the panels, or the line between them and the 3D view
    if (!parent || parent->SplitAxis != ImGuiAxis_Y || !parent->ChildNodes[0]->HasCentralNodeChild
        || std::abs(node->SizeRef.y - library_height_) >= 1)
    {
        library_node_ = 0;
        return;
    }
    const ImGuiWindow* library = ImGui::FindWindowByName("Library");
    if (!library || library->DockId != library_node_)
        return;  // it is not there yet, or it is elsewhere
    // With the plots open, the 3D view still has more than half of what they leave
    library_height_ = std::floor(std::max(1.0f, std::min(0.35f * ImGui::GetMainViewport()->WorkSize.y, 0.45f * parent->Size.y)));
    node->SizeRef.y = library_height_;
}

void MujocoGui::_shortcuts(const Frame& frame)
{
    // Not while the user answers a dialog, or types in a text field
    if (ImGui::GetTopMostPopupModal())
        return;
    _file_shortcuts(frame);
    if (ImGui::GetIO().WantTextInput)
        return;
    const bool stepped = frame.statistics.stepped_by_program;
    if (ImGui::IsKeyPressed(ImGuiKey_Space, false) && !stepped)
        _request({true, false, false, -1});
    if (ImGui::IsKeyPressed(ImGuiKey_RightArrow, true) && !frame.statistics.running && !stepped)
        _request({false, true, false, -1});
    if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow, true) && frame.replay.active && !frame.statistics.running)
        _set_replay_time(frame.replay.time - frame.replay.timestep);
    if (ImGui::IsKeyPressed(ImGuiKey_Backspace, false))
        _request({false, false, true, -1});
    if (ImGui::IsKeyPressed(ImGuiKey_F5, false))
        _save_state();
    if (ImGui::IsKeyPressed(ImGuiKey_F9, false) && !frame.replay.active)
        _restore_state();
    if (ImGui::IsKeyPressed(ImGuiKey_Delete, false))
        _remove_selection(frame.m);
    if ((ImGui::IsKeyPressed(ImGuiKey_Slash, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadDivide, false))
        && !ImGui::GetIO().KeyMods && !ImGui::IsAnyItemActive() && !ImGui::IsMouseDown(ImGuiMouseButton_Left)
        && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup))
    {
        if (frame.local_body)
            local_view_ = 0;
        else if (object_.id < 0 && selected_body_ > 0 && selected_body_ < frame.m->nbody)
            local_view_ = selected_body_;
    }
    // Only a selected body has an eye. Alt+H also works without a selection.
    if (ImGui::IsKeyPressed(ImGuiKey_H, false) && !ImGui::IsAnyItemActive()
        && !ImGui::IsMouseDown(ImGuiMouseButton_Left) && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup))
    {
        const ImGuiKeyChord mods = ImGui::GetIO().KeyMods;
        if (mods == ImGuiMod_Alt)
        {
            scene_eye_ = 0;
            scene_eye_action_ = SceneEyeAction::SHOW_ALL;
        }
        else if ((mods == 0 || mods == ImGuiMod_Shift) && object_.id < 0 && selected_body_ > 0 && selected_body_ < frame.m->nbody)
        {
            scene_eye_ = selected_body_;
            scene_eye_action_ = mods == ImGuiMod_Shift ? SceneEyeAction::ISOLATE : SceneEyeAction::HIDE;
        }
    }
    // Not while something is dragged
    if (ImGui::GetIO().KeyCtrl && !ImGui::IsMouseDown(ImGuiMouseButton_Left))
    {
        if (ImGui::IsKeyPressed(ImGuiKey_Z, true))
            ImGui::GetIO().KeyShift ? _redo() : _undo();
        if (ImGui::IsKeyPressed(ImGuiKey_Y, true))
            _redo();
        if (ImGui::IsKeyPressed(ImGuiKey_D, false))
            _duplicate_selection(frame.m);
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) && library_drag_.object.empty())  // Esc also cancels a drag
    {
        if (tool_ != Tool::MEASURE)
            deselect();
        else if (!measured_body_.empty())
            measured_body_.clear();
        else
            _choose_tool(Tool::SELECT);
    }
    if (!frame.capture_busy)
    {
        if (ImGui::IsKeyPressed(ImGuiKey_F12, false))
            _request_capture(CaptureRequest::Action::SCREENSHOT);
        if (ImGui::IsKeyPressed(ImGuiKey_F10, false))
            _request_capture(frame.recording ? CaptureRequest::Action::STOP_RECORDING
                                             : CaptureRequest::Action::RECORD_MP4);
    }
    // Tools of the gizmo: Q and W as in Omniverse, R and S as in Blender
    if (!ImGui::GetIO().KeyCtrl)
    {
        if (ImGui::IsKeyPressed(ImGuiKey_Q, false))
            _choose_tool(Tool::SELECT);
        if (ImGui::IsKeyPressed(ImGuiKey_W, false))
            _choose_tool(Tool::MOVE);
        if (ImGui::IsKeyPressed(ImGuiKey_R, false))
            _choose_tool(Tool::ROTATE);
        if (ImGui::IsKeyPressed(ImGuiKey_S, false))
            _choose_tool(Tool::SCALE);
        if (ImGui::IsKeyPressed(ImGuiKey_M, false))
            _choose_tool(Tool::MEASURE);
        if (ImGui::IsKeyPressed(ImGuiKey_F, false))
            _fit_view(frame.m);
        // Of the numeric keypad, as in Blender, or not
        if ((ImGui::IsKeyPressed(ImGuiKey_5, false) || ImGui::IsKeyPressed(ImGuiKey_Keypad5, false)) && frame.cam.type != mjCAMERA_FIXED)
            _call([flag = !frame.cam.orthographic](Simulator& sim) { sim.set_orthographic_view(flag); });
    }
}


//--------------------------------------------------------------------------------------------------
// Files
//--------------------------------------------------------------------------------------------------

void MujocoGui::_file_menu(const Frame& frame)
{
    using Action = FileRequest::Action;
    const bool editor = _document().editor;
    if (editor)
    {
        if (ImGui::MenuItem("New", "Ctrl+N"))
            _leave_model(Action::NEW);
        if (ImGui::MenuItem("Open...", "Ctrl+O"))
            _leave_model(Action::OPEN);
        _recent_menu();
        ImGui::Separator();
    }
    if (ImGui::MenuItem("Save", "Ctrl+S"))
        _save(frame, false);
    if (ImGui::MenuItem("Save as...", "Ctrl+Shift+S"))
        _save(frame, true);
    const mjModel* m = frame.m;
    const int selected = object_.id >= 0 ? object_body(m, object_.type, object_.id) : selected_body_;
    const int root = selected > 0 ? m->body_rootid[selected] : -1;
    const bool has_robot = root > 0 && mj_id2name(m, mjOBJ_BODY, root);
    if (ImGui::MenuItem(has_robot ? ("Save only " + body_label(m, root) + " as...###save_robot").c_str() : "Save only the robot as...###save_robot",
                        nullptr, false, has_robot))
        _save_robot(m, root);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip(has_robot ? "The robot, or the object, without the rest of the scene, to add it to others.\nThe Library shows it if its folder is there"
                                    : "Select a robot, or an object, first");
    if (editor)
    {
        ImGui::Separator();
        if (ImGui::MenuItem("Quit"))
            _leave_model(Action::QUIT);
    }
}

void MujocoGui::_recent_menu()
{
    if (!ImGui::BeginMenu("Open recent", !file_history_.recent().empty()))
        return;
    if (ImGui::IsWindowAppearing())
    {
        // Those that still exist
        recent_files_ = file_history_.recent();
        std::erase_if(recent_files_, [](const std::string& file) {
            std::error_code error;
            return !std::filesystem::exists(file, error);
        });
    }
    for (const std::string& file : recent_files_)
    {
        const std::filesystem::path path(file);
        ImGui::PushID(file.c_str());
        if (ImGui::MenuItem(path.filename().string().c_str(), short_folder(path.parent_path().string()).c_str()))
            _leave_model(FileRequest::Action::OPEN, file);
        ImGui::PopID();
    }
    if (recent_files_.empty())
        ImGui::TextDisabled("They do not exist any more");
    ImGui::Separator();
    if (ImGui::MenuItem("Clear the list"))
        _call([](Simulator& sim) { sim.clear_recent_files(); }, "The list was not cleared");
    ImGui::EndMenu();
}

void MujocoGui::_load_plugin(const std::string& file)
{
    _call([this, file](Simulator& sim) {
        const std::string name = plugin_name(file);
        if (!is_stage_plugin(file))
        {
            std::string names;
            for (const std::string& loaded : sim.load_mujoco_plugins(file))
                names += (names.empty() ? "" : ", ") + loaded;
            show_message("The models can use " + names, file, false);
            return;
        }
        sim.load_plugin(name, file);
        show_message("Loaded the plugin " + name, file, false);
    }, "The plugin was not loaded");
}

/**
 * @brief _plugins_menu is the menu of the plugins: those that are loaded, with a mark, and those that were loaded before. A
 *        click loads or removes them.
 */
void MujocoGui::_plugins_menu()
{
    if (ImGui::IsWindowAppearing())
    {
        recent_plugins_ = file_history_.recent_plugins();
        std::erase_if(recent_plugins_, [](const std::string& file) {
            std::error_code error;
            return !std::filesystem::exists(file, error);
        });
    }
    if (ImGui::MenuItem("Load plugin..."))
        _open_file_dialog(FileRequest::Action::PLUGIN,
                          recent_plugins_.empty() ? "" : std::filesystem::path(recent_plugins_.front()).parent_path().string(), "");
    ImGui::SetItemTooltip("A plugin runs its code in this program: load only those that you trust");
    ImGui::Separator();
    const std::vector<LoadedPlugin> loaded = _document().plugins;
    for (const LoadedPlugin& plugin : loaded)
    {
        ImGui::PushID((plugin.name + plugin.file).c_str());
        const std::string where = plugin.file.empty() ? "Of this program"
                                                      : short_folder(std::filesystem::path(plugin.file).parent_path().string());
        const bool of_mujoco = !plugin.mujoco_names.empty();
        if (ImGui::MenuItem(plugin.name.c_str(), where.c_str(), true, !plugin.file.empty() && !of_mujoco))
            _call([name = plugin.name](Simulator& sim) { sim.remove_plugin(name); }, "The plugin was not removed");
        if (of_mujoco && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        {
            std::string names;
            for (const std::string& name : plugin.mujoco_names)
                names += "\n" + name;
            ImGui::SetTooltip("%s\nThe models can use these plugins of MuJoCo, until the program ends:%s", plugin.file.c_str(), names.c_str());
        }
        else if (!plugin.file.empty())
            ImGui::SetItemTooltip("%s\nClick to stop it and remove it", plugin.file.c_str());
        ImGui::PopID();
    }
    bool has_others = false;
    for (const std::string& file : recent_plugins_)
    {
        if (std::any_of(loaded.begin(), loaded.end(), [&](const LoadedPlugin& plugin) { return plugin.file == file; }))
            continue;
        has_others = true;
        ImGui::PushID(file.c_str());
        if (ImGui::MenuItem(plugin_name(file).c_str(), short_folder(std::filesystem::path(file).parent_path().string()).c_str()))
            _load_plugin(file);
        ImGui::SetItemTooltip("%s\nClick to load it", file.c_str());
        ImGui::PopID();
    }
    if (loaded.empty() && !has_others)
        ImGui::TextDisabled("There are no plugins");
    if (has_others)
    {
        ImGui::Separator();
        if (ImGui::MenuItem("Clear the list"))
            _call([](Simulator& sim) { sim.clear_recent_plugins(); }, "The list was not cleared");
        ImGui::SetItemTooltip("Those that are loaded stay");
    }
}

void MujocoGui::_file_shortcuts(const Frame& frame)
{
    const ImGuiIO& io = ImGui::GetIO();
    if (!io.KeyCtrl)
        return;
    if (ImGui::IsKeyPressed(ImGuiKey_S, false))
        _save(frame, io.KeyShift);
    if (!_document().editor)
        return;
    if (ImGui::IsKeyPressed(ImGuiKey_O, false))
        _leave_model(FileRequest::Action::OPEN);
    if (ImGui::IsKeyPressed(ImGuiKey_N, false))
        _leave_model(FileRequest::Action::NEW);
}

void MujocoGui::_leave_model(const FileRequest::Action& action, const std::string& file)
{
    pending_ = action;
    pending_file_ = file;
    if (_document().modified)
        ask_changes_ = true;
    else
        _continue_pending();
}

void MujocoGui::_continue_pending()
{
    const FileRequest::Action action = std::exchange(pending_, FileRequest::Action::NONE);
    pending_after_save_ = false;
    if (action == FileRequest::Action::OPEN && !pending_file_.empty())
        _request_file(action, pending_file_);
    else if (action == FileRequest::Action::OPEN)
        _open_file_dialog(action, std::filesystem::path(_document().file).parent_path().string(), "");
    else if (action != FileRequest::Action::NONE)
        _request_file(action);
}

/**
 * @brief _open_dropped asks whether to add the model whose file was dropped on the window, or to open it. A mesh can only be
 *        added. A recording is opened, and also a model during a replay. It then asks about the changes that are not saved.
 */
void MujocoGui::_open_dropped(const std::vector<std::string>& files, const bool& replaying)
{
    if (ImGui::GetTopMostPopupModal())
        show_message("Not opened: close the dialog first", "Then drop the file again", true);
    else if (files.size() > 1)
        show_message("Not opened: drop only one file", "To add several models, drop them one by one", true);
    else if (is_mesh(files[0]) && replaying)
        show_message("Not added: a recording is being replayed", "", true);
    else if (!can_open(files[0]) && !is_mesh(files[0]))
        show_message("Not opened: it is not an XML file",
                     "Drop here a model in MuJoCo's format (MJCF), a mesh (.stl, .obj, .msh), or a recording of a simulation "
                     "(.mjrec)", true);
    else if ((is_model(files[0]) && !replaying) || is_mesh(files[0]))
        _ask_to_add(files[0], true);
    else
        _leave_model(FileRequest::Action::OPEN, files[0]);
}

/**
 * @brief _ask_to_add opens the window to add a model or a mesh to the scene, with a name taken from its file.
 */
void MujocoGui::_ask_to_add(const std::string& file, const bool& dropped)
{
    model_to_add_ = ModelToAdd();
    model_to_add_.file = file;
    const std::filesystem::path path(file);
    model_to_add_.is_mesh = is_mesh(path);
    if (model_to_add_.is_mesh)
    {
        double size = 0;
        try
        {
            read_mesh_box(file, model_to_add_.low, model_to_add_.high);
        }
        catch (const std::exception& e)
        {
            show_message("Not added: " + path.filename().string() + " is not a valid mesh", e.what(), true);
            return;
        }
        for (int k = 0; k < 3; k++)
            size = std::max(size, model_to_add_.high[k] - model_to_add_.low[k]);
        model_to_add_.unit = size > 3 ? 2 : 0;  // a guess: few objects are larger than 3 m, and many files are in millimeters
    }
    model_to_add_.dropped = dropped && !model_to_add_.is_mesh;
    model_to_add_.open_popup = true;
    std::snprintf(model_to_add_.name, sizeof(model_to_add_.name), "%s",
                  model_to_add_.is_mesh ? path.stem().string().c_str() : name_of_model(path).c_str());
}

/**
 * @brief _add_model_window asks for the name of the model that is added to the scene, or for that of a mesh and its units. If
 *        the file of a model was dropped on the window, it can be opened instead.
 */
void MujocoGui::_add_model_window(const Frame& frame)
{
    ModelToAdd& model = model_to_add_;
    const char* title = "Add to the scene";
    if (std::exchange(model.open_popup, false))
        ImGui::OpenPopup(title);
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    if (!ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove))
        return;
    const float em = ImGui::GetFontSize();
    ImGui::TextUnformatted(std::filesystem::path(model.file).filename().string().c_str());
    ImGui::SameLine();
    ImGui::TextDisabled("%s", short_folder(std::filesystem::path(model.file).parent_path().string()).c_str());
    ImGui::Spacing();
    auto label = [&](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(4.5f * em);
        ImGui::SetNextItemWidth(22 * em);
    };
    label("Name");
    if (ImGui::IsWindowAppearing())
        ImGui::SetKeyboardFocusHere();
    bool add = ImGui::InputText("##name", model.name, sizeof(model.name),
                                ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll);
    const double scale = MESH_UNITS[model.unit].scale;
    if (model.is_mesh)
    {
        label("Units");
        if (ImGui::BeginCombo("##units", MESH_UNITS[model.unit].name))
        {
            for (int i = 0; i < IM_ARRAYSIZE(MESH_UNITS); i++)
                if (ImGui::Selectable(MESH_UNITS[i].name, i == model.unit))
                    model.unit = i;
            ImGui::EndCombo();
        }
        ImGui::SetItemTooltip("Those of the file, which does not say them");
        label("Size");
        ImGui::Text("%.4g x %.4g x %.4g m", scale * (model.high[0] - model.low[0]), scale * (model.high[1] - model.low[1]),
                    scale * (model.high[2] - model.low[2]));
    }
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 30 * em);
    if (model.is_mesh)
        ImGui::TextWrapped("It collides as its convex hull: without its holes. Its colors and textures are not used.");
    else if (is_environment_file(model.file))
        ImGui::TextWrapped("The names of its bodies, joints, etc. start with \"%s_\". It replaces the floor and the lights of the scene.",
                           model.name);
    else
        ImGui::TextWrapped("The names of its bodies, joints, etc. start with \"%s_\". Its floor, its lights and its cameras are not added.",
                           model.name);
    ImGui::PopTextWrapPos();
    ImGui::PopStyleColor();
    ImGui::Spacing();

    const ImVec2 button_size(7 * em, 0);
    ImGui::BeginDisabled(model.name[0] == 0);
    ImGui::PushStyleColor(ImGuiCol_Button, color(ACCENT, 0.55f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color(ACCENT, 0.75f));
    add |= ImGui::Button("Add", button_size);
    ImGui::PopStyleColor(2);
    ImGui::EndDisabled();
    if (model.dropped)
    {
        ImGui::SameLine();
        if (ImGui::Button("Open instead", ImVec2(9 * em, 0)))
        {
            _leave_model(FileRequest::Action::OPEN, model.file);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SetItemTooltip("Close this scene, and edit the file");
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel", button_size) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        ImGui::CloseCurrentPopup();
    else if (add && model.name[0])
    {
        SceneEdit edit;
        edit.action = model.is_mesh ? SceneEdit::Action::ADD : SceneEdit::Action::ADD_MODEL;
        edit.type = mjOBJ_BODY;
        edit.name = model.name;
        edit.file = model.file;
        if (model.is_mesh)
        {
            edit.shape = mjGEOM_MESH;
            edit.scale = scale;
            // The center of its base if the origin of the file is out of it, e.g., in a part of an assembly
            bool is_far = false;
            for (int k = 0; k < 3; k++)
                is_far |= model.low[k] > 0 || model.high[k] < 0;
            for (int k = 0; k < 3; k++)
            {
                edit.origin[k] = !is_far ? 0 : k == 2 ? model.low[2] : 0.5 * (model.low[k] + model.high[k]);
                edit.low[k] = scale * (model.low[k] - edit.origin[k]);
                edit.high[k] = scale * (model.high[k] - edit.origin[k]);
            }
            std::copy(OBJECT_COLOR, OBJECT_COLOR + 4, edit.rgba);
        }
        mju_copy3(edit.pos, frame.cam.lookat);
        _request_edit(edit);
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

/**
 * @brief _save saves the model in its file, or asks for one. The file that the model was loaded from is only written if
 *        the user chooses it, since MuJoCo does not keep its comments nor its includes.
 */
void MujocoGui::_save(const Frame& frame, const bool& as)
{
    const Document document = _document();
    if (document.saved && !as)
    {
        _request_file(FileRequest::Action::SAVE, document.file);
        return;
    }
    const std::filesystem::path file(document.file);
    std::string name = file.filename().string();
    if (name.empty())
    {
        for (const char c : std::string(frame.m->names))  // the name of the model, without what a file cannot have
            name += std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' ? c : '_';
        name = (name.empty() ? "scene" : name) + ".xml";
    }
    else if (!document.saved)
        name = file.stem().string() + "_edited.xml";
    _open_file_dialog(FileRequest::Action::SAVE, file.parent_path().string(), name);
}

/**
 * @brief _save_robot asks for the file of a robot, or an object, to save it without the rest of the scene (Simulator::save_robot()).
 */
void MujocoGui::_save_robot(const mjModel* m, const int& body)
{
    robot_to_save_ = mj_id2name(m, mjOBJ_BODY, body);
    std::string name;
    for (const char c : robot_to_save_)
        name += std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' ? c : '_';
    // Where the library finds it
    std::string folder;
    std::error_code error;
    for (const std::string& path : file_history_.library_folders())
        if (folder.empty() && std::filesystem::is_directory(path, error))
            folder = path;
    _open_file_dialog(FileRequest::Action::SAVE_ROBOT, folder.empty() ? std::filesystem::path(_document().file).parent_path().string() : folder,
                      name + ".xml");
}

/**
 * @brief _file_windows draws the dialogs of the File menu: to choose a file, and to ask about the changes that are not
 *        saved.
 */
void MujocoGui::_file_windows(const Frame& frame)
{
    using Action = FileRequest::Action;
    const Document document = _document();
    is_editor_ = document.editor;
    SaveResult result;
    bool quit_asked;
    std::vector<std::string> dropped_files;
    std::string file_to_open;
    {
        std::lock_guard<std::mutex> lock(requests_mutex_);
        result = std::exchange(save_result_, SaveResult::NONE);
        quit_asked = std::exchange(quit_asked_, false);
        dropped_files = std::exchange(dropped_files_, {});
        file_to_open = std::exchange(file_to_open_, {});
    }
    if (!file_to_open.empty())
    {
        if (ImGui::GetTopMostPopupModal())
            show_message("Not opened: close the dialog first", "Then open the file again", true);
        else
            _leave_model(Action::OPEN, file_to_open);
    }
    if (!dropped_files.empty())
        _open_dropped(dropped_files, frame.replay.active);
    if (quit_asked)
        _leave_model(Action::QUIT);
    if (pending_after_save_ && result == SaveResult::SAVED)
        _continue_pending();
    else if (result == SaveResult::FAILED)
    {
        pending_ = Action::NONE;
        pending_after_save_ = false;
    }

    const ImVec2 center = ImGui::GetMainViewport()->GetCenter();
    const ImVec2 button_size(ImGui::GetFontSize() * 7, 0);
    const char* changes_title = "Changes not saved";
    if (std::exchange(ask_changes_, false))
        ImGui::OpenPopup(changes_title);
    ImGui::SetNextWindowPos(center, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal(changes_title, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove))
    {
        const std::string name = std::filesystem::path(document.file).filename().string();
        ImGui::Text("%s has changes that are not saved.", name.empty() ? "The new scene" : name.c_str());
        ImGui::Spacing();
        if (ImGui::Button("Save", button_size))
        {
            pending_after_save_ = true;
            if (document.saved)
                _request_file(Action::SAVE, document.file);
            else
                save_asked_ = true;  // the other dialog, once this one is closed
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Don't save", button_size))
        {
            _continue_pending();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel", button_size) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            pending_ = Action::NONE;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    if (std::exchange(save_asked_, false))
        _save(frame, false);

    _file_dialog();
    _add_model_window(frame);
}


//--------------------------------------------------------------------------------------------------
// The dialog to choose a file
//--------------------------------------------------------------------------------------------------

namespace
{
enum class FileIcon { FOLDER, MODEL, RECORDING, IMAGE, RECENT, HOME, PROGRAM, FAVORITE, PLUGIN, OTHER };

/**
 * @brief draw_file_icon draws an icon in a square, as those of the Scene panel (the font has no icons).
 */
void draw_file_icon(const FileIcon& icon, const ImVec2& corner, const float& size)
{
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImVec2 c = corner + ImVec2(0.5f * size, 0.5f * size);
    auto at = [&](const float& x, const float& y) { return c + ImVec2(x * size, y * size); };
    const float line = std::max(1.0f, 0.075f * size);
    const ImU32 gray = ImGui::GetColorU32(ImGuiCol_Text, 0.75f);
    const ImU32 blue = ImGui::GetColorU32(color(ACCENT));
    switch (icon)
    {
    case FileIcon::FOLDER:
        draw->AddRectFilled(at(-0.42f, -0.34f), at(0.0f, 0.0f), blue, 0.08f * size);
        draw->AddRectFilled(at(-0.42f, -0.22f), at(0.42f, 0.34f), blue, 0.08f * size);
        break;
    case FileIcon::MODEL:  // a cube
    {
        ImVec2 hexagon[6];
        for (int i = 0; i < 6; i++)
            hexagon[i] = at(0.42f * std::cos(IM_PI * (0.5f + i / 3.0f)), 0.42f * std::sin(IM_PI * (0.5f + i / 3.0f)));
        draw->AddPolyline(hexagon, 6, gray, line, ImDrawFlags_Closed);
        for (const int i : {0, 2, 4})
            draw->AddLine(c, hexagon[i], gray, line);
        break;
    }
    case FileIcon::RECORDING:
        draw->AddCircle(c, 0.42f * size, RECORDING, 0, line);
        draw->AddTriangleFilled(at(-0.13f, -0.2f), at(-0.13f, 0.2f), at(0.22f, 0), RECORDING);
        break;
    case FileIcon::IMAGE:  // a mountain and the sun
        draw->AddRect(at(-0.42f, -0.34f), at(0.42f, 0.34f), gray, 0.08f * size, line);
        draw->AddTriangleFilled(at(-0.3f, 0.24f), at(-0.02f, -0.12f), at(0.28f, 0.24f), gray);
        draw->AddCircleFilled(at(0.22f, -0.14f), 0.08f * size, gray);
        break;
    case FileIcon::RECENT:  // a clock
        draw->AddCircle(c, 0.4f * size, gray, 0, line);
        draw->AddLine(c, at(0, -0.26f), gray, line);
        draw->AddLine(c, at(0.18f, 0.08f), gray, line);
        break;
    case FileIcon::HOME:
        draw->AddTriangleFilled(at(-0.46f, 0.0f), at(0, -0.42f), at(0.46f, 0.0f), gray);
        draw->AddRectFilled(at(-0.3f, -0.02f), at(-0.09f, 0.38f), gray);
        draw->AddRectFilled(at(0.09f, -0.02f), at(0.3f, 0.38f), gray);
        draw->AddRectFilled(at(-0.1f, -0.02f), at(0.1f, 0.1f), gray);
        break;
    case FileIcon::PROGRAM:  // a terminal
        draw->AddRect(at(-0.42f, -0.34f), at(0.42f, 0.34f), gray, 0.08f * size, line);
        draw->AddLine(at(-0.24f, -0.14f), at(-0.08f, 0), gray, line);
        draw->AddLine(at(-0.08f, 0), at(-0.24f, 0.14f), gray, line);
        draw->AddLine(at(0.02f, 0.16f), at(0.24f, 0.16f), gray, line);
        break;
    case FileIcon::PLUGIN:  // a plug
        draw->AddRectFilled(at(-0.2f, -0.42f), at(-0.08f, -0.12f), gray);
        draw->AddRectFilled(at(0.08f, -0.42f), at(0.2f, -0.12f), gray);
        draw->AddRectFilled(at(-0.32f, -0.14f), at(0.32f, 0.16f), gray, 0.1f * size);
        draw->AddLine(at(0, 0.14f), at(0, 0.44f), gray, 1.5f * line);
        break;
    case FileIcon::OTHER:  // a sheet with lines
        draw->AddRect(at(-0.32f, -0.42f), at(0.32f, 0.42f), gray, 0.08f * size, line);
        for (const float y : {-0.18f, 0.0f, 0.18f})
            draw->AddLine(at(-0.16f, y), at(0.16f, y), gray, line);
        break;
    case FileIcon::FAVORITE:
        draw_star(c, 0.46f * size, ImGui::GetColorU32(color(SELECTION)), true);
        break;
    }
}

FileIcon icon_of(const std::string& file)
{
    const std::filesystem::path path(file);
    return is_plugin_file(path) ? FileIcon::PLUGIN : is_image(path) ? FileIcon::IMAGE : is_model(path) || is_mesh(path) ? FileIcon::MODEL
           : can_open(path) ? FileIcon::RECORDING : FileIcon::OTHER;
}

std::string size_text(const std::uintmax_t& size)
{
    const double bytes = static_cast<double>(size);
    char text[32];
    if (size < 1000)
        std::snprintf(text, sizeof(text), "%d B", static_cast<int>(size));
    else if (bytes < 1e6)
        std::snprintf(text, sizeof(text), "%.0f kB", bytes / 1e3);
    else if (bytes < 1e9)
        std::snprintf(text, sizeof(text), "%.1f MB", bytes / 1e6);
    else
        std::snprintf(text, sizeof(text), "%.1f GB", bytes / 1e9);
    return text;
}

std::string date_text(const std::time_t& time)
{
    auto local_time = [](const std::time_t& t) {
        std::tm local{};
#ifdef _WIN32
        localtime_s(&local, &t);
#else
        localtime_r(&t, &local);
#endif
        return local;
    };
    const std::tm date = local_time(time);
    const std::time_t now = std::time(nullptr);
    const std::tm today = local_time(now), yesterday = local_time(now - 24 * 3600);
    auto same_day = [&](const std::tm& day) { return day.tm_year == date.tm_year && day.tm_yday == date.tm_yday; };
    char text[32];
    std::strftime(text, sizeof(text),
                  same_day(today) ? "Today %H:%M" : (same_day(yesterday) ? "Yesterday %H:%M" : "%d %b %Y"), &date);
    return text;
}

std::time_t modification_time(const std::filesystem::path& file)
{
    // The clock of the files is another one, and not all the compilers have std::chrono::clock_cast()
    using FileClock = std::filesystem::file_time_type::clock;
    std::error_code error;
    const auto time = std::filesystem::last_write_time(file, error);
    if (error)
        return 0;
    return std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now()
        + std::chrono::duration_cast<std::chrono::system_clock::duration>(time - FileClock::now()));
}
}  // namespace

void MujocoGui::_open_file_dialog(const FileRequest::Action& action, const std::string& folder, const std::string& name)
{
    const bool saving = is_saving(action);
    const std::string last_folder = file_dialog_.folder;
    file_dialog_ = FileDialog();
    FileDialog& dialog = file_dialog_;
    dialog.action = action;
    dialog.open_popup = true;
    dialog.focus_name = saving;
    dialog.focus_search = !saving;
    std::snprintf(dialog.name, sizeof(dialog.name), "%s", name.c_str());

    std::error_code error;
    const std::filesystem::path program = std::filesystem::current_path(error);
    if (!saving && action != FileRequest::Action::LIBRARY_FOLDER && action != FileRequest::Action::SETTING
        && action != FileRequest::Action::FONT)
        dialog.places.push_back({"Recent", "", static_cast<int>(FileIcon::RECENT)});
    if (!home_folder().empty())
        dialog.places.push_back({"Home", home_folder(), static_cast<int>(FileIcon::HOME)});
    if (!program.empty())
    {
        dialog.places.push_back({"Working folder", program.string(), static_cast<int>(FileIcon::PROGRAM)});
        if (std::filesystem::is_directory(program / "captures", error))
            dialog.places.push_back({"Captures", (program / "captures").string(), static_cast<int>(FileIcon::RECORDING)});
    }

    // The folder of the model, or the last one, or the recent files, or the folder of the program
    for (const std::string& start : {folder, last_folder})
        if (!start.empty() && _read_folder(start))
            return;
    if (saving || !_read_recent())
        _read_folder(program.string());
}

/// Whether the dialog shows a file
bool MujocoGui::_is_in_dialog(const std::filesystem::path& file) const
{
    if (file_dialog_.action != FileRequest::Action::SETTING)
        return is_shown(file_dialog_.action, file);
    const std::string extension = lower_case(file.extension().string());
    return setting_extensions_.empty()
           || std::any_of(setting_extensions_.begin(), setting_extensions_.end(),
                          [&extension](const std::string& e) { return lower_case(e) == extension; });
}

/**
 * @brief _read_folder shows a folder in the dialog: its folders, and the files that can be opened.
 * @return false if it cannot be read. The dialog then stays in the previous one, and says why.
 */
bool MujocoGui::_read_folder(const std::string& folder)
{
    namespace fs = std::filesystem;
    FileDialog& dialog = file_dialog_;
    std::error_code error;
    const fs::path path = fs::weakly_canonical(folder, error);
    std::vector<FileDialog::Entry> entries;
    fs::directory_iterator it(path, fs::directory_options::skip_permission_denied, error);
    for (; !error && it != fs::directory_iterator(); it.increment(error))
    {
        std::error_code ignored;
        const std::string name = it->path().filename().string();
        const bool is_folder = it->is_directory(ignored);
        if (name.empty() || name[0] == '.' || (!is_folder && !_is_in_dialog(it->path())))
            continue;
        const std::uintmax_t size = is_folder ? 0 : it->file_size(ignored);
        entries.push_back({name, it->path().string(), is_folder, modification_time(it->path()), ignored ? 0 : size});
    }
    if (error)
    {
        dialog.error = "The folder cannot be read: " + error.message();
        return false;
    }
    dialog.folder = path.string();
    dialog.recent = false;
    dialog.entries = std::move(entries);
    _folder_changed();
    return true;
}

/**
 * @brief _read_recent shows the recent files in the dialog.
 * @return false if there are none.
 */
bool MujocoGui::_read_recent()
{
    namespace fs = std::filesystem;
    FileDialog& dialog = file_dialog_;
    std::vector<FileDialog::Entry> entries;
    for (const std::string& file : dialog.action == FileRequest::Action::PLUGIN ? file_history_.recent_plugins() : file_history_.recent())
    {
        std::error_code error;
        const fs::path path(file);
        const std::uintmax_t size = fs::file_size(path, error);
        if (!error && _is_in_dialog(path))
            entries.push_back({path.filename().string(), file, false, modification_time(path), size});
    }
    if (entries.empty())
        return false;
    dialog.recent = true;
    dialog.entries = std::move(entries);
    _folder_changed();
    return true;
}

void MujocoGui::_folder_changed()
{
    FileDialog& dialog = file_dialog_;
    dialog.shown_changed = true;
    dialog.selected.clear();
    dialog.search[0] = 0;
    dialog.type_folder = false;
    dialog.error.clear();
    dialog.replace.clear();
}

/**
 * @brief _go_to shows another folder in the dialog (empty: the recent files), which can go back to this one.
 */
void MujocoGui::_go_to(const std::string& folder)
{
    FileDialog& dialog = file_dialog_;
    const std::string previous = dialog.recent ? "" : dialog.folder;
    if (!(folder.empty() ? _read_recent() : _read_folder(folder)))
    {
        if (folder.empty())
            dialog.error = "There are no recent files";
        return;
    }
    if (previous != (dialog.recent ? "" : dialog.folder))
    {
        dialog.back.push_back(previous);
        dialog.forward.clear();
    }
    dialog.focus_search = !is_saving(dialog.action);
}

/**
 * @brief _go_back goes to the folder before this one, or to the one after it if it went back.
 */
void MujocoGui::_go_back(const bool& forward)
{
    FileDialog& dialog = file_dialog_;
    std::vector<std::string>& from = forward ? dialog.forward : dialog.back;
    std::vector<std::string>& to = forward ? dialog.back : dialog.forward;
    if (from.empty())
        return;
    const std::string previous = dialog.recent ? "" : dialog.folder;
    const std::string folder = from.back();
    from.pop_back();
    if (folder.empty() ? _read_recent() : _read_folder(folder))
        to.push_back(previous);
    dialog.focus_search = !is_saving(dialog.action);
}

/**
 * @brief _folder_bar draws the folder of the dialog: each part goes to its folder, and a click in the rest writes the path.
 * @return The folder or the file where it was asked to go (empty: none).
 */
std::string MujocoGui::_folder_bar(const float& width)
{
    namespace fs = std::filesystem;
    FileDialog& dialog = file_dialog_;
    const ImGuiStyle& style = ImGui::GetStyle();
    std::string go_to;
    if (dialog.type_folder)
    {
        ImGui::SetNextItemWidth(width);
        const bool focus = std::exchange(dialog.focus_folder, false);
        if (focus)
            ImGui::SetKeyboardFocusHere();
        if (ImGui::InputText("##folder", dialog.folder_text, sizeof(dialog.folder_text),
                             ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll))
        {
            go_to = dialog.folder_text;
            if (go_to == "~" || go_to.rfind("~/", 0) == 0)
                go_to = home_folder() + go_to.substr(1);
            else if (!go_to.empty())
                go_to = (fs::path(dialog.folder) / go_to).string();
        }
        else if (!focus && ImGui::IsItemDeactivated())
            dialog.type_folder = false;
        return go_to;
    }

    // The parts, from the home folder if it is there
    std::vector<std::pair<std::string, std::string>> parts;  // name, path
    if (dialog.recent)
        parts.push_back({"Recent files", ""});
    else
    {
        const std::string home = home_folder();
        const bool in_home = short_folder(dialog.folder) != dialog.folder;
        const fs::path folder(dialog.folder);
        fs::path path = in_home ? fs::path(home) : folder.root_path();
        parts.push_back({in_home ? "Home" : path.string(), path.string()});
        for (const fs::path& name : in_home ? folder.lexically_relative(home) : folder.relative_path())
            if (!name.empty() && name != ".")
            {
                path /= name;
                parts.push_back({name.string(), path.string()});
            }
    }
    const float separator = 0.9f * ImGui::GetFontSize();
    auto width_of = [&](const std::string& name) {
        return ImGui::CalcTextSize(name.c_str()).x + 2 * style.FramePadding.x + separator;
    };
    // The last ones that fit, with some room to click
    std::size_t first = parts.size() - 1;
    float used = width_of(parts[first].first) + 2 * ImGui::GetFontSize();
    while (first > 0 && used + width_of(parts[first - 1].first) + (first > 1 ? width_of("...") : 0) < width)
        used += width_of(parts[--first].first);

    const float height = ImGui::GetFrameHeight();
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, style.FrameRounding);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    const bool visible = ImGui::BeginChild("##parts", ImVec2(width, height), ImGuiChildFlags_None,
                                           ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor();
    if (visible)
    {
        ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(0, 0, 0, 0));
        for (std::size_t i = first > 0 ? first - 1 : 0; i < parts.size(); i++)
        {
            const bool hidden_ones = i < first;  // the last one of those that do not fit
            ImGui::PushID(static_cast<int>(i));
            if (ImGui::Button(hidden_ones ? "..." : parts[i].first.c_str()) && !dialog.recent)
                go_to = parts[i].second;
            if (hidden_ones)
                ImGui::SetItemTooltip("%s", parts[i].second.c_str());
            ImGui::PopID();
            ImGui::SameLine(0, 0);
            if (i + 1 < parts.size())
            {
                const ImVec2 p = ImGui::GetCursorScreenPos() + ImVec2(0.5f * separator, 0.5f * height);
                const float r = 0.2f * ImGui::GetFontSize();
                const ImVec2 arrow[3] = {p + ImVec2(-0.5f * r, -r), p + ImVec2(0.5f * r, 0), p + ImVec2(-0.5f * r, r)};
                ImGui::GetWindowDrawList()->AddPolyline(arrow, 3, ImGui::GetColorU32(ImGuiCol_TextDisabled), 1.5f);
                ImGui::Dummy(ImVec2(separator, height));
                ImGui::SameLine(0, 0);
            }
        }
        ImGui::PopStyleColor();
        const float rest = ImGui::GetContentRegionAvail().x;
        if (rest > 1 && ImGui::InvisibleButton("##type", ImVec2(rest, height)))
            _type_folder();
        if (rest > 1)
        {
            if (ImGui::IsItemHovered())
                ImGui::SetMouseCursor(ImGuiMouseCursor_TextInput);
            ImGui::SetItemTooltip("Write the path (Ctrl+L)");
        }
    }
    ImGui::EndChild();
    return go_to;
}

void MujocoGui::_type_folder()
{
    FileDialog& dialog = file_dialog_;
    dialog.type_folder = dialog.focus_folder = true;
    std::snprintf(dialog.folder_text, sizeof(dialog.folder_text), "%s", dialog.folder.c_str());
}

/**
 * @brief _file_places draws the places at the left of the dialog.
 */
void MujocoGui::_file_places(std::optional<std::string>& go_to)
{
    const FileDialog& dialog = file_dialog_;
    const float size = ImGui::GetTextLineHeight();
    auto place = [&](const std::string& name, const std::string& folder, const FileIcon& icon, const bool& selected) {
        const ImVec2 corner = ImGui::GetCursorScreenPos();
        ImGui::PushID(folder.c_str());
        ImGui::PushID(name.c_str());
        if (ImGui::Selectable("##place", selected))
            go_to = folder;
        ImGui::PopID();
        ImGui::PopID();
        if (!folder.empty())
            ImGui::SetItemTooltip("%s", folder.c_str());
        draw_file_icon(icon, corner, size);
        ImGui::GetWindowDrawList()->AddText(corner + ImVec2(1.5f * size, 0), ImGui::GetColorU32(ImGuiCol_Text), name.c_str());
    };
    for (const FileDialog::Place& p : dialog.places)
        place(p.name, p.folder, static_cast<FileIcon>(p.icon),
              p.folder.empty() ? dialog.recent : !dialog.recent && p.folder == dialog.folder);

    const std::vector<std::string> favorites = file_history_.favorites();
    if (favorites.empty())
        return;
    ImGui::Spacing();
    ImGui::TextDisabled("Favorites");
    for (const std::string& folder : favorites)
    {
        const std::string name = std::filesystem::path(folder).filename().string();
        place(name.empty() ? folder : name, folder, FileIcon::FAVORITE, !dialog.recent && folder == dialog.folder);
        ImGui::PushID(folder.c_str());
        if (ImGui::BeginPopupContextItem("##favorite", ImGuiPopupFlags_MouseButtonRight))
        {
            if (ImGui::MenuItem("Remove from the favorites"))
                _call([folder](Simulator& sim) { sim.set_favorite_folder(folder, false); }, "It was not removed");
            ImGui::EndPopup();
        }
        ImGui::PopID();
    }
}

/**
 * @brief _file_table draws the files of the dialog.
 * @return The one that was opened with a double click (nullptr: none).
 */
const MujocoGui::FileDialog::Entry* MujocoGui::_file_table(const float& height)
{
    FileDialog& dialog = file_dialog_;
    const float em = ImGui::GetFontSize();
    const bool narrow = ImGui::GetContentRegionAvail().x < 26 * em;
    const FileDialog::Entry* opened = nullptr;
    const ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersOuter | ImGuiTableFlags_Hideable
                                  | ImGuiTableFlags_NoSavedSettings | ImGuiTableFlags_Resizable
                                  | (dialog.recent ? ImGuiTableFlags_None : ImGuiTableFlags_Sortable);
    if (!ImGui::BeginTable(dialog.recent ? "##recent" : "##files", 3, flags, ImVec2(0, height)))
        return nullptr;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch | ImGuiTableColumnFlags_NoHide
                                        | ImGuiTableColumnFlags_DefaultSort, 1.0f);
    if (dialog.recent)
        ImGui::TableSetupColumn("Folder", ImGuiTableColumnFlags_WidthStretch, 1.6f);
    else
        ImGui::TableSetupColumn("Size", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_PreferSortDescending, 5 * em);
    ImGui::TableSetupColumn("Modified", ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_PreferSortDescending, 8 * em);
    if (!dialog.recent)
        ImGui::TableSetColumnEnabled(1, !narrow);
    ImGui::TableSetColumnEnabled(2, !narrow);
    ImGui::TableHeadersRow();

    // What the search finds, in order. The recent files are from the last one.
    ImGuiTableSortSpecs* sort = ImGui::TableGetSortSpecs();
    if (std::exchange(dialog.shown_changed, false) || (sort && sort->SpecsDirty))
    {
        dialog.shown.clear();
        const std::string search = lower_case(dialog.search);
        for (std::size_t i = 0; i < dialog.entries.size(); i++)
            if (lower_case(dialog.entries[i].name).find(search) != std::string::npos)
                dialog.shown.push_back(i);
        if (sort && sort->SpecsCount > 0)
        {
            const int column = sort->Specs[0].ColumnIndex;
            const bool descending = sort->Specs[0].SortDirection == ImGuiSortDirection_Descending;
            std::stable_sort(dialog.shown.begin(), dialog.shown.end(), [&](const std::size_t& i, const std::size_t& j) {
                const FileDialog::Entry& a = dialog.entries[i];
                const FileDialog::Entry& b = dialog.entries[j];
                if (a.is_folder != b.is_folder)
                    return a.is_folder;
                const std::string name_a = lower_case(a.name), name_b = lower_case(b.name);
                if (column == 1 && a.size != b.size)
                    return descending ? a.size > b.size : a.size < b.size;
                if (column == 2 && a.time != b.time)
                    return descending ? a.time > b.time : a.time < b.time;
                return descending && column == 0 ? name_a > name_b : name_a < name_b;
            });
        }
        if (sort)
            sort->SpecsDirty = false;
    }

    const float size = ImGui::GetTextLineHeight();
    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(dialog.shown.size()));
    if (dialog.scroll_to_selected)
        for (std::size_t row = 0; row < dialog.shown.size(); row++)
            if (dialog.entries[dialog.shown[row]].path == dialog.selected)
                clipper.IncludeItemByIndex(static_cast<int>(row));
    while (clipper.Step())
        for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; row++)
        {
            const FileDialog::Entry& entry = dialog.entries[dialog.shown[static_cast<std::size_t>(row)]];
            const bool selected = entry.path == dialog.selected;
            ImGui::PushID(entry.path.c_str());
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            const ImVec2 corner = ImGui::GetCursorScreenPos();
            if (ImGui::Selectable("##file", selected, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick))
            {
                _select_file(entry);
                if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    opened = &entry;
            }
            if (selected && std::exchange(dialog.scroll_to_selected, false))
                ImGui::SetScrollHereY();
            draw_file_icon(entry.is_folder ? FileIcon::FOLDER : icon_of(entry.name), corner, size);
            ImGui::GetWindowDrawList()->AddText(corner + ImVec2(1.5f * size, 0), ImGui::GetColorU32(ImGuiCol_Text),
                                                entry.name.c_str());
            if (ImGui::TableNextColumn())
            {
                if (dialog.recent)
                    ImGui::TextDisabled("%s", short_folder(std::filesystem::path(entry.path).parent_path().string()).c_str());
                else if (!entry.is_folder)
                    ImGui::TextDisabled("%s", size_text(entry.size).c_str());
            }
            if (ImGui::TableNextColumn() && entry.time != 0)
                ImGui::TextDisabled("%s", date_text(entry.time).c_str());
            ImGui::PopID();
        }
    dialog.scroll_to_selected = false;
    if (dialog.shown.empty())
    {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", dialog.search[0] ? "Nothing has that name"
                                  : dialog.action == FileRequest::Action::LIBRARY_FOLDER ? "No folders"
                                  : dialog.action == FileRequest::Action::PLUGIN ? "No folders nor plugins"
                                  : dialog.action == FileRequest::Action::SETTING ? "No folders nor files of this type" : "No folders nor models");
    }
    ImGui::EndTable();
    return opened;
}

void MujocoGui::_select_file(const FileDialog::Entry& entry)
{
    FileDialog& dialog = file_dialog_;
    dialog.selected = entry.path;
    dialog.replace.clear();
    dialog.error.clear();
    if (!entry.is_folder && is_saving(dialog.action))
        std::snprintf(dialog.name, sizeof(dialog.name), "%s", entry.name.c_str());
}

/**
 * @brief _new_folder draws the button of the dialog to make a folder, and the window with its name. The dialog then goes to it.
 * @param open true to open the window, as the button does
 */
void MujocoGui::_new_folder(const bool& open, std::optional<std::string>& go_to)
{
    FileDialog& dialog = file_dialog_;
    const float em = ImGui::GetFontSize();
    if (ImGui::Button("New folder...") || open)
    {
        dialog.new_folder[0] = 0;
        dialog.new_folder_error.clear();
        ImGui::OpenPopup("##new_folder");
    }
    ImGui::SetItemTooltip("Make a folder in %s (Ctrl+Shift+N)", short_folder(dialog.folder).c_str());
    ImGui::SetNextWindowPos(ImGui::GetItemRectMin() - ImVec2(0, ImGui::GetStyle().ItemSpacing.y), ImGuiCond_Always, ImVec2(0, 1));
    dialog.making_folder = ImGui::BeginPopup("##new_folder");
    if (!dialog.making_folder)
        return;
    ImGui::TextUnformatted("Name of the folder");
    if (std::exchange(dialog.focus_new_folder, false) || ImGui::IsWindowAppearing())
        ImGui::SetKeyboardFocusHere();
    ImGui::SetNextItemWidth(16 * em);
    bool make = ImGui::InputText("##new_name", dialog.new_folder, sizeof(dialog.new_folder),
                                 ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll);
    if (ImGui::IsItemEdited())
        dialog.new_folder_error.clear();
    ImGui::SameLine();
    ImGui::BeginDisabled(dialog.new_folder[0] == 0);
    make = ImGui::Button("Create") || make;
    ImGui::EndDisabled();
    if (make && dialog.new_folder[0] != 0)
    {
        try
        {
            go_to = make_folder(dialog.folder, dialog.new_folder);
            dialog.focus_name = true;
            ImGui::CloseCurrentPopup();
        }
        catch (const std::exception& e)
        {
            dialog.new_folder_error = e.what();
            dialog.focus_new_folder = true;  // to write another one
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        ImGui::CloseCurrentPopup();
    if (!dialog.new_folder_error.empty())
        ImGui::TextColored(color(SELECTION), "%s", dialog.new_folder_error.c_str());
    ImGui::EndPopup();
}

/**
 * @brief _file_dialog draws the dialog to choose the file to open or to save.
 */
void MujocoGui::_file_dialog()
{
    using Action = FileRequest::Action;
    namespace fs = std::filesystem;
    FileDialog& dialog = file_dialog_;
    if (dialog.action == Action::NONE)
        return;
    const bool saving = is_saving(dialog.action);
    const bool adding_mesh = dialog.action == Action::ADD_MESH;
    const bool adding = dialog.action == Action::ADD || adding_mesh;
    const bool choosing_image = dialog.action == Action::TEXTURE;
    const bool choosing_folder = dialog.action == Action::LIBRARY_FOLDER;
    const bool choosing_plugin = dialog.action == Action::PLUGIN;
    const bool choosing_setting = dialog.action == Action::SETTING;
    const bool choosing_font = dialog.action == Action::FONT;
    const char* title = dialog.action == Action::SAVE_ROBOT ? "Save the robot" : saving ? "Save the model" : adding_mesh ? "Add a mesh" : adding ? "Add a robot or a model"
                        : choosing_image ? "Choose an image" : choosing_folder ? "Add a folder to the library" : choosing_plugin ? "Load a plugin"
                        : choosing_setting ? "Choose a file" : choosing_font ? "Choose a font"
                        : "Open a model or a recording";
    if (std::exchange(dialog.open_popup, false))
        ImGui::OpenPopup(title);
    const ImGuiViewport* viewport = ImGui::GetMainViewport();
    const ImGuiStyle& style = ImGui::GetStyle();
    const float em = ImGui::GetFontSize();
    ImGui::SetNextWindowPos(viewport->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(std::min(56 * em, 0.9f * viewport->WorkSize.x), std::min(34 * em, 0.9f * viewport->WorkSize.y)),
                             ImGuiCond_Appearing);
    ImGui::SetNextWindowSizeConstraints(ImVec2(20 * em, 14 * em), ImVec2(FLT_MAX, FLT_MAX));
    if (!ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_NoCollapse))
        return;

    std::optional<std::string> go_to;  // another folder (empty: the recent files)
    std::string file;                  // the one to open or to save
    const fs::path folder(dialog.folder);
    const std::string parent = dialog.recent || folder == folder.root_path() ? "" : folder.parent_path().string();

    // Back, forward, up, the folder and the search
    int move = 0;
    if (icon_button("##back", Icon::BACK, "Back (Alt+Left)", !dialog.back.empty()))
        move = -1;
    ImGui::SameLine(0, 0);
    if (icon_button("##forward", Icon::FORWARD, "Forward (Alt+Right)", !dialog.forward.empty()))
        move = 1;
    ImGui::SameLine(0, 0);
    if (icon_button("##up", Icon::UP, "The folder above (Alt+Up)", !parent.empty()))
        go_to = parent;
    ImGui::SameLine();
    const float star_width = ICON_BUTTON_WIDTH * ImGui::GetFrameHeight();
    const float available = ImGui::GetContentRegionAvail().x - star_width - 2 * style.ItemSpacing.x;
    const float search_width = std::min(13 * em, 0.35f * available);
    const std::string written = _folder_bar(available - search_width);
    ImGui::SameLine();
    const std::vector<std::string> favorites = file_history_.favorites();
    const bool favorite = std::find(favorites.begin(), favorites.end(), dialog.folder) != favorites.end();
    if (icon_button("##favorite", favorite && !dialog.recent ? Icon::STAR_ON : Icon::STAR,
                    favorite ? "Remove this folder from the favorites" : "Add this folder to the favorites", !dialog.recent))
        _call([path = dialog.folder, favorite](Simulator& sim) { sim.set_favorite_folder(path, !favorite); },
              "The favorites were not changed");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (std::exchange(dialog.focus_search, false))
        ImGui::SetKeyboardFocusHere();
    const bool searching = dialog.search[0] != 0;  // Esc also clears the field
    if (ImGui::InputTextWithHint("##search", "Search", dialog.search, sizeof(dialog.search)))
    {
        dialog.shown_changed = true;
        dialog.selected.clear();
    }

    // The places and the files
    const float below = ImGui::GetFrameHeight() + ImGui::GetTextLineHeight() + 3 * style.ItemSpacing.y
                        + (saving ? ImGui::GetFrameHeightWithSpacing() : 0);
    if (ImGui::GetContentRegionAvail().x > 34 * em)
    {
        if (ImGui::BeginChild("##places", ImVec2(11 * em, -below)))
            _file_places(go_to);
        ImGui::EndChild();
        ImGui::SameLine();
    }
    const FileDialog::Entry* opened = _file_table(-below);

    bool name_entered = false;
    if (saving)
    {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Name");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (std::exchange(dialog.focus_name, false))
            ImGui::SetKeyboardFocusHere();
        name_entered = ImGui::InputText("##name", dialog.name, sizeof(dialog.name), ImGuiInputTextFlags_EnterReturnsTrue);
        if (ImGui::IsItemEdited())
        {
            dialog.replace.clear();
            dialog.error.clear();
        }
    }
    const auto selected = std::find_if(dialog.entries.begin(), dialog.entries.end(),
                                       [&](const FileDialog::Entry& e) { return e.path == dialog.selected; });
    // One click selects a folder, and the file is saved there
    const fs::path to_save = file_to_save(dialog.folder, selected != dialog.entries.end() && selected->is_folder ? selected->path : "",
                                          dialog.name);
    if (!dialog.error.empty())
        ImGui::TextColored(color(SELECTION), "%s", dialog.error.c_str());
    else if (!dialog.replace.empty())
        ImGui::TextColored(color(SELECTION), "%s already exists. Replace it?", fs::path(dialog.replace).filename().string().c_str());
    else if (saving)
    {
        // The end of the path is what matters, if it does not fit
        const std::string where = short_folder(to_save.parent_path().string());
        const float room = ImGui::GetContentRegionAvail().x;
        std::string text = "Saved in " + where + ", with its meshes and textures";
        if (ImGui::CalcTextSize(text.c_str()).x > room)
            text = "Saved in " + where;
        for (std::size_t at = where.find('/', 1); at != std::string::npos && ImGui::CalcTextSize(text.c_str()).x > room;
             at = where.find('/', at + 1))
            text = "Saved in ..." + where.substr(at);
        ImGui::TextDisabled("%s", text.c_str());
        ImGui::SetItemTooltip("%s\nIts meshes and textures are copied next to it", to_save.parent_path().string().c_str());
    }
    else if (choosing_folder)
        ImGui::TextDisabled("The models (.xml) of %s and its folders",
                            short_folder(selected != dialog.entries.end() ? selected->path : dialog.folder).c_str());
    else if (choosing_setting && selected == dialog.entries.end())
    {
        std::string extensions;
        for (const std::string& extension : setting_extensions_)
            extensions += (extensions.empty() ? "" : ", ") + extension;
        ImGui::TextDisabled("%s", extensions.empty() ? "All the files" : ("Files (" + extensions + ")").c_str());
    }
    else
        ImGui::TextDisabled("%s", selected != dialog.entries.end() ? short_folder(selected->path).c_str()
                                                                   : adding_mesh ? "Meshes (.stl, .obj, .msh)"
                                                                   : adding ? "MuJoCo models (.xml)"
                                                                   : choosing_image ? "Images (.png)"
                                                                   : choosing_font ? "Fonts (.ttf, .otf)"
                                                                   : choosing_plugin ? ("Plugins (" + plugin_extensions() + ")").c_str()
                                                                            : "MuJoCo models (.xml) and recordings (.mjrec)");

    const ImVec2 button_size(7 * em, 0);
    bool accept = name_entered;
    const bool making_folder = dialog.making_folder;  // the keys are for its window, also the one that closes it
    if (saving)
    {
        const ImGuiIO& keys = ImGui::GetIO();
        _new_folder(!making_folder && keys.KeyCtrl && keys.KeyShift && ImGui::IsKeyPressed(ImGuiKey_N, false), go_to);
        ImGui::SameLine();
    }
    ImGui::SetCursorPosX(ImGui::GetCursorPosX()
                         + std::max(0.0f, ImGui::GetContentRegionAvail().x - 2 * button_size.x - style.ItemSpacing.x));
    bool close = ImGui::Button("Cancel", button_size);
    ImGui::SameLine();
    std::string chosen_folder;
    ImGui::BeginDisabled(saving ? dialog.name[0] == 0 : !choosing_folder && selected == dialog.entries.end());
    ImGui::PushStyleColor(ImGuiCol_Button, color(ACCENT, 0.55f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color(ACCENT, 0.75f));
    if (ImGui::Button(choosing_folder ? "Add folder" : adding ? "Add..." : choosing_plugin ? "Load" : !saving ? "Open" : (dialog.replace.empty() ? "Save" : "Replace"), button_size))
    {
        if (saving)
            accept = true;
        else if (choosing_folder)
            chosen_folder = selected != dialog.entries.end() ? selected->path : dialog.folder;
        else
            opened = &*selected;
    }
    ImGui::PopStyleColor(2);
    ImGui::EndDisabled();

    // The keys. Those of a text field are only for it: here, it is not being written.
    const ImGuiIO& io = ImGui::GetIO();
    if (dialog.type_folder)
    {
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            dialog.type_folder = false;
    }
    else if (!close && !accept && !opened && !making_folder && !dialog.making_folder)
    {
        const int page = std::max(1, static_cast<int>(ImGui::GetWindowHeight() / ImGui::GetTextLineHeightWithSpacing()) - 8);
        const int rows = static_cast<int>(dialog.shown.size());
        int step = 0;
        if (!io.KeyAlt)
            step = ImGui::IsKeyPressed(ImGuiKey_DownArrow) ? 1 : ImGui::IsKeyPressed(ImGuiKey_UpArrow) ? -1
                   : ImGui::IsKeyPressed(ImGuiKey_PageDown) ? page : ImGui::IsKeyPressed(ImGuiKey_PageUp) ? -page : 0;
        int row = -1;
        for (int i = 0; i < rows; i++)
            if (dialog.entries[dialog.shown[static_cast<std::size_t>(i)]].path == dialog.selected)
                row = i;
        if (step != 0 && rows > 0)
        {
            row = row < 0 ? (step > 0 ? 0 : rows - 1) : std::clamp(row + step, 0, rows - 1);
            _select_file(dialog.entries[dialog.shown[static_cast<std::size_t>(row)]]);
            dialog.scroll_to_selected = true;
        }
        // The selected one, or the only one that the search found
        if (ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false))
        {
            if (row < 0 && dialog.search[0] && rows == 1)
                row = 0;
            if (row >= 0)
                opened = &dialog.entries[dialog.shown[static_cast<std::size_t>(row)]];
        }
        if (io.KeyAlt && ImGui::IsKeyPressed(ImGuiKey_LeftArrow, false))
            move = -1;
        if (io.KeyAlt && ImGui::IsKeyPressed(ImGuiKey_RightArrow, false))
            move = 1;
        if (io.KeyAlt && ImGui::IsKeyPressed(ImGuiKey_UpArrow, false) && !parent.empty())
            go_to = parent;
        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_L, false))
            _type_folder();
        if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false))
            dialog.focus_search = true;
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            if (searching)
            {
                dialog.search[0] = 0;
                dialog.shown_changed = true;
                dialog.focus_search = true;
            }
            else
                close = true;
        }
    }

    // What was chosen: a folder, or a file
    if (opened && opened->is_folder)
        go_to = opened->path;
    else if (opened && !saving)
        file = opened->path;
    else if (opened || accept)
        file = to_save.string();
    if (!written.empty())
    {
        std::error_code error;
        if (fs::is_directory(written, error))
            go_to = written;
        else if (choosing_folder)
            dialog.error = "There is no folder " + written;
        else if (!saving)
            file = written;
        else if (fs::is_directory(fs::path(written).parent_path(), error))
        {
            go_to = fs::path(written).parent_path().string();
            std::snprintf(dialog.name, sizeof(dialog.name), "%s", fs::path(written).filename().string().c_str());
        }
        else
            dialog.error = "There is no folder " + written;
        dialog.type_folder = false;
    }
    if (!chosen_folder.empty())
    {
        library_new_folder_ = FileHistory::absolute_path(chosen_folder);
        _call([chosen_folder](Simulator& sim) { sim.add_library_folder(chosen_folder); }, "The folder was not added");
        dialog.action = Action::NONE;
        ImGui::CloseCurrentPopup();
    }
    if (!file.empty() && !close)
    {
        std::error_code error;
        fs::path path(file);
        if (fs::is_directory(path, error))
        {
            go_to = file;
            dialog.name[0] = 0;
        }
        else
        {
            if (path.extension().empty() && !choosing_plugin && !choosing_setting)
                path += choosing_image ? ".png" : choosing_font ? ".ttf" : ".xml";
            const bool exists = fs::exists(path, error);
            if (!saving && !exists)
                dialog.error = "There is no file " + path.string();
            else if (saving && exists && dialog.replace != path.string())
            {
                dialog.error.clear();
                dialog.replace = path.string();  // asks before writing it
            }
            else
            {
                if (adding)
                    _ask_to_add(path.string(), false);
                else if (choosing_image)
                {
                    texture_edit_.file = path.string();
                    _request_edit(texture_edit_);
                }
                else if (choosing_setting)
                {
                    setting_edit_.value = path.string();
                    _request_edit(setting_edit_);
                }
                else if (choosing_font)
                    _set_caption<std::string>(font_of_, &Simulator::set_callout_font, &Simulator::set_screen_text_font, path.string());
                else if (choosing_plugin)
                    _load_plugin(path.string());
                else
                    _request_file(dialog.action, path.string());
                dialog.action = Action::NONE;
                ImGui::CloseCurrentPopup();
            }
        }
    }
    if (close)
    {
        pending_ = Action::NONE;
        pending_after_save_ = false;
        dialog.action = Action::NONE;
        ImGui::CloseCurrentPopup();
    }
    else if (go_to)
        _go_to(*go_to);
    else if (move != 0)
        _go_back(move > 0);
    ImGui::EndPopup();
}


//--------------------------------------------------------------------------------------------------
// Bars
//--------------------------------------------------------------------------------------------------

namespace
{
ImU32 object_color(const int& type);
void draw_object_icon(ImDrawList* draw, const mjModel* m, const int& type, const int& id, const ImVec2& corner, const float& size);

enum class AddIcon { LIBRARY, SITE, SENSOR, LIGHT, ASSET, ENVIRONMENT, FLOOR, ROBOT, MESH,
                     BOX, SPHERE, CAPSULE, CYLINDER, ELLIPSOID, PLANE,
                     HINGE, SLIDE, BALL, CONNECTION, MOTOR, POSITION, VELOCITY,
                     IMU, FORCE_TORQUE, TOUCH, RANGEFINDER, CAMERA, SPOT, SUN, CALLOUT, TEXT, HELP,
                     LAYOUT_SINGLE, LAYOUT_SIDE_BY_SIDE, LAYOUT_STACKED, LAYOUT_ONE_AND_TWO, LAYOUT_FOUR };

/**
 * @brief draw_add_icon draws an icon of the Add menu in a square. What the menu creates has the color of its type in the
 *        Scene panel (the shapes, that of the type that they are for), and what comes from a file is gray.
 */
void draw_add_icon(ImDrawList* draw, const AddIcon& icon, const mjtObj& type, const ImVec2& corner, const float& size)
{
    const ImVec2 c = corner + ImVec2(0.5f, 0.5f) * size;
    auto at = [&](const float& x, const float& y) { return c + ImVec2(x, y) * size; };
    const float line = std::max(1.0f, 0.09f * size);
    const ImU32 gray = ImGui::GetColorU32(ImGuiCol_Text, 0.8f);
    const ImU32 col = type == mjOBJ_UNKNOWN ? gray : object_color(type);
    auto stroke = [&](const std::initializer_list<ImVec2>& points, const bool& closed = false) {
        for (const ImVec2& point : points)
            draw->PathLineTo(at(point.x, point.y));
        draw->PathStroke(col, line, closed ? ImDrawFlags_Closed : ImDrawFlags_None);
    };
    // The part of an ellipse between two angles, clockwise from the right
    auto arc = [&](const float& y, const float& rx, const float& ry, const float& from = 0, const float& to = IM_PI) {
        draw->PathEllipticalArcTo(at(0, y), ImVec2(rx, ry) * size, 0, from, to);
        draw->PathStroke(col, line);
    };
    // The point of an arrow, in a direction of length 1
    auto tip = [&](const float& x, const float& y, const float& dx, const float& dy, const float& length = 0.22f) {
        const float half = 0.6f * length;
        draw->AddTriangleFilled(at(x, y), at(x - length * dx - half * dy, y - length * dy + half * dx),
                                at(x - length * dx + half * dy, y - length * dy - half * dx), col);
    };
    switch (icon)
    {
    case AddIcon::LIBRARY:  // books
        draw->AddRectFilled(at(-0.42f, -0.36f), at(-0.24f, 0.4f), col, 0.04f * size);
        draw->AddRectFilled(at(-0.17f, -0.24f), at(0.01f, 0.4f), col, 0.04f * size);
        draw->AddQuadFilled(at(0.06f, -0.3f), at(0.23f, -0.36f), at(0.46f, 0.33f), at(0.29f, 0.39f), col);
        break;
    case AddIcon::ASSET:  // a chair, from its side
        draw->AddRectFilled(at(-0.3f, -0.44f), at(-0.18f, 0.44f), col);
        draw->AddRectFilled(at(-0.3f, -0.02f), at(0.3f, 0.11f), col);
        draw->AddRectFilled(at(0.18f, -0.02f), at(0.3f, 0.44f), col);
        break;
    case AddIcon::ENVIRONMENT:  // a warehouse
        stroke({{-0.42f, 0.38f}, {-0.42f, -0.12f}, {0, -0.4f}, {0.42f, -0.12f}, {0.42f, 0.38f}}, true);
        draw->AddRectFilled(at(-0.2f, 0.04f), at(0.2f, 0.38f), col);
        break;
    case AddIcon::FLOOR:  // its tiles
        stroke({{-0.22f, -0.26f}, {0.22f, -0.26f}, {0.46f, 0.28f}, {-0.46f, 0.28f}}, true);
        stroke({{0, -0.26f}, {0, 0.28f}});
        stroke({{-0.32f, -0.04f}, {0.32f, -0.04f}});
        break;
    case AddIcon::CONNECTION:  // the four bars of a linkage
        stroke({{-0.34f, 0.34f}, {-0.2f, -0.3f}, {0.3f, -0.3f}, {0.34f, 0.34f}}, true);
        for (const ImVec2& point : {ImVec2(-0.34f, 0.34f), ImVec2(-0.2f, -0.3f), ImVec2(0.3f, -0.3f), ImVec2(0.34f, 0.34f)})
            draw->AddCircleFilled(at(point.x, point.y), 0.12f * size, col);
        break;
    case AddIcon::ROBOT:  // a head with an antenna
        draw->AddRect(at(-0.38f, -0.16f), at(0.38f, 0.38f), col, 0.12f * size, line);
        stroke({{0, -0.16f}, {0, -0.34f}});
        for (const ImVec2& point : {ImVec2(0, -0.36f), ImVec2(-0.16f, 0.1f), ImVec2(0.16f, 0.1f)})
            draw->AddCircleFilled(at(point.x, point.y), 0.09f * size, col);
        break;
    case AddIcon::MESH:  // of triangles
        stroke({{-0.04f, -0.42f}, {-0.44f, 0.2f}, {0.08f, 0.4f}, {0.44f, 0.1f}}, true);
        stroke({{-0.04f, -0.42f}, {0.08f, 0.4f}});
        break;
    case AddIcon::BOX:
        stroke({{0, -0.42f}, {0.37f, -0.21f}, {0.37f, 0.21f}, {0, 0.42f}, {-0.37f, 0.21f}, {-0.37f, -0.21f}}, true);
        for (const ImVec2& point : {ImVec2(0.37f, -0.21f), ImVec2(0, 0.42f), ImVec2(-0.37f, -0.21f)})
            stroke({{0, 0}, point});
        break;
    case AddIcon::SPHERE:
        draw->AddCircle(c, 0.4f * size, col, 0, line);
        arc(0, 0.4f, 0.14f);
        break;
    case AddIcon::CAPSULE:
        draw->AddRect(at(-0.22f, -0.45f), at(0.22f, 0.45f), col, 0.22f * size, line);
        arc(-0.2f, 0.22f, 0.08f);
        arc(0.16f, 0.22f, 0.08f);
        break;
    case AddIcon::CYLINDER:
        arc(-0.28f, 0.3f, 0.13f, 0, 2 * IM_PI);
        arc(0.28f, 0.3f, 0.13f);
        stroke({{-0.3f, -0.28f}, {-0.3f, 0.28f}});
        stroke({{0.3f, -0.28f}, {0.3f, 0.28f}});
        break;
    case AddIcon::ELLIPSOID:
        arc(0, 0.45f, 0.27f, 0, 2 * IM_PI);
        arc(0, 0.45f, 0.1f);
        break;
    case AddIcon::PLANE:
        stroke({{-0.18f, -0.2f}, {0.46f, -0.2f}, {0.18f, 0.2f}, {-0.46f, 0.2f}}, true);
        break;
    case AddIcon::HINGE:  // as in the Scene panel
        draw->PathArcTo(c, 0.36f * size, -0.35f * IM_PI, 1.2f * IM_PI);
        draw->PathStroke(col, line);
        draw->AddTriangleFilled(at(0.02f, -0.46f), at(0.32f, -0.42f), at(0.16f, -0.14f), col);
        draw->AddCircleFilled(c, 0.12f * size, col);
        break;
    case AddIcon::SLIDE:
        stroke({{-0.4f, 0}, {0.4f, 0}});
        tip(0.48f, 0, 1, 0, 0.28f);
        tip(-0.48f, 0, -1, 0, 0.28f);
        break;
    case AddIcon::BALL:  // in its socket
        draw->AddCircleFilled(at(0, -0.06f), 0.22f * size, col);
        draw->PathArcTo(at(0, -0.06f), 0.38f * size, 0, IM_PI);
        draw->PathStroke(col, line);
        break;
    case AddIcon::MOTOR:  // with its shaft
        draw->AddRect(at(-0.42f, -0.26f), at(0.18f, 0.26f), col, 0.06f * size, line);
        draw->AddRectFilled(at(0.18f, -0.07f), at(0.46f, 0.07f), col);
        break;
    case AddIcon::POSITION:  // a target
        draw->AddCircle(c, 0.38f * size, col, 0, line);
        draw->AddCircleFilled(c, 0.14f * size, col);
        break;
    case AddIcon::VELOCITY:  // a speedometer
        draw->PathArcTo(at(0, 0.16f), 0.42f * size, -IM_PI, 0);
        draw->PathStroke(col, line);
        stroke({{0, 0.16f}, {0.22f, -0.1f}});
        draw->AddCircleFilled(at(0, 0.16f), 0.09f * size, col);
        break;
    case AddIcon::IMU:  // its axes
        stroke({{-0.14f, 0.14f}, {-0.14f, -0.3f}});
        stroke({{-0.14f, 0.14f}, {0.3f, 0.14f}});
        stroke({{-0.14f, 0.14f}, {-0.34f, 0.34f}});
        tip(-0.14f, -0.46f, 0, -1);
        tip(0.46f, 0.14f, 1, 0);
        tip(-0.45f, 0.45f, -0.7071f, 0.7071f);
        break;
    case AddIcon::FORCE_TORQUE:  // an arrow and a turn
        stroke({{-0.32f, 0.44f}, {-0.32f, -0.24f}});
        tip(-0.32f, -0.46f, 0, -1, 0.26f);
        draw->PathArcTo(at(0.18f, 0.06f), 0.26f * size, -0.3f * IM_PI, 1.15f * IM_PI);
        draw->PathStroke(col, line);
        tip(0.12f, -0.24f, -0.94f, -0.34f, 0.26f);
        break;
    case AddIcon::TOUCH:  // a ball on a surface, and the marks of its contact
        draw->AddCircleFilled(at(0, -0.02f), 0.24f * size, col);
        draw->AddRectFilled(at(-0.42f, 0.28f), at(0.42f, 0.4f), col, 0.04f * size);
        for (const float& side : {-1.0f, 1.0f})
            stroke({{0.3f * side, 0.14f}, {0.44f * side, 0.0f}});
        break;
    case AddIcon::RANGEFINDER:  // a ray to a wall
        draw->AddRectFilled(at(-0.46f, -0.16f), at(-0.24f, 0.16f), col, 0.04f * size);
        for (const float& x : {-0.15f, 0.06f, 0.27f})
            stroke({{x, 0}, {x + 0.11f, 0}});
        draw->AddRectFilled(at(0.38f, -0.38f), at(0.47f, 0.38f), col);
        break;
    case AddIcon::SPOT:  // a lamp with its cone
        draw->AddQuadFilled(at(-0.1f, -0.44f), at(0.1f, -0.44f), at(0.22f, -0.14f), at(-0.22f, -0.14f), col);
        stroke({{-0.2f, 0.0f}, {-0.38f, 0.42f}});
        stroke({{0, 0.0f}, {0, 0.42f}});
        stroke({{0.2f, 0.0f}, {0.38f, 0.42f}});
        break;
    case AddIcon::CALLOUT:  // the corners of a frame, with a line to a text
        for (const float& x : {-0.45f, 0.1f})
            for (const float& y : {-0.1f, 0.45f})
            {
                const float dx = x < 0 ? 0.16f : -0.16f, dy = y < 0 ? 0.16f : -0.16f;
                stroke({{x + dx, y}, {x, y}, {x, y + dy}});
            }
        stroke({{0.1f, -0.1f}, {0.2f, -0.35f}, {0.48f, -0.35f}});
        break;
    case AddIcon::TEXT:  // a T
        stroke({{-0.32f, -0.22f}, {-0.32f, -0.38f}, {0.32f, -0.38f}, {0.32f, -0.22f}});
        stroke({{0, -0.38f}, {0, 0.38f}});
        stroke({{-0.13f, 0.38f}, {0.13f, 0.38f}});
        break;
    case AddIcon::HELP:  // a question mark in a circle
    {
        const float height = 0.72f * size;
        const ImVec2 text = ImGui::GetFont()->CalcTextSizeA(height, FLT_MAX, 0, "?");
        draw->AddCircle(c, 0.46f * size, col, 0, line);
        draw->AddText(ImGui::GetFont(), height, c - text * 0.5f, col, "?");
        break;
    }
    case AddIcon::SITE:
    case AddIcon::SENSOR:
    case AddIcon::CAMERA:
    case AddIcon::LIGHT:
    case AddIcon::SUN:  // those of the Scene panel
        draw_object_icon(draw, nullptr, type, -1, corner, size);
        break;
    case AddIcon::LAYOUT_SINGLE:
    case AddIcon::LAYOUT_SIDE_BY_SIDE:
    case AddIcon::LAYOUT_STACKED:
    case AddIcon::LAYOUT_ONE_AND_TWO:
    case AddIcon::LAYOUT_FOUR:  // the views, with that of the scene filled
    {
        const float x = icon == AddIcon::LAYOUT_ONE_AND_TWO ? 0.12f : 0.0f;
        const bool columns = icon != AddIcon::LAYOUT_SINGLE && icon != AddIcon::LAYOUT_STACKED;
        const bool rows = icon == AddIcon::LAYOUT_STACKED || icon == AddIcon::LAYOUT_FOUR;
        draw->AddRectFilled(at(-0.45f, -0.4f), at(columns ? x : 0.45f, rows ? 0.0f : 0.4f), ImGui::GetColorU32(color(ACCENT, 0.6f)));
        stroke({{-0.45f, -0.4f}, {0.45f, -0.4f}, {0.45f, 0.4f}, {-0.45f, 0.4f}}, true);
        if (columns)
            stroke({{x, -0.4f}, {x, 0.4f}});
        if (rows || icon == AddIcon::LAYOUT_ONE_AND_TWO)
            stroke({{rows ? -0.45f : x, 0.0f}, {0.45f, 0.0f}});
        break;
    }
    }
}

/**
 * @brief with_icon calls a function that adds an item to a menu, with the text that leaves the place of its icon, and draws
 *        it (the font has no icons).
 */
template<typename Item>
bool with_icon(const AddIcon& icon, const mjtObj& type, const bool& enabled, const Item& item)
{
    // An open menu changes the current window: the icon is in that of the item
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    const float size = ImGui::GetFontSize();
    const ImVec2 corner = window->DC.CursorPos;
    const std::string place(static_cast<std::size_t>(std::ceil(size / ImGui::CalcTextSize(" ").x)), ' ');
    const bool result = item(place.c_str());
    if (!window->SkipItems)
    {
        const float alpha = ImGui::GetStyle().Alpha;
        ImGui::GetStyle().Alpha *= enabled ? 1.0f : ImGui::GetStyle().DisabledAlpha;
        draw_add_icon(window->DrawList, icon, type, corner, size);
        ImGui::GetStyle().Alpha = alpha;
    }
    return result;
}

bool add_item(const AddIcon& icon, const mjtObj& type, const char* label, const bool& enabled = true)
{
    return with_icon(icon, type, enabled, [&](const char* place) { return ImGui::MenuItemEx(label, place, nullptr, false, enabled); });
}

bool begin_add_menu(const AddIcon& icon, const mjtObj& type, const char* label)
{
    return with_icon(icon, type, true, [&](const char* place) { return ImGui::BeginMenuEx(label, place); });
}
}  // namespace

void MujocoGui::_menu_bar(const Frame& frame)
{
    const mjModel* m = frame.m;
    const bool running = frame.statistics.running;
    const bool stepped = frame.statistics.stepped_by_program;
    if (!ImGui::BeginMainMenuBar())
        return;

    if (ImGui::BeginMenu("File"))
    {
        _file_menu(frame);
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Edit"))
    {
        const Document document = _document();
        if (ImGui::MenuItem(document.undo.empty() ? "Undo" : ("Undo " + document.undo + "###undo").c_str(), "Ctrl+Z", false,
                            !document.undo.empty()))
            _undo();
        if (ImGui::MenuItem(document.redo.empty() ? "Redo" : ("Redo " + document.redo + "###redo").c_str(), "Ctrl+Shift+Z",
                            false, !document.redo.empty()))
            _redo();
        ImGui::Separator();
        const bool added = !selected_measurement_.empty() || !selected_caption_.name.empty()
                           || (object_.id >= 0 ? _was_added(m, object_.type, object_.id) : _was_added(m, mjOBJ_BODY, selected_body_))
                           || (object_.type == mjOBJ_GEOM && _can_edit_geometry(m, object_.id));
        if (ImGui::MenuItem("Duplicate", "Ctrl+D", false, object_.id >= 0 ? _can_duplicate(m, object_.type, object_.id)
                                                                          : _can_duplicate(m, mjOBJ_BODY, selected_body_)))
            _duplicate_selection(m);
        if (ImGui::MenuItem("Delete", "Del", false, added))
            _remove_selection(m);
        if (!added && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("For what was added here");
        ImGui::EndMenu();
    }

    // The state is that of the recording, while one is replayed
    const Simulator::SimulationState saved_state =
        frame.replay.active ? Simulator::SimulationState() : _saved_state();
    std::string restore_text = "Restore state";
    if (!saved_state.empty())
    {
        char time[32];
        std::snprintf(time, sizeof(time), " (t = %.3f s)", saved_state.time());
        restore_text += time;
    }
    if (ImGui::BeginMenu("Simulation"))
    {
        if (ImGui::MenuItem(running ? "Pause" : "Play", "Space", false, !stepped))
            _request({true, false, false, -1});
        if (stepped && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", STEPPED_BY_PROGRAM);
        if (ImGui::MenuItem("Step", "Right", false, !running && !stepped))
            _request({false, true, false, -1});
        if (stepped && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", STEPPED_BY_PROGRAM);
        ImGui::Separator();
        if (ImGui::MenuItem("Reset", "Backspace"))
            _request({false, false, true, -1});
        if (ImGui::BeginMenu("Reset to keyframe", m->nkey > 0))
        {
            for (int k = 0; k < m->nkey; k++)
                if (ImGui::MenuItem(object_label(m, mjOBJ_KEY, k, "keyframe").c_str()))
                    _request({false, false, true, k});
            ImGui::EndMenu();
        }
        if (is_editor_)
        {
            if (ImGui::MenuItem("Set as home", nullptr, false, !joints_by_robot(m).empty() && !frame.replay.active))
                _set_home(m, frame.state);
            ImGui::SetItemTooltip("The joints are where they are now at the keyframe home");
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Save state", "F5"))
            _save_state();
        if (ImGui::MenuItem(restore_text.c_str(), "F9", false, !saved_state.empty()))
            _restore_state();
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Add"))
    {
        const int body = _body_to_add(m);
        if (add_item(AddIcon::LIBRARY, mjOBJ_UNKNOWN, "From the library..."))
        {
            show_library_ = true;
            library_in_front_ = false;
        }
        ImGui::SetItemTooltip("The assets and the environments, with an image");
        ImGui::Separator();
        if (begin_add_menu(AddIcon::BOX, mjOBJ_GEOM, "Object (with physics)"))
        {
            _add_object_menu(frame.cam);
            _help_item(Simulator::HELP::OBJECT);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::HINGE, mjOBJ_JOINT, "Joint"))
        {
            _add_joint_menu(m, body);
            _help_item(Simulator::HELP::JOINT);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::MOTOR, mjOBJ_ACTUATOR, "Actuator"))
        {
            _add_actuator_menu(m, _joint_to_add(m));
            _help_item(Simulator::HELP::ACTUATOR);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::CAPSULE, mjOBJ_GEOM, "Geometry of a body"))
        {
            _add_geometry_menu(m, body);
            _help_item(Simulator::HELP::GEOMETRY);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::CONNECTION, mjOBJ_JOINT, "Connection"))
        {
            _add_connection_menu(m, body);
            _help_item(Simulator::HELP::CONNECTION);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::SITE, mjOBJ_SITE, "Site (no physics)"))
        {
            _add_site_menu(m, frame.cam, body);
            _help_item(Simulator::HELP::SITE);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::SENSOR, mjOBJ_SENSOR, "Sensor"))
        {
            _add_sensor_menu(frame, body);
            _help_item(Simulator::HELP::SENSOR);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::LIGHT, mjOBJ_LIGHT, "Light"))
        {
            _add_light_menu(frame, body);
            _help_item(Simulator::HELP::LIGHT);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::CALLOUT, mjOBJ_UNKNOWN, "Text (only drawn)"))
        {
            _add_text_menu(frame);
            _help_item(Simulator::HELP::TEXT);
            ImGui::EndMenu();
        }
        const bool from_camera = frame.cam.type == mjCAMERA_FIXED;
        if (add_item(AddIcon::CAMERA, mjOBJ_CAMERA, "Camera with this view", !from_camera))
            _add_camera_of_view(frame);
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", from_camera ? "You are looking from a camera of the scene: duplicate it instead"
                                                : "A camera in the world that sees exactly what the 3D view shows now");
        ImGui::Separator();
        if (begin_add_menu(AddIcon::ASSET, mjOBJ_UNKNOWN, "Asset"))
        {
            _add_asset_menu(frame.cam);
            ImGui::EndMenu();
        }
        if (begin_add_menu(AddIcon::ENVIRONMENT, mjOBJ_UNKNOWN, "Environment"))
        {
            _add_asset_menu(frame.cam, true);
            ImGui::EndMenu();
        }
        bool has_floor = false;
        for (int g = 0; g < m->ngeom; g++)  // also that of an environment, which is in its body
            has_floor |= m->geom_type[g] == mjGEOM_PLANE && m->body_weldid[m->geom_bodyid[g]] == 0;
        if (add_item(AddIcon::FLOOR, mjOBJ_UNKNOWN, "Floor", !has_floor))
        {
            SceneEdit edit;
            edit.type = mjOBJ_GEOM;
            edit.name = "floor";
            _request_edit(edit);
        }
        if (has_floor && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("The scene already has one");
        ImGui::Separator();
        if (add_item(AddIcon::ROBOT, mjOBJ_UNKNOWN, "Robot or model..."))
            _open_file_dialog(FileRequest::Action::ADD, "", "");
        ImGui::SetItemTooltip("Adds a MuJoCo file (.xml) to this scene, e.g., a robot or a piano.\nThe file can also be dropped on the window");
        if (add_item(AddIcon::MESH, mjOBJ_UNKNOWN, "Mesh..."))
            _open_file_dialog(FileRequest::Action::ADD_MESH, "", "");
        ImGui::SetItemTooltip("Adds an object with the shape of a file (.stl, .obj, .msh).\nThe file can also be dropped on the window");
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("View"))
    {
        ImGui::MenuItem("Scene", nullptr, &show_scene_);
        ImGui::MenuItem("Properties", nullptr, &show_properties_);
        ImGui::MenuItem("Joints", nullptr, &show_joints_);
        ImGui::MenuItem("Sensors", nullptr, &show_sensors_);
        ImGui::MenuItem("Visualization", nullptr, &show_visualization_);
        ImGui::MenuItem("Layers", nullptr, &show_layers_);
        ImGui::MenuItem("Profiler", nullptr, &show_profiler_);
        if (is_editor_)
            ImGui::MenuItem("Physics", nullptr, &show_physics_);
        if (has_settings(_document().plugins))
            ImGui::MenuItem("Plugins", nullptr, &show_plugins_);
        ImGui::MenuItem("Plots", nullptr, &show_plots_);
        if (ImGui::MenuItem("Messages", nullptr, &show_messages_))
            open_messages_ = show_messages_;
        ImGui::MenuItem("Library", nullptr, &show_library_);
        ImGui::Separator();
        if (ImGui::BeginMenu("Layout"))
        {
            using LAYOUT = Simulator::LAYOUT;
            for (const auto& [layout, icon, label] : {std::tuple(LAYOUT::SINGLE, AddIcon::LAYOUT_SINGLE, "Single view"),
                                                      std::tuple(LAYOUT::SIDE_BY_SIDE, AddIcon::LAYOUT_SIDE_BY_SIDE, "Side by side"),
                                                      std::tuple(LAYOUT::STACKED, AddIcon::LAYOUT_STACKED, "Stacked"),
                                                      std::tuple(LAYOUT::ONE_AND_TWO, AddIcon::LAYOUT_ONE_AND_TWO, "One and two"),
                                                      std::tuple(LAYOUT::FOUR, AddIcon::LAYOUT_FOUR, "Four views")})
                if (with_icon(icon, mjOBJ_UNKNOWN, true, [&](const char* place) {
                        return ImGui::MenuItemEx(label, place, nullptr, layout == layout_);
                    }))
                    _call([layout = layout](Simulator& sim) { sim.set_view_layout(layout); }, "The layout was not changed");
            ImGui::EndMenu();
        }
        ImGui::SetItemTooltip("The 3D view, and beside it what the cameras of the scene see");
        if (ImGui::BeginMenu("Camera windows", m->ncam > 0))
        {
            for (int i = 0; i < m->ncam; i++)
            {
                // The images are asked by name
                const char* name = mj_id2name(m, mjOBJ_CAMERA, i);
                const auto window = name ? camera_windows_.find(name) : camera_windows_.end();
                const bool open = window != camera_windows_.end() && window->second.open;
                if (ImGui::MenuItem(object_label(m, mjOBJ_CAMERA, i, "camera").c_str(), nullptr, open, name != nullptr))
                    show_camera_window(name, !open);
            }
            ImGui::EndMenu();
        }
        ImGui::Separator();
        ImGui::MenuItem("Navigation gizmo and bar", nullptr, &show_navigation_);
        for (const auto& [panel, label, shown] : {std::tuple(Simulator::PANEL::TOOLS, "Tools bar", show_tools_),
                                                  std::tuple(Simulator::PANEL::VIEW_MODES, "View modes bar", show_view_modes_),
                                                  std::tuple(Simulator::PANEL::STATUS_BAR, "Status bar", show_status_bar_)})
            if (ImGui::MenuItem(label, nullptr, shown))
                _call([panel = panel, flag = !shown](Simulator& sim) { sim.set_panel_visible(panel, flag); });
        if (ImGui::MenuItem("Large tools", nullptr, frame.large_tools, show_tools_ || show_view_modes_ || show_navigation_))
            _call([flag = !frame.large_tools](Simulator& sim) { sim.set_large_tools_enabled(flag); });
        if (ImGui::MenuItem("Cappy, the assistant", nullptr, show_assistant_))
            _call([flag = !show_assistant_](Simulator& sim) { sim.set_panel_visible(Simulator::PANEL::ASSISTANT, flag); });
        ImGui::Separator();
        if (ImGui::MenuItem("Local View", "/", frame.local_body != 0,
                            frame.local_body || (object_.id < 0 && selected_body_ > 0 && selected_body_ < m->nbody)))
            local_view_ = frame.local_body ? 0 : selected_body_;
        if (ImGui::MenuItem("Reset layout"))
            reset_panels();
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Camera"))
    {
        const mjvCamera& cam = frame.cam;
        if (ImGui::MenuItem("Free", nullptr, cam.type == mjCAMERA_FREE))
            _call([](Simulator& sim) { sim.set_view_camera(""); });
        // The bodies and the cameras are followed by their name
        const char* body = selected_body_ > 0 ? mj_id2name(m, mjOBJ_BODY, selected_body_) : nullptr;
        const std::string follow = selected_body_ > 0 ? "Follow " + body_label(m, selected_body_) : "Follow the selected body";
        if (ImGui::MenuItem(follow.c_str(), nullptr,
                            cam.type == mjCAMERA_TRACKING && cam.trackbodyid == selected_body_, body != nullptr))
            _call([name = std::string(body)](Simulator& sim) { sim.set_camera_tracking(name); });
        ImGui::Separator();
        if (ImGui::MenuItem(_has_fit_target(m) ? "Fit the selected object to the view" : "Fit the whole scene to the view", "F"))
            _fit_view(m);
        if (ImGui::MenuItem("Orthographic", "5", cam.orthographic && cam.type != mjCAMERA_FIXED, cam.type != mjCAMERA_FIXED))
            _call([flag = !cam.orthographic](Simulator& sim) { sim.set_orthographic_view(flag); });
        ImGui::SetItemTooltip("What is far looks as large as what is near, instead of in perspective");
        if (m->ncam > 0)
        {
            ImGui::SeparatorText("Cameras of the model");
            for (int i = 0; i < m->ncam; i++)
            {
                const char* name = mj_id2name(m, mjOBJ_CAMERA, i);
                if (ImGui::MenuItem(object_label(m, mjOBJ_CAMERA, i, "camera").c_str(), nullptr,
                                    cam.type == mjCAMERA_FIXED && cam.fixedcamid == i, name != nullptr))
                    _call([name = std::string(name)](Simulator& sim) { sim.set_view_camera(name); });
            }
        }
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Capture"))
    {
        if (ImGui::MenuItem("Save a screenshot", "F12", false, !frame.capture_busy))
            _request_capture(CaptureRequest::Action::SCREENSHOT);
        if (frame.recording)
        {
            if (ImGui::MenuItem("Stop recording", "F10", false, !frame.capture_busy))
                _request_capture(CaptureRequest::Action::STOP_RECORDING);
        }
        else
        {
            if (ImGui::MenuItem("Record a video", "F10", false, !frame.capture_busy))
                _request_capture(CaptureRequest::Action::RECORD_MP4);
            if (ImGui::MenuItem("Record a GIF", nullptr, false, !frame.capture_busy))
                _request_capture(CaptureRequest::Action::RECORD_GIF);
        }
        ImGui::Separator();
        ImGui::BeginDisabled(frame.filament);  // it always renders only the 3D view
        ImGui::MenuItem("Only the 3D view", nullptr, &capture_only_view_, !frame.recording);
        ImGui::EndDisabled();
        using RENDERER = Simulator::RENDERER;
        const bool available = Simulator::is_renderer_available(RENDERER::FILAMENT);
        if (ImGui::MenuItem("Realistic images (Filament)", nullptr, frame.filament, available && !frame.recording))
            _call([renderer = frame.filament ? RENDERER::CLASSIC : RENDERER::FILAMENT](Simulator& sim) {
                sim.set_image_renderer(renderer);
            }, "The renderer was not changed");
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", available ? "The screenshots, the videos and the cameras, with a physically based renderer.\n"
                                                "The window does not change"
                                              : "It needs a library built with MUJOCO_STAGE_BUILD_FILAMENT (and Vulkan, on Linux)");
        ImGui::Separator();
        if (frame.replay.recording)
        {
            if (ImGui::MenuItem("Stop recording the simulation", nullptr, false, !frame.capture_busy))
                _request_capture(CaptureRequest::Action::STOP_RECORDING_SIMULATION);
        }
        else if (ImGui::MenuItem("Record the simulation", nullptr, false, !frame.capture_busy && !frame.replay.active))
            _request_capture(CaptureRequest::Action::RECORD_SIMULATION);
        ImGui::SetItemTooltip("Its state at each step, instead of a video: to replay it from any point of view,\n"
                              "with its forces, sensors and plots, and to write its signals in a .csv file");
        const std::string recording = _document().recording;
        if (ImGui::MenuItem("Replay the last recording", nullptr, false, !recording.empty() && !frame.replay.recording))
            _leave_model(FileRequest::Action::OPEN, recording);
        if (!recording.empty())
            ImGui::SetItemTooltip("%s", recording.c_str());
        if (ImGui::MenuItem("Save the replay as .csv", nullptr, false, frame.replay.active && !frame.capture_busy))
            _request_capture(CaptureRequest::Action::EXPORT_REPLAY);
        ImGui::SetItemTooltip("The joints, the sensors and the signals of the program at each step, in the folder captures");
        ImGui::EndMenu();
    }

    if (_document().editor && ImGui::BeginMenu("Plugins"))
    {
        _plugins_menu();
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu("Help"))
    {
        if (ImGui::MenuItem("About mujoco_stage"))
            show_about_ = true;
        ImGui::EndMenu();
    }

    // Transport controls, in the middle of the bar
    const float h = ImGui::GetFrameHeight();
    const float width = 7 * h * 1.4f + 6 * ImGui::GetStyle().ItemSpacing.x;
    ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(), (ImGui::GetWindowWidth() - width) * 0.5f));
    if (icon_button("##play", running ? Icon::PAUSE : Icon::PLAY,
                    stepped ? STEPPED_BY_PROGRAM : (running ? "Pause (Space)" : "Play (Space)"), !stepped))
        _request({true, false, false, -1});
    if (icon_button("##step", Icon::STEP, stepped ? STEPPED_BY_PROGRAM : "Step (Right)", !running && !stepped))
        _request({false, true, false, -1});
    if (icon_button("##reset", Icon::RESET, "Reset (Backspace)"))
        _request({false, false, true, -1});
    if (icon_button("##save_state", Icon::SAVE_STATE, "Save the state of the simulation (F5)"))
        _save_state();
    if (icon_button("##restore_state", Icon::RESTORE_STATE,
                    saved_state.empty() ? "Restore the saved state (F9): there is none yet" : (restore_text + ", F9").c_str(),
                    !saved_state.empty()))
        _restore_state();
    // A screenshot does not show the text of its button
    if (icon_button("##screenshot", Icon::SCREENSHOT, frame.screenshot ? nullptr : "Save a screenshot (F12)",
                    !frame.capture_busy))
        _request_capture(CaptureRequest::Action::SCREENSHOT);
    if (icon_button("##record", frame.recording ? Icon::STOP_RECORDING : Icon::RECORD,
                    frame.recording ? "Stop recording (F10)" : "Record a video (F10)", !frame.capture_busy))
        _request_capture(frame.recording ? CaptureRequest::Action::STOP_RECORDING : CaptureRequest::Action::RECORD_MP4);

    ImGui::EndMainMenuBar();
}

void MujocoGui::_set_replay_time(const double& time)
{
    Requests request;
    request.replay_time = time;
    _request(request);
}

/**
 * @brief _replay_bar draws the time of the recording that is replayed, below the 3D view, to go to any instant. In a narrow
 *        view, the speed and the time are left out if they do not fit.
 */
void MujocoGui::_replay_bar(const Frame& frame, const float view_rect[4])
{
    const Replay& replay = frame.replay;
    const ImGuiStyle& style = ImGui::GetStyle();
    ImGui::SetNextWindowPos(ImVec2(view_rect[0], view_rect[1]));
    ImGui::SetNextWindowSize(ImVec2(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]));
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoSavedSettings
                                   | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoDocking
                                   | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    if (ImGui::Begin("##replay_bar", nullptr, flags))
    {
        const bool stepped = frame.statistics.stepped_by_program;
        const bool running = frame.statistics.running;
        char time[64], speed[32];
        std::snprintf(time, sizeof(time), "%.2f / %.2f s", replay_dragged_ ? replay_drag_ : replay.time, replay.duration);
        std::snprintf(speed, sizeof(speed), "%.3gx###speed", replay.speed);

        // What fits
        const float spacing = style.ItemSpacing.x;
        auto text_width = [&](const char* text) { return ImGui::CalcTextSize(text, nullptr, true).x + spacing; };
        auto button_width = [&](const char* text) { return text_width(text) + 2 * style.FramePadding.x; };
        char longest_time[64];
        std::snprintf(longest_time, sizeof(longest_time), "%.2f / %.2f s", replay.duration, replay.duration);
        const float time_width = text_width(longest_time);
        const float speed_width = std::max(button_width("-0.25x"), button_width(speed));
        const float smallest = 5 * ImGui::GetFontSize();
        const char* continue_text = "Continue from here";
        const float left = ImGui::GetContentRegionAvail().x - ICON_BUTTON_WIDTH * ImGui::GetFrameHeight() - spacing;
        if (left - button_width(continue_text) - time_width - speed_width < smallest)
            continue_text = "Continue";
        float slider = left - button_width(continue_text);
        const bool with_time = slider - time_width >= smallest;
        slider -= with_time ? time_width : 0;
        const bool with_speed = slider - speed_width >= smallest;
        slider -= with_speed ? speed_width : 0;

        if (icon_button("##replay_play", running ? Icon::PAUSE : Icon::PLAY,
                        stepped ? STEPPED_BY_PROGRAM : (running ? "Pause (Space)" : "Play (Space)"), !stepped))
            _request({true, false, false, -1});
        ImGui::SameLine();
        // While it is dragged, the slider is where the mouse is: the simulation follows it
        double value = replay_dragged_ ? replay_drag_ : replay.time;
        const double start = 0;
        ImGui::SetNextItemWidth(std::max(slider, 1.0f));
        if (ImGui::SliderScalar("##replay_time", ImGuiDataType_Double, &value, &start, &replay.duration, "",
                                ImGuiSliderFlags_NoInput | ImGuiSliderFlags_NoRoundToFormat))
        {
            replay_drag_ = value;
            _set_replay_time(value);
        }
        if (ImGui::IsItemActivated())
            replay_drag_ = value;
        replay_dragged_ = ImGui::IsItemActive();
        if (replay_dragged_ || ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal))
            ImGui::SetTooltip(replay_dragged_ ? "%.3f s" : "%.3f s of the recording (Left and Right: one step)", value);
        if (with_time)
        {
            ImGui::SameLine();
            const float x = ImGui::GetCursorPosX();
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(time);
            ImGui::SameLine(0, 0);
            ImGui::SetCursorPosX(x + time_width);
        }
        else
            ImGui::SameLine();
        if (with_speed)
        {
            if (ImGui::Button(speed, ImVec2(speed_width - spacing, 0)))
                ImGui::OpenPopup("##speeds");
            ImGui::SetItemTooltip("Speed");
            ImGui::SetNextWindowPos(ImGui::GetItemRectMin(), ImGuiCond_Always, ImVec2(0, 1));  // above the button
            if (ImGui::BeginPopup("##speeds"))
            {
                auto set_speed = [this](const double& s) {
                    _call([s](Simulator& sim) { sim.set_replay_speed(s); }, "The speed was not changed");
                };
                const double sign = replay.speed < 0 ? -1 : 1;
                for (const double s : {8.0, 4.0, 2.0, 1.0, 0.5, 0.25, 0.1, 0.05})
                {
                    char text[32];
                    std::snprintf(text, sizeof(text), "%gx", s);
                    if (ImGui::MenuItem(text, nullptr, std::abs(replay.speed) == s))
                        set_speed(sign * s);
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Backwards", nullptr, sign < 0))
                    set_speed(-replay.speed);
                ImGui::Separator();
                // Any other one
                double custom = replay.speed;
                ImGui::SetNextItemWidth(std::max(ImGui::GetContentRegionAvail().x, 5 * ImGui::GetFontSize()));
                if (ImGui::InputDouble("##custom", &custom, 0, 0, "%.4gx",
                                       ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll))
                {
                    if (custom != 0)  // with 0, it stays as it was
                        set_speed(std::copysign(std::clamp(std::abs(custom), 0.01, 100.0), custom));
                    ImGui::CloseCurrentPopup();
                }
                ImGui::SetItemTooltip("Write any speed from 0.01 to 100, and press Enter. Negative: backwards");
                ImGui::EndPopup();
            }
            ImGui::SameLine();
        }
        if (ImGui::Button(continue_text))
            _call([](Simulator& sim) { sim.end_replay(); }, "The replay did not end");
        ImGui::SetItemTooltip("Leave the recording, and simulate from this instant");
    }
    ImGui::End();
    ImGui::PopStyleVar();
}

// The name of an integrator (mjtIntegrator), as in a MJCF file
static const char* integrator_name(const int& integrator)
{
    switch (integrator)
    {
    case mjINT_EULER:        return "Euler";
    case mjINT_RK4:          return "RK4";
    case mjINT_IMPLICIT:     return "implicit";
    case mjINT_IMPLICITFAST: return "implicitfast";
    default:                 return "unknown integrator";
    }
}

namespace
{
constexpr const char* AUTHOR = "\u00A9 Juan Jose Quiroz Omana";
}

/**
 * @brief _credit writes the name of this library and its author in a corner of the 3D view, when there is no status bar, which has them.
 */
void MujocoGui::_credit(const float view_rect[4]) const
{
    const std::string whole = std::string("mujoco_stage ") + AUTHOR;
    const float margin = 0.6f * ImGui::GetFontSize(), width = view_rect[2] - view_rect[0] - 2 * margin;
    const char* text = ImGui::CalcTextSize(whole.c_str()).x <= width ? whole.c_str() : AUTHOR;
    const ImVec2 size = ImGui::CalcTextSize(text);
    const ImVec2 corner(std::floor(view_rect[2] - margin - size.x), std::floor(view_rect[3] - margin - size.y));
    ImDrawList* draw = ImGui::GetBackgroundDrawList();  // below the panels and the windows
    draw->PushClipRect(ImVec2(view_rect[0], view_rect[1]), ImVec2(view_rect[2], view_rect[3]));
    const float shadow = std::max(1.0f, content_scale_);
    draw->AddText(corner + ImVec2(shadow, shadow), IM_COL32(0, 0, 0, 190), text);  // also seen over something white
    draw->AddText(corner, IM_COL32(255, 255, 255, 215), text);
    draw->PopClipRect();
}

void MujocoGui::_status_bar(const Frame& frame)
{
    const Statistics& s = frame.statistics;
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings
                                   | ImGuiWindowFlags_MenuBar;
    if (ImGui::BeginViewportSideBar("##status_bar", ImGui::GetMainViewport(), ImGuiDir_Down,
                                    ImGui::GetFrameHeight(), flags))
    {
        if (ImGui::BeginMenuBar())
        {
            // What the last item is, shown when the mouse is over it
            auto explain = [](const char* text) {
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("%s", text);
            };
            if (frame.replay.active)
            {
                status_badge(s.running ? "Replaying" : "Replay", color(ACCENT));
                explain("What is shown is a recording of a simulation: the commands of the program have no effect.\n"
                        "Continue from here, below the 3D view, simulates again");
            }
            else if (s.running)
            {
                status_badge("Running", color(0x5FBE6E));
                explain("The simulation runs in real time (Space: pause)");
            }
            else if (s.stepped_by_program)
            {
                status_badge("Stepped by the program", color(ACCENT));
                explain(STEPPED_BY_PROGRAM);
            }
            else
            {
                status_badge("Paused", color(0xDCA53C));
                explain("The simulation is paused (Space: play, Right: one step)");
            }
            const ImU32 value = ImGui::GetColorU32(ImGuiCol_Text);
            const ImU32 label = ImGui::GetColorU32(color(0xA1A7B0));
            char number[64], timestep[48];
            status_separator();
            std::snprintf(number, sizeof(number), "%.3f", frame.state.time);
            status_field({{"t ", label}, {number, value, "00.000"}, {" s", label}});
            explain("Simulated time");

            // RTF samples cover half a second. Ignore a single slow sample and the initial zero.
            const double now = ImGui::GetTime();
            if (!s.running || frame.replay.active || s.stepped_by_program || s.real_time_factor <= 0 || s.real_time_factor >= 0.99)
                slow_since_ = -1;
            else if (slow_since_ < 0)
                slow_since_ = now;
            if (s.running)
            {
                status_separator();
                const bool slow = slow_since_ >= 0 && now - slow_since_ >= 0.6;
                const ImU32 rtf = slow ? ImGui::GetColorU32(color(s.real_time_factor < 0.90 ? 0xED817B : 0xE5B45E)) : value;
                std::snprintf(number, sizeof(number), "%.2f", s.real_time_factor);
                status_field({{"RTF ", label}, {number, rtf}});
                explain(frame.replay.active ? "Playback time / real time"
                                            : "Real-time factor: simulated time / real time.\n"
                                              "Below 1, the computer cannot keep up with real time.");
            }
            // Leave room for the recording indicator before fitting the remaining statistics.
            const float gap = 1 + 2 * ImGui::GetStyle().ItemSpacing.x;
            const float right = ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x;
            char recording[64];
            float limit = right;
            if (frame.replay.recording)
            {
                std::snprintf(recording, sizeof(recording), "Recording %.1f s", frame.replay.recorded_time);
                limit -= gap + status_badge_width(recording);
            }
            auto fits = [&](const float& width) { return ImGui::GetCursorPosX() + gap + width <= limit; };
            std::snprintf(number, sizeof(number), "%.0f", s.step_time_us);
            std::snprintf(timestep, sizeof(timestep), "%g", 1000 * frame.m->opt.timestep);
            if (fits(ImGui::CalcTextSize("Step 000 \u00B5s /  ms").x + ImGui::CalcTextSize(timestep).x
                     + std::max(0.0f, ImGui::CalcTextSize(number).x - ImGui::CalcTextSize("000").x)))
            {
                status_separator();
                status_field({{"Step ", label}, {number, value, "000"}, {" \u00B5s / ", label}, {timestep, value}, {" ms", label}});
                explain("Time to compute a step / simulated time of a step (the timestep of the model).\n"
                        "View > Profiler shows what takes the time.");
            }
            const char* integrator = integrator_name(frame.m->opt.integrator);
            const float fps_width = ImGui::CalcTextSize("000 FPS").x;
            if (fits(ImGui::CalcTextSize(integrator).x + gap + fps_width))
            {
                status_separator();
                ImGui::TextUnformatted(integrator);
                explain(is_editor_ ? "Integrator of the model: how MuJoCo computes the velocities and the positions after each step.\n"
                                     "The Physics panel changes it."
                                   : "Integrator of the model: how MuJoCo computes the velocities and the positions after each step.\n"
                                     "The program changes it with set_integrator().");
            }
            if (fits(fps_width))
            {
                status_separator();
                std::snprintf(number, sizeof(number), "%.0f", s.fps);
                status_field({{number, value, "000"}, {" FPS", label}});
                explain("Frames per second: how often the window is drawn (the simulation steps do not depend on it)");
            }
            if (frame.replay.recording)
            {
                status_separator();
                status_badge(recording, color(0xE14B46));
                explain("The simulation is being recorded (Capture > Stop recording the simulation)");
            }
            if (perturb_button_ >= 0 && selected_body_ > 0)
            {
                status_separator();
                ImGui::TextColored(color(SELECTION), "%s %s",
                                   perturb_button_ == ImGuiMouseButton_Right ? "Moving" : "Rotating",
                                   body_label(frame.m, selected_body_).c_str());
            }
            const auto* joints = frame.m->jnt_type;
            if (s.running && frame.preview_floor && std::find(joints, joints + frame.m->njnt, mjJNT_FREE) != joints + frame.m->njnt)
            {
                status_separator();
                ImGui::TextColored(color(ACCENT), "The floor is only a preview");
                explain("The model has no floor, so nothing holds what falls. The one in the window is only drawn\n"
                        "(Visualization > Rendering).");
            }
            _unread_messages();
            // The result of a screenshot or a video (not in the next ones)
            Message message;
            {
                std::lock_guard<std::mutex> lock(requests_mutex_);
                message = message_;
            }
            if (!message.text.empty() && !frame.screenshot && !frame.recording
                && std::chrono::steady_clock::now() - message.time < std::chrono::seconds(message.is_error ? 15 : 6))
            {
                status_separator();
                ImGui::TextColored(color(message.is_error ? SELECTION : ACCENT), "%s", message.text.c_str());
                explain(message.details.c_str());
            }

            // Fit the credits in the remaining space, keeping the model name and About separate.
            const char* model = frame.m->names;
            const char* library = "mujoco_stage";
            const char* version = " v" MUJOCO_STAGE_VERSION;
            const char* author_version = "\u00A9 Juan Jose Quiroz Omana v" MUJOCO_STAGE_VERSION;
            const char* options[][3] = {{model, library, AUTHOR}, {model, author_version}, {author_version}, {AUTHOR}, {model}};
            const ImU32 muted = ImGui::GetColorU32(ImGuiCol_TextDisabled);
            for (const auto& option : options)
            {
                float width = 0;
                for (const char* text : option)
                    if (text && text[0])
                    {
                        width += (width > 0 ? gap : 0) + ImGui::CalcTextSize(text).x;
                        if (text == library)
                            width += ImGui::CalcTextSize(version).x;
                    }
                if (width == 0 || ImGui::GetCursorPosX() + width > right)
                    continue;
                ImGui::SetCursorPosX(right - width);
                bool first = true;
                for (const char* text : option)
                {
                    if (!text || !text[0])
                        continue;
                    if (!first)
                        status_separator();
                    first = false;
                    if (text == model)
                    {
                        ImGui::TextUnformatted(model);
                        explain("Name of the model");
                    }
                    else
                    {
                        if (text == library)
                            status_field({{library, label}, {version, muted}});
                        else
                            ImGui::TextDisabled("%s", text);
                        explain("About mujoco_stage: its version, license and libraries");
                        if (ImGui::IsItemClicked())
                            show_about_ = true;
                    }
                }
                break;
            }
            ImGui::EndMenuBar();
        }
    }
    ImGui::End();
}


//--------------------------------------------------------------------------------------------------
// Panels
//--------------------------------------------------------------------------------------------------

namespace
{
/**
 * @brief The kinds of objects of the Scene panel: their names, and the colors of their icons.
 */
const char* object_kind(const int& type)
{
    switch (type)
    {
    case mjOBJ_BODY:   return "body";
    case mjOBJ_JOINT:  return "joint";
    case mjOBJ_SITE:   return "site";
    case mjOBJ_CAMERA: return "camera";
    case mjOBJ_LIGHT:  return "light";
    case mjOBJ_SENSOR: return "sensor";
    case mjOBJ_ACTUATOR: return "actuator";
    default:           return "geometry";
    }
}

ImU32 object_color(const int& type)
{
    switch (type)
    {
    case mjOBJ_BODY:   return ImGui::GetColorU32(color(0x9BA0A8));
    case mjOBJ_JOINT:  return ImGui::GetColorU32(color(0xE58A4F));
    case mjOBJ_SITE:   return ImGui::GetColorU32(color(0xE0645C));
    case mjOBJ_CAMERA: return ImGui::GetColorU32(color(0x4FA3E0));
    case mjOBJ_LIGHT:  return ImGui::GetColorU32(color(0xE6CF5A));
    case mjOBJ_SENSOR: return ImGui::GetColorU32(color(0x5FBE6E));
    case mjOBJ_ACTUATOR: return ImGui::GetColorU32(color(0x3FB8AF));
    default:           return ImGui::GetColorU32(color(0xB48AE0));
    }
}

/**
 * @brief draw_object_icon draws the icon of an object in a square (the font has no icons).
 */
void draw_object_icon(ImDrawList* draw, const mjModel* m, const int& type, const int& id, const ImVec2& corner, const float& size)
{
    const ImU32 col = object_color(type);
    const float line = std::max(1.0f, 0.1f * size);
    const ImVec2 c = corner + ImVec2(0.5f, 0.5f) * size;
    auto at = [&](const float& x, const float& y) { return c + ImVec2(x, y) * size; };
    switch (type)
    {
    case mjOBJ_BODY:  // a cube
    {
        const ImVec2 hexagon[6] = {at(0, -0.42f), at(0.37f, -0.21f), at(0.37f, 0.21f),
                                   at(0, 0.42f), at(-0.37f, 0.21f), at(-0.37f, -0.21f)};
        draw->AddPolyline(hexagon, 6, col, line, ImDrawFlags_Closed);
        for (const int& i : {1, 3, 5})
            draw->AddLine(c, hexagon[i], col, line);
        break;
    }
    case mjOBJ_JOINT:
        if (m->jnt_type[id] == mjJNT_SLIDE)  // a double arrow
        {
            draw->AddLine(at(-0.4f, 0), at(0.4f, 0), col, line);
            for (const float& side : {-1.0f, 1.0f})
                draw->AddTriangleFilled(at(side * 0.46f, 0), at(side * 0.2f, -0.2f), at(side * 0.2f, 0.2f), col);
        }
        else  // a turn about a point
        {
            draw->PathArcTo(c, 0.36f * size, -0.35f * IM_PI, 1.2f * IM_PI);
            draw->PathStroke(col, line);
            draw->AddTriangleFilled(at(0.02f, -0.46f), at(0.32f, -0.42f), at(0.16f, -0.14f), col);
            draw->AddCircleFilled(c, 0.12f * size, col);
        }
        break;
    case mjOBJ_SITE:
        draw->AddCircleFilled(c, 0.26f * size, col);
        break;
    case mjOBJ_CAMERA:
        draw->AddRectFilled(at(-0.42f, -0.24f), at(0.16f, 0.24f), col, 0.08f * size);
        draw->AddTriangleFilled(at(0.18f, 0), at(0.42f, -0.24f), at(0.42f, 0.24f), col);
        break;
    case mjOBJ_LIGHT:
        draw->AddCircleFilled(c, 0.18f * size, col);
        for (int i = 0; i < 8; i++)
        {
            const ImVec2 ray(std::cos(0.25f * IM_PI * i), std::sin(0.25f * IM_PI * i));
            draw->AddLine(c + ray * (0.28f * size), c + ray * (0.42f * size), col, line);
        }
        break;
    case mjOBJ_SENSOR:  // waves
        draw->AddCircleFilled(at(-0.3f, 0.3f), 0.1f * size, col);
        for (const float& radius : {0.34f, 0.62f})
        {
            draw->PathArcTo(at(-0.3f, 0.3f), radius * size, -0.5f * IM_PI, 0);
            draw->PathStroke(col, line);
        }
        break;
    default:  // a shape
        draw->AddRect(at(-0.34f, -0.34f), at(0.34f, 0.34f), col, 0.1f * size, line);
    }
}
}  // namespace

bool MujocoGui::_was_added(const mjModel* m, const int& type, const int& id) const
{
    const char* name = id >= 0 && id < object_count(m, type) ? mj_id2name(m, type, id) : nullptr;
    // In the editor there is no program that uses the others
    if (name && is_editor_ && (type == mjOBJ_SITE || type == mjOBJ_CAMERA || type == mjOBJ_LIGHT))
        return true;
    // Also the links of the robots, and their joints
    if (name && is_editor_ && id > 0 && type == mjOBJ_BODY)
        return true;
    if (name && is_editor_ && type == mjOBJ_JOINT && m->jnt_type[id] != mjJNT_FREE)
        return true;
    // The floor, etc. A body with that name would be found first
    if (type == mjOBJ_GEOM && (!name || m->geom_bodyid[id] != 0 || mj_name2id(m, mjOBJ_BODY, name) >= 0))
        return false;
    return name && ((is_editor_ && type == mjOBJ_GEOM) || added_.count({type, name}) > 0);
}

/**
 * @brief _can_move_body whether the gizmo and the Pose fields move a body. A link only if the user can change its robot: otherwise, it is only
 *        moved by its joints.
 */
bool MujocoGui::_can_move_body(const mjModel* m, const int& b) const
{
    const Movable type = movable(m, b);
    return type != Movable::NONE && (type != Movable::LINK || _was_added(m, mjOBJ_BODY, b));
}

/**
 * @brief _set_home makes the current positions of the joints those of the "home" keyframe (SceneBuilder::set_home_positions()).
 */
void MujocoGui::_set_home(const mjModel* m, const State& state)
{
    SceneEdit edit;
    edit.action = SceneEdit::Action::SET_HOME;
    edit.type = mjOBJ_JOINT;
    for (int j = 0; j < m->njnt; j++)
    {
        const char* name = mj_id2name(m, mjOBJ_JOINT, j);
        const std::size_t adr = static_cast<std::size_t>(m->jnt_qposadr[j]);
        if (!name || (m->jnt_type[j] != mjJNT_HINGE && m->jnt_type[j] != mjJNT_SLIDE) || adr >= state.qpos.size())
            continue;
        edit.joints.push_back(name);
        edit.positions.push_back(state.qpos[adr]);
    }
    _request_edit(edit);
    show_message("Home is now where the joints are", "Simulation > Reset to keyframe > home takes them back", false);
}

void MujocoGui::_remove_selection(const mjModel* m)
{
    if (!selected_measurement_.empty())  // its bodies stay
    {
        _call([name = selected_measurement_](Simulator& sim) { sim.remove_measurement(name); });
        return;
    }
    if (!selected_caption_.name.empty())
        return _remove_caption(selected_caption_);
    const int type = object_.id >= 0 ? object_.type : static_cast<int>(mjOBJ_BODY);
    const int id = object_.id >= 0 ? object_.id : selected_body_;
    if (type == mjOBJ_GEOM && _can_edit_geometry(m, id))
    {
        const int body = m->geom_bodyid[id];
        if (m->body_geomnum[body] == 1)
            return show_message("Not deleted: it is the only geometry of " + body_label(m, body), "Delete the body instead", true);
        SceneEdit edit = _geometry_edit(m, id);
        edit.action = SceneEdit::Action::REMOVE_GEOMETRY;
        _request_edit(edit);
        return;
    }
    if (!_was_added(m, type, id))
        return;
    SceneEdit edit;
    edit.action = SceneEdit::Action::REMOVE;
    edit.type = static_cast<mjtObj>(type);
    edit.name = mj_id2name(m, type, id);
    _request_edit(edit);
}

bool MujocoGui::_can_duplicate(const mjModel* m, const int& type, const int& id)
{
    if (id < 0 || id >= object_count(m, type) || !mj_id2name(m, type, id))
        return false;
    return type == mjOBJ_SITE || type == mjOBJ_CAMERA || type == mjOBJ_LIGHT
           || (type == mjOBJ_BODY && id > 0 && m->body_parentid[id] == 0);
}

void MujocoGui::_duplicate_selection(const mjModel* m)
{
    const int type = object_.id >= 0 ? object_.type : static_cast<int>(mjOBJ_BODY);
    const int id = object_.id >= 0 ? object_.id : selected_body_;
    if (!_can_duplicate(m, type, id))
        return;
    SceneEdit edit;
    edit.action = SceneEdit::Action::DUPLICATE;
    edit.type = static_cast<mjtObj>(type);
    edit.name = mj_id2name(m, type, id);
    _request_edit(edit);
}

/**
 * @brief _add_site_menu adds a site to a body, at its origin, or to the world, where the camera looks.
 */
void MujocoGui::_add_site_menu(const mjModel* m, const mjvCamera& cam, const int& body)
{
    const char* name = mj_id2name(m, mjOBJ_BODY, body);
    ImGui::TextDisabled("On %s", body_label(m, body).c_str());
    if (!name)
    {
        ImGui::TextDisabled("(the body has no name in the model)");
        return;
    }
    const double r = 0.05;
    const struct { AddIcon icon; const char *label, *name; mjtGeom shape; double size[3]; } shapes[] = {
        {AddIcon::SPHERE, "Sphere", "sphere", mjGEOM_SPHERE, {r, 0, 0}},
        {AddIcon::CAPSULE, "Capsule", "capsule", mjGEOM_CAPSULE, {r, 2 * r, 0}},
        {AddIcon::CYLINDER, "Cylinder", "cylinder", mjGEOM_CYLINDER, {r, 2 * r, 0}},
        {AddIcon::ELLIPSOID, "Ellipsoid", "ellipsoid", mjGEOM_ELLIPSOID, {r, r, 2 * r}},
        {AddIcon::BOX, "Box", "box", mjGEOM_BOX, {r, r, r}},
        {AddIcon::PLANE, "Plane", "plane", mjGEOM_BOX, {4 * r, 4 * r, 0.001}}};  // the sites have no planes: a thin box
    for (const auto& s : shapes)
        if (add_item(s.icon, mjOBJ_SITE, s.label))
        {
            SceneEdit edit;
            edit.name = s.name;
            edit.parent = name;
            edit.shape = s.shape;
            std::copy(s.size, s.size + 3, edit.size);
            const float rgba[4] = {0.2f, 0.6f, 1.0f, 0.4f};
            std::copy(rgba, rgba + 4, edit.rgba);
            if (body == 0)
                mju_copy3(edit.pos, cam.lookat);
            _request_edit(edit);
        }
}

/**
 * @brief _add_sensor_menu adds a sensor, which is a site, or a camera, as _add_site_menu() does.
 */
void MujocoGui::_add_sensor_menu(const Frame& frame, const int& body)
{
    const mjModel* m = frame.m;
    using Sensor = SceneEdit::Sensor;
    const char* name = mj_id2name(m, mjOBJ_BODY, body);
    ImGui::TextDisabled("On %s", body_label(m, body).c_str());
    if (!name)
    {
        ImGui::TextDisabled("(the body has no name in the model)");
        return;
    }
    const struct { AddIcon icon; const char *label, *name, *help; Sensor sensor; } sensors[] = {
        {AddIcon::IMU, "IMU", "imu", "Orientation, angular velocity and linear acceleration of the body", Sensor::IMU},
        {AddIcon::FORCE_TORQUE, "Force/torque", "wrench", "Force and torque that the parent of the body exerts on it", Sensor::FORCE_TORQUE},
        {AddIcon::TOUCH, "Touch", "touch", "Normal force of the contacts of the body inside a box", Sensor::TOUCH},
        {AddIcon::RANGEFINDER, "Rangefinder", "range", "Distance to the first object along its z axis", Sensor::RANGEFINDER}};
    for (const auto& s : sensors)
    {
        const bool valid = s.sensor != Sensor::FORCE_TORQUE || body > 0;
        if (add_item(s.icon, mjOBJ_SENSOR, s.label, valid))
        {
            SceneEdit edit;
            edit.sensor = s.sensor;
            edit.name = s.name;
            edit.parent = name;
            std::fill(edit.size, edit.size + 3, 0.05);  // of the box of the touch sensor
            if (body == 0)
                mju_copy3(edit.pos, frame.cam.lookat);
            _request_edit(edit);
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", valid ? s.help : "It measures between a body and its parent: the world has none");
    }
    if (add_item(AddIcon::CAMERA, mjOBJ_CAMERA, "Camera"))
    {
        SceneEdit edit;
        edit.type = mjOBJ_CAMERA;
        edit.name = "camera";
        edit.parent = name;
        if (body == 0)
        {
            // Halfway to where the view looks: at its eye, the camera would not be seen
            const ViewCamera camera = camera_of_view(mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1), frame.cam, 1, 1);
            mju_copy3(edit.pos, camera.pos);
            mju_copy4(edit.quat, camera.quat);
            for (int k = 0; k < 3 && frame.cam.type != mjCAMERA_FIXED; k++)
                edit.pos[k] = 0.5 * (edit.pos[k] + frame.cam.lookat[k]);
        }
        else
        {
            // Along the x axis of the body, with its z axis up
            const mjtNum mat[9] = {0, 0, -1, -1, 0, 0, 0, 1, 0};
            mju_mat2Quat(edit.quat, mat);
        }
        _request_edit(edit);
    }
    ImGui::SetItemTooltip("%s", body == 0 ? "In front of the 3D view, looking in the same direction.\n"
                                              "Add > Camera with this view: to see exactly what the 3D view shows"
                                            : "It looks along the x axis of the body");
}

/**
 * @brief _add_camera_of_view adds a camera to the world that sees the same as the 3D view: with its pose, its field of view and its shape.
 */
void MujocoGui::_add_camera_of_view(const Frame& frame)
{
    const ViewCamera camera = camera_of_view(mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1), frame.cam,
                                             view_size_[0], view_size_[1]);
    SceneEdit edit;
    edit.type = mjOBJ_CAMERA;
    edit.name = "camera";
    edit.parent = "world";
    mju_copy3(edit.pos, camera.pos);
    mju_copy4(edit.quat, camera.quat);
    edit.fovy = camera.fovy;
    edit.resolution[0] = camera.width;
    edit.resolution[1] = camera.height;
    _request_edit(edit);
}

/**
 * @brief _add_light_menu adds a light to a body, or to the world, above where the camera looks. MuJoCo does not draw the
 *        other types of lights.
 */
void MujocoGui::_add_light_menu(const Frame& frame, const int& body)
{
    const mjModel* m = frame.m;
    const char* name = mj_id2name(m, mjOBJ_BODY, body);
    ImGui::TextDisabled("On %s", body_label(m, body).c_str());
    if (!name)
    {
        ImGui::TextDisabled("(the body has no name in the model)");
        return;
    }
    const struct { AddIcon icon; const char *label, *name, *help; bool directional; double height; } lights[] = {
        {AddIcon::SPOT, "Spot", "spot", "A cone of light from a point, as a lamp", false, 2},
        {AddIcon::SUN, "Sun", "sun", "A directional light: it comes from far away, always in the same direction", true, 3}};
    for (const auto& l : lights)
    {
        if (add_item(l.icon, mjOBJ_LIGHT, l.label))
        {
            SceneEdit edit;
            edit.type = mjOBJ_LIGHT;
            edit.name = l.name;
            edit.parent = name;
            edit.directional = l.directional;
            if (body == 0)
            {
                mju_copy3(edit.pos, frame.cam.lookat);  // it shines down
                edit.pos[2] += l.height;
            }
            else
            {
                const mjtNum x_axis[3] = {1, 0, 0};
                light_quat(x_axis, edit.quat);
            }
            _request_edit(edit);
        }
        ImGui::SetItemTooltip("%s.\n%s", l.help, body == 0 ? "It shines down on what the 3D view looks at"
                                                          : "It shines along the x axis of the body, without shadows");
    }
}

/**
 * @brief _add_joint_menu adds a joint that lets a body move with respect to the one that carries it. Its axis is the z axis of the body, and
 *        the gizmo and the Properties panel change it.
 */
void MujocoGui::_add_joint_menu(const mjModel* m, const int& body)
{
    using JOINT = SceneBuilder::JOINT;
    const char* name = mj_id2name(m, mjOBJ_BODY, body);
    const bool is_fixed = _is_fixed_by_joint(m, body);
    const std::string problem = joint_problem(m, body, is_fixed);
    const bool valid = problem.empty();
    if (body > 0)
        ImGui::TextDisabled("To move %s with respect to %s", body_label(m, body).c_str(), body_label(m, m->body_parentid[body]).c_str());
    else
        ImGui::TextDisabled("Select the body that it moves");
    const struct { AddIcon icon; const char *label, *help; JOINT type; } joints[] = {
        {AddIcon::HINGE, "Hinge", "It turns about an axis", JOINT::HINGE},
        {AddIcon::SLIDE, "Slide", "It moves along an axis", JOINT::SLIDE},
        {AddIcon::BALL, "Ball", "It turns in any direction about a point", JOINT::BALL}};
    for (const auto& j : joints)
    {
        if (add_item(j.icon, mjOBJ_JOINT, j.label, valid))
        {
            SceneEdit edit;
            edit.type = mjOBJ_JOINT;
            edit.name = "joint";
            edit.parent = name;
            edit.joint.type = j.type;
            _request_edit(edit);
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s%s", valid ? j.help : problem.c_str(), is_fixed ? FIXED_BY_JOINT : "");
    }
}

/**
 * @brief _add_actuator_menu adds an actuator to a joint (-1: there is none), with gains for the inertia that it moves.
 */
void MujocoGui::_add_actuator_menu(const mjModel* m, const int& joint)
{
    using ACTUATOR = SceneBuilder::ACTUATOR;
    const char* name = joint >= 0 ? mj_id2name(m, mjOBJ_JOINT, joint) : nullptr;
    const std::string problem = actuator_problem(m, joint);
    const bool valid = problem.empty();
    if (valid)
        ImGui::TextDisabled("To move %s", name);
    else
        ImGui::TextDisabled("Select a hinge or a slide joint");
    const struct { AddIcon icon; const char *label, *help; ACTUATOR type; } actuators[] = {
        {AddIcon::MOTOR, "Motor", "Its command is a torque, or a force", ACTUATOR::MOTOR},
        {AddIcon::POSITION, "Position", "Its command is the position of the joint", ACTUATOR::POSITION},
        {AddIcon::VELOCITY, "Velocity", "Its command is the velocity of the joint", ACTUATOR::VELOCITY}};
    for (const auto& a : actuators)
    {
        if (add_item(a.icon, mjOBJ_ACTUATOR, a.label, valid))
        {
            SceneEdit edit;
            edit.type = mjOBJ_ACTUATOR;
            edit.name = std::string(name) + "_motor";
            edit.parent = name;
            edit.actuator.type = a.type;
            // As a spring that moves it at 50 rad/s (8 Hz), without oscillations
            auto rounded = [](const double& value) {
                const double unit = std::pow(10, std::floor(std::log10(std::max(value, 1e-6))) - 1);
                return std::max(1e-6, std::round(value / unit) * unit);
            };
            const double frequency = 50, inertia = m->dof_M0[m->jnt_dofadr[joint]];
            if (a.type == ACTUATOR::POSITION)
            {
                edit.actuator.gain = rounded(frequency * frequency * inertia);
                edit.actuator.damping = rounded(2 * frequency * inertia);
            }
            else if (a.type == ACTUATOR::VELOCITY)
                edit.actuator.gain = rounded(frequency * inertia);
            _request_edit(edit);
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", valid ? a.help : problem.c_str());
    }
}

/**
 * @brief _add_geometry_menu adds a shape to a body, at its end along its z axis, with the density of the body.
 */
void MujocoGui::_add_geometry_menu(const mjModel* m, const int& body)
{
    const char* name = body > 0 ? mj_id2name(m, mjOBJ_BODY, body) : nullptr;
    if (name)
        ImGui::TextDisabled("It moves with %s", name);
    else
        ImGui::TextDisabled("Select the body that has it");
    // The volume of the shapes that give the mass, and the box of the body along its axes
    auto volume = [](const int& shape, const mjtNum* s) {
        switch (shape)
        {
        case mjGEOM_SPHERE:    return 4 * mjPI / 3 * s[0] * s[0] * s[0];
        case mjGEOM_CAPSULE:   return mjPI * s[0] * s[0] * (2 * s[1] + 4 * s[0] / 3);
        case mjGEOM_CYLINDER:  return 2 * mjPI * s[0] * s[0] * s[1];
        case mjGEOM_ELLIPSOID: return 4 * mjPI / 3 * s[0] * s[1] * s[2];
        case mjGEOM_BOX:       return 8 * s[0] * s[1] * s[2];
        default:               return 0.0;
        }
    };
    double whole = 0, low = 0, high = 0, radius = 0;
    bool known = name != nullptr;
    const float* color = nullptr;
    for (int g = name ? m->body_geomadr[body] : 0; name && g < m->body_geomadr[body] + m->body_geomnum[body]; g++)
    {
        const double v = volume(m->geom_type[g], m->geom_size + 3 * g);
        known &= v > 0;
        whole += v;
        mjtNum mat[9], center[3];
        mju_quat2Mat(mat, m->geom_quat + 4 * g);
        mju_mulMatVec3(center, mat, m->geom_aabb + 6 * g);
        double half = 0;
        for (int k = 0; k < 3; k++)
            half += std::abs(mat[6 + k]) * m->geom_aabb[6 * g + 3 + k];
        const double z = m->geom_pos[3 * g + 2] + center[2];
        low = color ? std::min(low, z - half) : z - half;
        high = color ? std::max(high, z + half) : z + half;
        radius = std::max(radius, std::min(m->geom_rbound[g], m->geom_type[g] == mjGEOM_PLANE ? 0.1 : 1e3));
        if (!color)
            color = drawn_color(m, g);
    }
    const double density = known && whole > 0 && m->body_mass[body] > 0 ? m->body_mass[body] / whole : 1000;
    const double r = radius > 0 ? std::clamp(0.3 * radius, 0.002, 0.05) : 0.05;
    const struct { AddIcon icon; const char* label; mjtGeom shape; double size[3]; double height; } shapes[] = {
        {AddIcon::BOX, "Box", mjGEOM_BOX, {r, r, r}, r},
        {AddIcon::SPHERE, "Sphere", mjGEOM_SPHERE, {r, 0, 0}, r},
        {AddIcon::CYLINDER, "Cylinder", mjGEOM_CYLINDER, {r, r, 0}, r},
        {AddIcon::CAPSULE, "Capsule", mjGEOM_CAPSULE, {r, r, 0}, 2 * r},
        {AddIcon::ELLIPSOID, "Ellipsoid", mjGEOM_ELLIPSOID, {r, r, 1.5 * r}, 1.5 * r}};
    for (const auto& s : shapes)
    {
        if (add_item(s.icon, mjOBJ_GEOM, s.label, name != nullptr))
        {
            SceneEdit edit;
            edit.action = SceneEdit::Action::ADD_GEOMETRY;
            edit.type = mjOBJ_GEOM;
            edit.name = name;
            edit.shape = s.shape;
            std::copy(s.size, s.size + 3, edit.size);
            edit.pos[2] = high + s.height;
            edit.mass = density * volume(s.shape, s.size);
            std::copy(color ? color : OBJECT_COLOR, (color ? color : OBJECT_COLOR) + 4, edit.rgba);
            _request_edit(edit);
        }
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", name ? "At its end along its z axis, with its density. Then the gizmo (W, R) and the Properties panel move it on the body"
                                         : geometry_problem(m, body).c_str());
    }
}

/**
 * @brief _add_connection_menu joins a point of a body to another one, which closes a kinematic chain (SceneBuilder::add_connection()).
 */
void MujocoGui::_add_connection_menu(const mjModel* m, const int& body)
{
    const char* name = body > 0 ? mj_id2name(m, mjOBJ_BODY, body) : nullptr;
    if (!name)
    {
        ImGui::TextDisabled("Select the first of the two bodies");
        return;
    }
    ImGui::TextDisabled("To close a chain, join %s to", name);
    for (int b = 0; b < m->nbody; b++)
    {
        const char* other = mj_id2name(m, mjOBJ_BODY, b);
        if (!other || b == body || m->body_weldid[b] == m->body_weldid[body])
            continue;  // they do not move with respect to each other
        if (ImGui::MenuItem(other))
        {
            SceneEdit edit;
            edit.action = SceneEdit::Action::ADD_CONNECTION;
            edit.type = mjOBJ_SITE;
            edit.name = "loop";
            edit.parent = name;
            edit.other_body = other;
            _request_edit(edit);
        }
        ImGui::SetItemTooltip("Where they are the closest now. Their sites mark the point, and can be moved.\nThe bodies can still turn about it");
    }
}

/**
 * @brief _move_to_body puts a body, with everything on it, on another one. It stays where it is.
 */
void MujocoGui::_move_to_body(const mjModel* m, const int& body, const int& parent)
{
    const char *name = mj_id2name(m, mjOBJ_BODY, body), *parent_name = mj_id2name(m, mjOBJ_BODY, parent);
    if (body <= 0 || !name || !parent_name || m->body_parentid[body] == parent || is_on(m, parent, body))
        return;
    SceneEdit edit;
    edit.action = SceneEdit::Action::SET_PARENT;
    edit.type = mjOBJ_BODY;
    edit.name = name;
    edit.parent = parent_name;
    _request_edit(edit);
}

/**
 * @brief _body_to_add returns the body to which the Add menu adds things: the selected one, or that of the selected object. Otherwise, the world.
 */
int MujocoGui::_body_to_add(const mjModel* m) const
{
    return std::max(0, object_.id >= 0 ? object_body(m, object_.type, object_.id) : selected_body_);
}

/**
 * @brief _joint_to_add returns the joint to which the Add menu adds an actuator: the selected one, or that of the selected body, or -1.
 */
int MujocoGui::_joint_to_add(const mjModel* m) const
{
    return object_.id >= 0 && object_.type == mjOBJ_JOINT ? object_.id : actuated_joint(m, _body_to_add(m));
}

/**
 * @brief _is_fixed_by_joint says whether a body is free, as the new objects are, and can be fixed to the world to add a joint to it: one that
 *        has its Type in the Properties panel.
 */
bool MujocoGui::_is_fixed_by_joint(const mjModel* m, const int& body) const
{
    return body > 0 && has_free_joint(m, body) && is_object(m, body) && _was_added(m, mjOBJ_BODY, body);
}

/**
 * @brief _help_item adds to a menu, at its end, the item that explains the others (see _help_window()).
 */
void MujocoGui::_help_item(const Simulator::HELP& topic)
{
    ImGui::Separator();
    if (add_item(AddIcon::HELP, mjOBJ_UNKNOWN, "Help"))
        _call([topic](Simulator& sim) { sim.show_help(topic); }, "The help was not opened");
    ImGui::SetItemTooltip("What these are, and when they can be added");
}

/**
 * @brief _add_object_menu adds a free object to the world, where the camera looks.
 */
void MujocoGui::_add_object_menu(const mjvCamera& cam)
{
    const double r = 0.05;
    const struct { AddIcon icon; const char *label, *name; mjtGeom shape; double size[3]; } shapes[] = {
        {AddIcon::BOX, "Box", "box", mjGEOM_BOX, {r, r, r}},
        {AddIcon::SPHERE, "Sphere", "sphere", mjGEOM_SPHERE, {r, 0, 0}},
        {AddIcon::CYLINDER, "Cylinder", "cylinder", mjGEOM_CYLINDER, {r, r, 0}},
        {AddIcon::CAPSULE, "Capsule", "capsule", mjGEOM_CAPSULE, {r, r, 0}}};
    for (const auto& s : shapes)
        if (add_item(s.icon, mjOBJ_GEOM, s.label))
        {
            SceneEdit edit;
            edit.type = mjOBJ_BODY;
            edit.name = s.name;
            edit.shape = s.shape;
            std::copy(s.size, s.size + 3, edit.size);
            std::copy(OBJECT_COLOR, OBJECT_COLOR + 4, edit.rgba);
            mju_copy3(edit.pos, cam.lookat);
            edit.pos[2] = std::max(edit.pos[2], 2 * r);  // not in the ground
            _request_edit(edit);
        }
}

namespace
{
const std::string ENVIRONMENT_PREFIX = "environment_";  // of the names of the objects of the library
const std::string FLOOR_PREFIX = "floor_";
constexpr const char* LIBRARY_PAYLOAD = "LIBRARY_OBJECT";  // of what is dragged to the 3D view
constexpr const char* LIBRARY_CATEGORIES[] = {"All", "Objects", "Floors", "Environments", "Robots"};
constexpr int ROBOTS_CATEGORY = 4;  // shown if there are any

/// Suzanne gold, for suzanne_gold
std::string asset_label(std::string text)
{
    std::replace(text.begin(), text.end(), '_', ' ');
    text[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(text[0])));
    return text;
}
}  // namespace

/**
 * @brief _add_asset_menu shows the objects of the library. Those whose names start with the same word (e.g., floor_oak and
 *        floor_concrete) are in a menu.
 */
void MujocoGui::_add_asset_menu(const mjvCamera& cam, const bool& environments)
{
    // By the first word of their names: floor_oak is in Floor. Those of the environments follow environment_
    static const std::array<std::map<std::string, std::vector<std::string>>, 2> all_groups = [] {
        std::array<std::map<std::string, std::vector<std::string>>, 2> found;
        for (const std::string& asset : SceneBuilder::get_asset_names())
        {
            const bool is_environment = asset.rfind(ENVIRONMENT_PREFIX, 0) == 0;
            const std::string label = is_environment ? asset.substr(ENVIRONMENT_PREFIX.size()) : asset;
            found[is_environment][label.substr(0, label.find('_'))].push_back(label);
        }
        return found;
    }();
    auto add_item = [&](const std::string& asset, const std::string& label) {
        if (ImGui::MenuItem(label.c_str()))
            _add_asset(cam, environments ? ENVIRONMENT_PREFIX + asset : asset);
    };
    for (const auto& [group, assets] : all_groups[environments])
    {
        // An environment with a letter, e.g., warehouse_a, is one of several
        if (assets.size() == 1 && (!environments || assets[0] == group))
            add_item(assets[0], asset_label(assets[0]));
        else if (ImGui::BeginMenu(asset_label(group).c_str()))
        {
            for (const std::string& asset : assets)
                add_item(asset, asset_label(asset.substr(std::min(asset.size() - 1, group.size() + 1))));
            ImGui::EndMenu();
        }
    }
}

/**
 * @brief _add_asset adds an object of the library in a position (nullptr: in a free place, where the camera looks).
 */
void MujocoGui::_add_asset(const mjvCamera& cam, const std::string& asset, const mjtNum* pos)
{
    SceneEdit edit;
    edit.action = SceneEdit::Action::ADD_ASSET;
    const bool is_floor = asset.rfind(FLOOR_PREFIX, 0) == 0;
    edit.type = is_floor ? mjOBJ_GEOM : mjOBJ_BODY;
    edit.asset = asset;
    edit.name = is_floor ? "floor" : asset.rfind(ENVIRONMENT_PREFIX, 0) == 0 ? asset.substr(ENVIRONMENT_PREFIX.size()) : asset;
    mju_copy3(edit.pos, pos ? pos : cam.lookat);
    edit.has_pose = pos != nullptr;
    if (pos)  // it is dropped there
    {
        mju_copy3(edit.low, library_drag_.low);
        mju_copy3(edit.high, library_drag_.high);
    }
    _request_edit(edit);
}

/**
 * @brief _add_library_item adds what an image of the Library panel shows: an asset, or a model in a free place.
 * @param file The variant of the model (empty: the first one)
 * @param pos Its position (nullptr: a free place)
 */
void MujocoGui::_add_library_item(const mjvCamera& cam, const LibraryItem& item, const std::string& file, const mjtNum* pos)
{
    if (item.folder.empty() && !item.robot)
    {
        _add_asset(cam, item.object, pos);
        return;
    }
    SceneEdit edit;
    edit.action = SceneEdit::Action::ADD_MODEL;
    edit.type = mjOBJ_BODY;
    if (item.robot)
    {
        // generic_manipulator, for Generic manipulator
        edit.robot = item.robot;
        edit.name = lower_case(item.label);
        std::replace(edit.name.begin(), edit.name.end(), ' ', '_');
    }
    else
    {
        edit.file = file.empty() ? item.object : file;
        edit.name = name_of_model(edit.file);
    }
    mju_copy3(edit.pos, pos ? pos : cam.lookat);
    edit.has_pose = pos != nullptr;
    if (pos)  // it is dropped there
    {
        mju_copy3(edit.low, library_drag_.low);
        mju_copy3(edit.high, library_drag_.high);
    }
    _request_edit(edit);
}

void MujocoGui::_select(const mjModel* m, const int& type, const int& id)
{
    object_ = Object();
    selected_measurement_.clear();
    selected_caption_ = CaptionId();
    selected_body_ = type == mjOBJ_BODY || type == mjOBJ_JOINT ? object_body(m, type, id) : -1;
    if (type != mjOBJ_BODY)
    {
        const char* name = mj_id2name(m, type, id);
        object_ = {type, id, name ? name : ""};
    }
    if (filter_[0])
        reveal_after_search_ = true;
}

/**
 * @brief _update_object finds the selected object again in the model, which can be other than in the last frame (the
 *        scene was edited).
 */
void MujocoGui::_update_object(const mjModel* m)
{
    if (object_.id < 0)
        return;
    if (!object_.name.empty())
    {
        const char* name = object_.id < object_count(m, object_.type) ? mj_id2name(m, object_.type, object_.id) : nullptr;
        if (!name || object_.name != name)
            object_.id = mj_name2id(m, object_.type, object_.name.c_str());
    }
    if (object_.id < 0 || object_.id >= object_count(m, object_.type))
        object_ = Object();
}

// Draw behind the node so that selection and hover keep their colors, also in deep branches.
void MujocoGui::_scene_row()
{
    // Siblings share a background. Search results form a flat list instead.
    const ImGuiWindow* window = ImGui::GetCurrentWindow();
    const int stripe = filter_[0] ? search_row_++ : window->DC.TreeDepth;
    if (stripe % 2 == 0)
        return;
    const ImRect& area = window->InnerRect;
    const float top = ImGui::GetCursorScreenPos().y - std::floor(0.5f * ImGui::GetStyle().ItemSpacing.y);
    const float bottom = top + ImGui::GetTextLineHeightWithSpacing();
    if (bottom > area.Min.y && top < area.Max.y)
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(area.Min.x, top), ImVec2(area.Max.x, bottom),
                                                  ImGui::GetColorU32(ImGuiCol_TableRowBgAlt));
}

int MujocoGui::take_local_view()
{
    return std::exchange(local_view_, -1);
}

int MujocoGui::take_scene_eye(SceneEyeAction& action)
{
    action = scene_eye_action_;
    return std::exchange(scene_eye_, -1);
}

bool MujocoGui::_scene_node(const Frame& frame, const int& type, const int& id, const bool& has_children,
                            const bool& open, const char* root)
{
    const mjModel* m = frame.m;
    const bool selected = type == mjOBJ_BODY ? selected_body_ == id && object_.id < 0
                                             : object_.type == type && object_.id == id;
    ImGuiTreeNodeFlags flags = ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_OpenOnDoubleClick
                               | ImGuiTreeNodeFlags_SpanAvailWidth;
    // A model's guide spans its whole visible subtree, even when the base has only one joint below it.
    if (has_children && type == mjOBJ_BODY && id > 0 && m->body_parentid[id] == 0)
        flags |= ImGuiTreeNodeFlags_DrawLinesFull;
    if (!has_children)
        flags |= ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen;
    if (open)
        flags |= ImGuiTreeNodeFlags_DefaultOpen;
    if (selected)
        flags |= ImGuiTreeNodeFlags_Selected;

    ImGui::PushID(type);
    // The label leaves the place of the icon with spaces
    const float icon = 0.85f * ImGui::GetFontSize();
    const int spaces = static_cast<int>(std::ceil((icon + 0.35f * ImGui::GetFontSize()) / ImGui::CalcTextSize(" ").x));
    const std::string label = type == mjOBJ_BODY ? body_label(m, id)
                                                 : object_label(m, static_cast<mjtObj>(type), id, object_kind(type));
    const char* shown = scene_label(label, root);
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    _scene_row();
    // Keep the eye outside the tree item's hit area, even when the name scrolls under it.
    const bool eye = type == mjOBJ_BODY && id > 0;
    const bool hidden_body = eye && is_hidden(frame.hidden_bodies, id);
    const float height = ImGui::GetTextLineHeight();
    const float eye_width = eye ? ICON_BUTTON_WIDTH * height : 0;
    const ImRect area = ImGui::GetCurrentWindow()->InnerRect;
    const float right = area.Max.x - eye_width;
    if (eye)
        ImGui::PushClipRect(area.Min, ImVec2(right, area.Max.y), true);
    if (hidden_body)
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    const bool is_open = ImGui::TreeNodeEx(reinterpret_cast<void*>(static_cast<intptr_t>(id)), flags, "%*s%s", spaces, "",
                                           shown);
    if (hidden_body)
        ImGui::PopStyleColor();
    if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen())
        _select(m, type, id);
    if (selected && reveal_selection_)
    {
        // Deep in the tree, its name can be out of the panel
        ImGui::SetScrollHereY(0.5f);
        const float end = corner.x + ImGui::GetTreeNodeToLabelSpacing() + ImGui::CalcTextSize(shown).x + 2 * icon;
        // The vertical scroll bar can appear in the next frame, if nodes were opened
        const float hidden = end + ImGui::GetStyle().ScrollbarSize - right;
        ImGui::SetScrollX(std::max(0.0f, ImGui::GetScrollX() + hidden));
    }
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip))
    {
        const char* joint = type != mjOBJ_JOINT ? "" : m->jnt_type[id] == mjJNT_HINGE ? "Hinge "
                                                     : m->jnt_type[id] == mjJNT_SLIDE ? "Slide " : "Ball ";
        std::string kind = std::string(joint) + object_kind(type);
        kind[0] = static_cast<char>(std::toupper(kind[0]));
        if (shown != label.c_str())
            kind += "\n" + label;
        ImGui::SetTooltip("%s", kind.c_str());
    }
    draw_object_icon(ImGui::GetWindowDrawList(), m, type, id, corner + ImVec2(ImGui::GetTreeNodeToLabelSpacing(),
                                                  0.5f * (ImGui::GetTextLineHeight() - icon)), icon);
    // A site, a camera or a light added in the GUI can be dropped on a body, or on the joint that moves it
    const bool added = _was_added(m, type, id), can_edit = type == mjOBJ_GEOM && _can_edit_geometry(m, id);
    if (added && type == mjOBJ_BODY && ImGui::BeginDragDropSource())
    {
        const std::string name = mj_id2name(m, mjOBJ_BODY, id);
        ImGui::SetDragDropPayload("DQ_BODY", name.c_str(), name.size() + 1);
        ImGui::Text("Move %s to another body", name.c_str());
        ImGui::EndDragDropSource();
    }
    if (added && type != mjOBJ_BODY && type != mjOBJ_GEOM && type != mjOBJ_JOINT && ImGui::BeginDragDropSource())
    {
        ImGui::SetDragDropPayload(type == mjOBJ_CAMERA ? "DQ_CAMERA" : type == mjOBJ_LIGHT ? "DQ_LIGHT" : "DQ_SITE", label.c_str(), label.size() + 1);
        ImGui::Text("Move %s to a body or a joint", label.c_str());
        ImGui::EndDragDropSource();
    }
    const int body = type == mjOBJ_BODY || type == mjOBJ_JOINT ? object_body(m, type, id) : -1;
    const char* body_name = body >= 0 ? mj_id2name(m, mjOBJ_BODY, body) : nullptr;
    if (body_name && ImGui::BeginDragDropTarget())
    {
        for (const auto& [id, dropped_type] : {std::make_pair("DQ_SITE", mjOBJ_SITE), std::make_pair("DQ_CAMERA", mjOBJ_CAMERA),
                                              std::make_pair("DQ_LIGHT", mjOBJ_LIGHT)})
            if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(id))
            {
                SceneEdit edit;
                edit.action = SceneEdit::Action::SET_PARENT;
                edit.type = dropped_type;
                edit.name = static_cast<const char*>(payload->Data);
                edit.parent = body_name;
                _request_edit(edit);
            }
        // A body, with everything on it, but not on itself, nor on what it carries
        if (const ImGuiPayload* dragged = ImGui::GetDragDropPayload(); dragged && dragged->IsDataType("DQ_BODY"))
            if (const int moved = mj_name2id(m, mjOBJ_BODY, static_cast<const char*>(dragged->Data));
                moved > 0 && !is_on(m, body, moved) && m->body_parentid[moved] != body && ImGui::AcceptDragDropPayload("DQ_BODY"))
                _move_to_body(m, moved, body);
        ImGui::EndDragDropTarget();
    }

    const bool plots = (type == mjOBJ_JOINT && has_single_dof(m, id)) || type == mjOBJ_SENSOR;
    const char* camera = type == mjOBJ_CAMERA ? mj_id2name(m, mjOBJ_CAMERA, id) : nullptr;
    ImGui::PushID(id);  // each node has its own menu: otherwise, those of the other cameras of the body, etc., open with it
    if ((body_name || plots || camera || added || can_edit) && ImGui::BeginPopupContextItem("##menu"))
    {
        if (body_name && type == mjOBJ_BODY && body > 0 && begin_add_menu(AddIcon::HINGE, mjOBJ_JOINT, "Add a joint"))
        {
            _add_joint_menu(m, body);
            _help_item(Simulator::HELP::JOINT);
            ImGui::EndMenu();
        }
        if (body_name && type == mjOBJ_BODY && body > 0 && begin_add_menu(AddIcon::CAPSULE, mjOBJ_GEOM, "Add a geometry"))
        {
            _add_geometry_menu(m, body);
            _help_item(Simulator::HELP::GEOMETRY);
            ImGui::EndMenu();
        }
        if (body_name && type == mjOBJ_BODY && body > 0 && begin_add_menu(AddIcon::CONNECTION, mjOBJ_JOINT, "Add a connection"))
        {
            _add_connection_menu(m, body);
            _help_item(Simulator::HELP::CONNECTION);
            ImGui::EndMenu();
        }
        if (type == mjOBJ_JOINT && plots && mj_id2name(m, mjOBJ_JOINT, id) && begin_add_menu(AddIcon::MOTOR, mjOBJ_ACTUATOR, "Add an actuator"))
        {
            _add_actuator_menu(m, id);
            _help_item(Simulator::HELP::ACTUATOR);
            ImGui::EndMenu();
        }
        if (body_name && begin_add_menu(AddIcon::SITE, mjOBJ_SITE, "Add a site"))
        {
            _add_site_menu(m, frame.cam, body);
            _help_item(Simulator::HELP::SITE);
            ImGui::EndMenu();
        }
        if (body_name && begin_add_menu(AddIcon::SENSOR, mjOBJ_SENSOR, "Add a sensor"))
        {
            _add_sensor_menu(frame, body);
            _help_item(Simulator::HELP::SENSOR);
            ImGui::EndMenu();
        }
        if (body_name && begin_add_menu(AddIcon::LIGHT, mjOBJ_LIGHT, "Add a light"))
        {
            _add_light_menu(frame, body);
            _help_item(Simulator::HELP::LIGHT);
            ImGui::EndMenu();
        }
        if (((type == mjOBJ_BODY && id > 0) || type == mjOBJ_SITE) && mj_id2name(m, type, id))
        {
            if (add_item(AddIcon::CALLOUT, mjOBJ_UNKNOWN, "Add a callout"))
                _add_callout(frame, type, id);
            ImGui::SetItemTooltip("A text on the screen, with a line that follows it");
        }
        if (type == mjOBJ_JOINT && plots)
            _joint_plot_menu(m, id);
        if (type == mjOBJ_SENSOR && ImGui::MenuItem("Plot"))
            add_plot(m, PlotSource::Kind::SENSOR, id);
        if (camera && ImGui::MenuItem("Show its images"))
            show_camera_window(camera, true);
        if (_can_duplicate(m, type, id) && ImGui::MenuItem("Duplicate", "Ctrl+D"))
        {
            _select(m, type, id);
            _duplicate_selection(m);
        }
        if (body_name && type == mjOBJ_BODY && body > 0 && m->body_parentid[body] == 0 && ImGui::MenuItem("Save only this as..."))
            _save_robot(m, body);
        if ((added || can_edit) && ImGui::MenuItem("Delete", "Del"))
        {
            _select(m, type, id);
            _remove_selection(m);
        }
        ImGui::EndPopup();
    }
    ImGui::PopID();
    const char* kind = type != mjOBJ_BODY || id == 0 ? nullptr
                       : has_free_joint(m, id) ? "free"
                       : m->body_mocapid[id] >= 0 ? "kinematic"
                       : m->body_weldid[id] == 0 ? "fixed" : nullptr;
    if (kind)
    {
        // Reserve only the space needed after a long name. Short names share a right-aligned column.
        ImGui::SameLine();
        const float size = 0.85f * height;
        const ImVec2 text = ImGui::GetFont()->CalcTextSizeA(size, FLT_MAX, 0, kind);
        const float width = std::ceil(text.x + 0.7f * height);
        const ImVec2 a(std::floor(std::max(ImGui::GetCursorScreenPos().x, right - 0.25f * height - width)), corner.y);
        ImGui::Dummy(ImVec2(width, height));
        if (ImGui::IsRectVisible(a, a + ImVec2(width, height)))
        {
            ImDrawList* draw = ImGui::GetWindowDrawList();
            draw->AddRectFilled(a, a + ImVec2(width, height), ImGui::GetColorU32(ImGuiCol_Text, 0.09f), 0.25f * height);
            draw->AddText(ImGui::GetFont(), size, a + (ImVec2(width, height) - text) * 0.5f,
                          ImGui::GetColorU32(ImGuiCol_Text, selected ? 1.0f : 0.75f), kind);
        }
    }
    if (eye)
    {
        ImGui::PopClipRect();
        ImGui::SameLine(0, 0);
        ImGui::Dummy(ImVec2(eye_width, height));  // scroll far enough to read the whole name and tag
        if (corner.y + height > area.Min.y && corner.y < area.Max.y)
        {
            const SceneEye state = frame.scene_eyes.empty() ? SceneEye{} : frame.scene_eyes[id];
            const bool base = m->body_parentid[id] == 0;
            const bool branch = !base && (mujoco_stage::has_children(m, id) || state.branch);
            ImGui::SameLine(0, 0);
            ImGui::SetCursorScreenPos(ImVec2(right, corner.y));
            ImGui::PushID(id);
            const bool dimmed = hidden_body && (!state.closed() || state.isolated);
            if (dimmed)
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            const Icon icon = state.closed() && !state.isolated ? Icon::EYE_CLOSED : Icon::EYE;
            if (icon_button("##eye", icon, nullptr, true, state.isolated, height / ImGui::GetFrameHeight()))
                scene_eye_ = id;
            if (ImGui::IsItemActivated())
            {
                const ImGuiIO& io = ImGui::GetIO();
                scene_eye_action_ = io.KeyAlt ? SceneEyeAction::ISOLATE
                                  : branch && io.KeyShift ? SceneEyeAction::BRANCH : SceneEyeAction::BODY;
            }
            if (dimmed)
                ImGui::PopStyleColor();
            if (ImGui::IsItemHovered())
            {
                const char* action = base ? (state.branch ? "Show this model" : "Hide this model")
                                          : (state.body ? "Show this body" : "Hide only this body");
                const char* shortcut = !branch ? "" : state.branch ? "\nShift + click: Show this branch"
                                                                    : "\nShift + click: Hide this branch";
                const char* isolate = state.isolated ? "Restore the previous view" : base ? "Isolate this model" : "Isolate this body";
                const char* reason = state.outside_local ? "Outside Local View"
                                   : state.outside ? "Hidden by isolation"
                                   : state.inherited && !state.isolated ? "Hidden by a parent branch"
                                   : hidden_body && !state.hidden() ? "Its layer is hidden"
                                   : "Physics and cameras are unchanged.";
                ImGui::SetTooltip("%s%s\nAlt + click: %s\n%s\nH: Hide selection    Shift+H: Isolate selection\nAlt+H: Reset Scene visibility",
                                  action, shortcut, isolate, reason);
            }
            ImGui::PopID();
        }
    }
    ImGui::PopID();
    return is_open && has_children;
}

/**
 * @brief _scene_tree draws the kinematic tree, from the world. MuJoCo's joints belong to the body that they move, but here
 *        they are between it and its parent, as in CoppeliaSim: parent > joint > body.
 */
void MujocoGui::_scene_tree(const Frame& frame)
{
    const mjModel* m = frame.m;
    // Those of the world, e.g., the floor, have no body that shows them: they are always in the tree
    auto is_geom_shown = [&](const int& g) { return show_tree_geoms_ || m->geom_bodyid[g] == 0; };
    // What is on each body, and the sensors of each object
    struct Children { std::vector<int> bodies, sites, cameras, lights, geoms; };
    scene_expansion_.resize(m->nbody);
    std::vector<Children> children(m->nbody);
    for (int b = 1; b < m->nbody; b++)
        children[m->body_parentid[b]].bodies.push_back(b);
    for (int i = 0; i < m->nsite && show_tree_sites_; i++)
        children[m->site_bodyid[i]].sites.push_back(i);
    for (int i = 0; i < m->ncam && show_tree_cameras_; i++)
        children[m->cam_bodyid[i]].cameras.push_back(i);
    for (int i = 0; i < m->nlight && show_tree_lights_; i++)
        children[m->light_bodyid[i]].lights.push_back(i);
    for (int i = 0; i < m->ngeom; i++)
        if (is_geom_shown(i))
            children[m->geom_bodyid[i]].geoms.push_back(i);
    // A sensor is on its object if it is shown, or else on its body, or in the world (e.g., a clock)
    auto is_shown = [&](const int& type, const int& id) {
        return (type == mjOBJ_JOINT && show_tree_joints_) || (type == mjOBJ_SITE && show_tree_sites_)
               || (type == mjOBJ_CAMERA && show_tree_cameras_) || (type == mjOBJ_GEOM && is_geom_shown(id));
    };
    auto sensor_parent = [&](const int& sensor) {
        const int type = m->sensor_objtype[sensor], id = m->sensor_objid[sensor];
        return id >= 0 && is_shown(type, id) ? std::make_pair(type, id)
                                         : std::make_pair(static_cast<int>(mjOBJ_BODY),
                                                          std::max(0, object_body(m, mjOBJ_SENSOR, sensor)));
    };
    std::map<std::pair<int, int>, std::vector<int>> sensors;
    for (int i = 0; i < m->nsensor && show_tree_sensors_; i++)
        sensors[sensor_parent(i)].push_back(i);

    // To show the selection, the nodes above it are opened
    std::set<std::pair<int, int>> above;
    if (reveal_selection_ && (selected_body_ >= 0 || object_.id >= 0))
    {
        int b = object_.id >= 0 ? object_body(m, object_.type, object_.id) : selected_body_;
        if (object_.type == mjOBJ_SENSOR)
            above.insert(sensor_parent(object_.id));
        if (object_.id >= 0 && object_.type != mjOBJ_JOINT)
            above.insert({mjOBJ_BODY, b});
        for (; b > 0; b = m->body_parentid[b])
        {
            for (int j = m->body_jntadr[b]; j >= 0 && j < m->body_jntadr[b] + m->body_jntnum[b]; j++)
                above.insert({mjOBJ_JOINT, j});
            above.insert({mjOBJ_BODY, m->body_parentid[b]});
        }
    }
    const char* root = nullptr;
    auto node = [&](const int& type, const int& id, const bool& has_children, const bool& open) {
        if (above.count({type, id}))
            ImGui::SetNextItemOpen(true);
        return _scene_node(frame, type, id, has_children, open, root);
    };
    auto draw_sensors = [&](const int& type, const int& id) {
        const auto list = sensors.find({type, id});
        if (list != sensors.end())
            for (const int& i : list->second)
                node(mjOBJ_SENSOR, i, false, false);
    };
    auto draw_objects = [&](const int& type, const std::vector<int>& ids) {
        for (const int& id : ids)
            if (node(type, id, sensors.count({type, id}) > 0, false))
            {
                draw_sensors(type, id);
                ImGui::TreePop();
            }
    };
    std::function<void(int)> draw_body;
    // The joint j of a body, and then the next one, and at the end the body
    std::function<void(int, int)> draw_joint = [&](const int& b, const int& j) {
        if (j < 0 || j >= m->body_jntadr[b] + m->body_jntnum[b] || !show_tree_joints_ || m->jnt_type[j] == mjJNT_FREE)
            draw_body(b);
        else if (node(mjOBJ_JOINT, j, true, true))
        {
            draw_sensors(mjOBJ_JOINT, j);
            draw_joint(b, j + 1);
            ImGui::TreePop();
        }
    };
    draw_body = [&](const int& b) {
        const Children& c = children[b];
        const bool has_children = !c.bodies.empty() || !c.sites.empty() || !c.cameras.empty() || !c.lights.empty()
                                  || !c.geoms.empty() || sensors.count({mjOBJ_BODY, b}) > 0;
        const bool open = node(mjOBJ_BODY, b, has_children, b == 0 || m->body_parentid[b] == 0);
        scene_expansion_.set(b, open);
        if (!open)
            return;
        if (b > 0 && m->body_parentid[b] == 0)
            root = mj_id2name(m, mjOBJ_BODY, b);
        draw_objects(mjOBJ_GEOM, c.geoms);
        draw_objects(mjOBJ_SITE, c.sites);
        draw_objects(mjOBJ_CAMERA, c.cameras);
        draw_objects(mjOBJ_LIGHT, c.lights);
        draw_sensors(mjOBJ_BODY, b);
        for (const int& child : c.bodies)
            draw_joint(child, m->body_jntadr[child]);
        if (b > 0 && m->body_parentid[b] == 0)
            root = nullptr;
        ImGui::TreePop();
    };
    draw_body(0);
}

void MujocoGui::_scene_panel(const Frame& frame)
{
    if (!show_scene_)
        return;
    if (ImGui::Begin("Scene", &show_scene_))
    {
        const mjModel* m = frame.m;
        const float button = ImGui::CalcTextSize("Show").x + 2 * ImGui::GetStyle().FramePadding.x;
        ImGui::SetNextItemWidth(-button - ImGui::GetStyle().ItemSpacing.x);
        ImGui::InputTextWithHint("##filter", "Search", filter_, sizeof(filter_));
        ImGui::SameLine();
        if (ImGui::Button("Show"))
            ImGui::OpenPopup("##show");
        ImGui::SetItemTooltip("What is shown, besides the bodies");
        if (ImGui::BeginPopup("##show"))
        {
            ImGui::Checkbox("Joints", &show_tree_joints_);
            ImGui::Checkbox("Sites", &show_tree_sites_);
            ImGui::Checkbox("Cameras", &show_tree_cameras_);
            ImGui::Checkbox("Lights", &show_tree_lights_);
            ImGui::Checkbox("Sensors", &show_tree_sensors_);
            ImGui::Checkbox("Geometries", &show_tree_geoms_);
            ImGui::SetItemTooltip("Those of the bodies. Those of the world, e.g., the floor, are always shown");
            ImGui::Checkbox("Measurements", &show_tree_measurements_);
            ImGui::SetItemTooltip("The distances of the ruler (M), and of the program");
            ImGui::Checkbox("Callouts and texts", &show_tree_captions_);
            ImGui::EndPopup();
        }

        // Deep trees can be wider than the panel
        if (ImGui::BeginChild("##objects", ImVec2(0, 0), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar))
        {
            if (filter_[0])
            {
                // Search: a flat list of the matching objects
                search_row_ = 0;
                const std::pair<int, bool> kinds[] = {
                    {mjOBJ_BODY, true}, {mjOBJ_JOINT, show_tree_joints_}, {mjOBJ_SITE, show_tree_sites_},
                    {mjOBJ_CAMERA, show_tree_cameras_}, {mjOBJ_LIGHT, show_tree_lights_},
                    {mjOBJ_SENSOR, show_tree_sensors_}, {mjOBJ_GEOM, true}};
                for (const auto& [type, shown] : kinds)
                    for (int i = 0; shown && i < object_count(m, type); i++)
                    {
                        const std::string label = type == mjOBJ_BODY ? body_label(m, i)
                            : object_label(m, static_cast<mjtObj>(type), i, object_kind(type));
                        if (contains_case_insensitive(label, filter_) && (type != mjOBJ_JOINT || m->jnt_type[i] != mjJNT_FREE)
                            && (type != mjOBJ_GEOM || show_tree_geoms_ || m->geom_bodyid[i] == 0))
                            _scene_node(frame, type, i, false, false);
                    }
                _measurement_nodes(frame);
                _caption_nodes(frame);
            }
            else
            {
                if (reveal_after_search_)
                    reveal_selection_ = true;
                reveal_after_search_ = false;
                ImGui::PushStyleVar(ImGuiStyleVar_IndentSpacing, 0.8f * ImGui::GetFontSize());
                _scene_tree(frame);
                _measurement_nodes(frame);
                _caption_nodes(frame);
                ImGui::PopStyleVar();
            }
            reveal_selection_ = false;
        }
        ImGui::EndChild();
    }
    ImGui::End();
}

void MujocoGui::_properties_panel(const Frame& frame)
{
    // An edit of the pose ends when its body is no longer shown (Escape, another body, the panel
    // closed): the body is released
    if (transform_holding_ && (transform_type_ != mjOBJ_BODY || selected_body_ != transform_body_ || object_.id >= 0 || !show_properties_))
    {
        gizmo_.end = true;
        gizmo_.body = transform_body_;
        transform_holding_ = false;
        transform_editing_ = false;
    }
    if (!show_properties_)
        return;
    if (ImGui::Begin("Properties", &show_properties_))
    {
        const mjModel* m = frame.m;
        const int b = selected_body_;
        if (object_.id >= 0)
        {
            _object_properties(frame);
            ImGui::End();
            return;
        }
        const auto measurement = std::find_if(frame.measurements.begin(), frame.measurements.end(), [this](const Measurement& x) {
            return x.name == selected_measurement_; });
        if (measurement != frame.measurements.end())
        {
            _measurement_properties(frame, *measurement);
            ImGui::End();
            return;
        }
        const auto caption = std::find_if(frame.captions.begin(), frame.captions.end(), [this](const Caption& x) { return x.id == selected_caption_; });
        if (caption != frame.captions.end())
        {
            _caption_properties(frame, *caption);
            ImGui::End();
            return;
        }
        if (b < 0 || 3 * b + 2 >= static_cast<int>(frame.state.xpos.size()))
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            ImGui::TextWrapped("Select an object in the Scene panel.");
            ImGui::PopStyleColor();
            ImGui::End();
            return;
        }

        ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.2f);
        ImGui::TextUnformatted(body_label(m, b).c_str());
        ImGui::PopFont();
        ImGui::TextDisabled("Body %d", b);
        if (b > 0)
        {
            ImGui::SameLine();
            ImGui::TextDisabled("  Parent: %s", body_label(m, m->body_parentid[b]).c_str());
        }
        ImGui::Spacing();
        if (b > 0)
            _element_layer(frame.layers, Simulator::LAYER_ELEMENT::BODY, mj_id2name(m, mjOBJ_BODY, b));

        if (property_header("Pose"))
            _pose_section(frame, b);

        if ((_was_added(m, mjOBJ_BODY, b) || _can_duplicate(m, mjOBJ_BODY, b))
            && property_header("Object"))
            _object_section(m, b);

        if (_can_set_material(m, mjOBJ_BODY, b) && property_header("Material"))
        {
            if (!(is_object(m, b) && _was_added(m, mjOBJ_BODY, b)))  // it is with its shape
                _color_rows(m, mjOBJ_BODY, b);
            _texture_rows(m, mjOBJ_BODY, b);
            _material_section(frame, mjOBJ_BODY, b);
        }

        // The floor, etc., which are not selected with a click, or the shapes of a link
        if (((b == 0 && is_editor_ && m->body_geomnum[0] > 0) || (m->body_geomnum[b] > 1 && _was_added(m, mjOBJ_BODY, b)))
            && property_header("Geometries"))
            for (int g = m->body_geomadr[b]; g < m->body_geomadr[b] + m->body_geomnum[b]; g++)
            {
                ImGui::PushID(g);
                if (ImGui::TextLink(object_label(m, mjOBJ_GEOM, g, "geometry").c_str()))
                {
                    _select(m, mjOBJ_GEOM, g);
                    reveal_selection_ = true;
                }
                ImGui::PopID();
            }

        for (const Harness& harness : frame.harnesses)
            if (harness.body == b && property_header("Harness"))
                _harness_section(harness);

        if (b > 0 && property_header("Trails"))
            _trails_section(frame, b);

        for (int i = 0; i < m->ncam; i++)
        {
            const char* name = mj_id2name(m, mjOBJ_CAMERA, i);
            if (m->cam_bodyid[i] != b || !name)
                continue;
            const auto window = camera_windows_.find(name);
            bool open = window != camera_windows_.end() && window->second.open;
            if (ImGui::Checkbox((std::string("Camera window: ") + name).c_str(), &open))
                show_camera_window(name, open);
        }

        if (property_header("Body"))
        {
            const char* kind = b == 0 ? "world" : has_free_joint(m, b) ? "free (floating base)"
                                                : m->body_mocapid[b] >= 0 ? "kinematic" : "fixed or jointed";
            if (ImGui::BeginTable("##body", 2, ImGuiTableFlags_SizingStretchProp))
            {
                auto row = [](const char* name, const char* format, auto... values) {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::TextDisabled("%s", name);
                    ImGui::TableNextColumn();
                    ImGui::Text(format, values...);
                };
                row("Type", "%s", kind);
                row("Mass", "%.4g kg", m->body_mass[b]);
                row("Subtree mass", "%.4g kg", m->body_subtreemass[b]);
                row("Geoms", "%d", m->body_geomnum[b]);
                row("Joints", "%d", m->body_jntnum[b]);
                ImGui::EndTable();
            }
            if (b > 0)
            {
                const char* name = mj_id2name(m, mjOBJ_BODY, b);
                const bool followed = frame.cam.type == mjCAMERA_TRACKING && frame.cam.trackbodyid == b;
                ImGui::BeginDisabled(!name);
                if (property_button(followed ? "Stop following" : "Follow with the camera"))
                    _call([name = std::string(followed ? "" : name)](Simulator& sim) { sim.set_camera_tracking(name); });
                ImGui::EndDisabled();
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
                switch (movable(m, b))
                {
                case Movable::FREE:      ImGui::TextWrapped("Gizmo (W, R): places the body."); break;
                case Movable::KINEMATIC: ImGui::TextWrapped("Gizmo (W, R): moves the kinematic body."); break;
                case Movable::FIXED:     ImGui::TextWrapped("Gizmo (W, R): moves the body and its children."); break;
                case Movable::LINK:
                    ImGui::TextWrapped("%s", _can_move_body(m, b)     ? "Gizmo (W, R): moves the link on the body that carries it, with its joints and its children."
                                             : m->body_jntnum[b] > 0 ? "Moved by its joints: no gizmo."
                                                                     : "Fixed to the body that carries it: no gizmo.");
                    break;
                case Movable::NONE: break;
                }
                if (_can_move_body(m, b))
                    ImGui::TextWrapped("Pose: drag a value, or double-click it to type one.");
                ImGui::TextWrapped("Ctrl + drag in the 3D view: left rotates the body, right moves it "
                                   "(Shift: horizontally).");
                ImGui::PopStyleColor();
            }
        }
    }
    ImGui::End();

    // The edit of the pose ended: the body is released
    if (transform_holding_ && !transform_editing_)
    {
        gizmo_.end = true;
        gizmo_.body = transform_body_;
        transform_holding_ = false;
        transform_editing_ = false;
    }
}

/**
 * @brief _object_properties shows the properties of the selected object, which is not a body.
 */
void MujocoGui::_object_properties(const Frame& frame)
{
    const mjModel* m = frame.m;
    const State& s = frame.state;
    const int type = object_.type, i = object_.id;

    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.2f);
    ImGui::TextUnformatted(object_label(m, static_cast<mjtObj>(type), i, object_kind(type)).c_str());
    ImGui::PopFont();
    std::string kind = object_kind(type);
    kind[0] = static_cast<char>(std::toupper(kind[0]));
    ImGui::TextDisabled("%s %d", kind.c_str(), i);
    ImGui::Spacing();

    auto row = [](const char* name, const char* format, auto... values) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", name);
        ImGui::TableNextColumn();
        ImGui::Text(format, values...);
    };
    // The body of the object, to select it
    auto body_row = [&](const char* name, const int& body) {
        if (body < 0)
            return;
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", name);
        ImGui::TableNextColumn();
        if (ImGui::TextLink(body_label(m, body).c_str()))
        {
            _select(m, mjOBJ_BODY, body);
            reveal_selection_ = true;
        }
    };
    const ImGuiTableFlags flags = ImGuiTableFlags_SizingStretchProp;
    if (type == mjOBJ_JOINT)
    {
        const int j = i, qadr = m->jnt_qposadr[j], dof = m->jnt_dofadr[j];
        const bool hinge = m->jnt_type[j] == mjJNT_HINGE;
        const char* unit = hinge ? "rad" : "m";
        const bool editable = _was_added(m, mjOBJ_JOINT, j);
        if (editable)
            _name_field(mjOBJ_JOINT, mj_id2name(m, mjOBJ_JOINT, j), "");
        if (ImGui::BeginTable("##joint", 2, flags))
        {
            row("Type", "%s", hinge ? "hinge" : m->jnt_type[j] == mjJNT_SLIDE ? "slide" : "ball");
            body_row("Moves", m->jnt_bodyid[j]);
            if (has_single_dof(m, j) && qadr < static_cast<int>(s.qpos.size()) && dof < static_cast<int>(s.qvel.size()))
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::AlignTextToFramePadding();
                ImGui::TextDisabled("Position (%s)", unit);
                ImGui::SetItemTooltip("The exact one of the simulation (qpos): it needs no sensor.\nDrag its value to move the joint");
                ImGui::TableNextColumn();
                _joint_slider(m, j, s.qpos[qadr]);
                row("Velocity", "%.4f %s/s", s.qvel[dof], unit);
                ImGui::SetItemTooltip("The exact one of the simulation (qvel): it needs no sensor");
                if (editable)
                    ;  // below
                else if (m->jnt_limited[j])
                    row("Limits", "[%.4f, %.4f] %s", m->jnt_range[2 * j], m->jnt_range[2 * j + 1], unit);
                else
                    row("Limits", "%s", "none");
                if (!editable)
                    row("Axis", "%.3g  %.3g  %.3g", m->jnt_axis[3 * j], m->jnt_axis[3 * j + 1], m->jnt_axis[3 * j + 2]);
            }
            if (!editable)
            {
                row("Damping", "%.4g", m->dof_damping[dof]);
                row("Friction", "%.4g", m->dof_frictionloss[dof]);
                row("Armature", "%.4g", m->dof_armature[dof]);
            }
            for (int a = 0; a < m->nu; a++)
                if ((m->actuator_trntype[a] == mjTRN_JOINT || m->actuator_trntype[a] == mjTRN_JOINTINPARENT)
                    && m->actuator_trnid[2 * a] == j && !editable)
                    row("Actuator", "%s", object_label(m, mjOBJ_ACTUATOR, a, "actuator").c_str());
            ImGui::EndTable();
        }
        if (has_single_dof(m, j))
        {
            if (property_button("Plot"))
                ImGui::OpenPopup("##plot");
            ImGui::SetItemTooltip("Draw the position, the velocity or the actuator force of this joint over time.\n"
                                  "Click: choose which one, for the Plots panel");
            if (ImGui::BeginPopup("##plot"))
            {
                _joint_plot_menu(m, j);
                ImGui::EndPopup();
            }
        }
        if (editable)
            _joint_section(m, j);
        _sensors_section(m, s, mjOBJ_JOINT, j);
    }
    else if (type == mjOBJ_SITE || type == mjOBJ_CAMERA || type == mjOBJ_LIGHT)
        _site_properties(frame, type, i);
    else if (type == mjOBJ_SENSOR)
    {
        if (ImGui::BeginTable("##sensor", 2, flags))
        {
            body_row("On", object_body(m, mjOBJ_SENSOR, i));
            const int adr = m->sensor_adr[i], dim = m->sensor_dim[i];
            for (int k = 0; k < dim && adr + dim <= static_cast<int>(s.sensordata.size()); k++)
                row(k == 0 ? "Values" : "", "%.5g", s.sensordata[adr + k]);
            ImGui::EndTable();
        }
        if (property_button("Plot"))
            add_plot(m, PlotSource::Kind::SENSOR, i);
        ImGui::SetItemTooltip("Draw what this sensor measures over time, in the Plots panel");
    }
    else if (type == mjOBJ_GEOM)
    {
        static const char* const shapes[] = {"plane", "terrain", "sphere", "capsule", "ellipsoid", "cylinder", "box", "mesh"};
        if (ImGui::BeginTable("##geom", 2, flags))
        {
            const int shape = m->geom_type[i];
            body_row("On", m->geom_bodyid[i]);
            if (!_can_edit_geometry(m, i) || shape == mjGEOM_MESH)  // below
                row("Shape", "%s", shape >= 0 && shape < IM_ARRAYSIZE(shapes) ? shapes[shape] : "other");
            row("Collides", "%s", m->geom_contype[i] || m->geom_conaffinity[i] ? "yes" : "no");
            row("Friction", "%.4g", m->geom_friction[3 * i]);
            ImGui::EndTable();
        }
        if (_can_edit_geometry(m, i))
            _geometry_section(m, i);
        const bool has_color = _can_set_color(m, mjOBJ_GEOM, i), has_material = _can_set_material(m, mjOBJ_GEOM, i);
        if (has_material)
            ImGui::SeparatorText("Material");
        else if (has_color)
            ImGui::Separator();
        if (has_color)
            _color_rows(m, mjOBJ_GEOM, i);
        if (has_material)
        {
            _texture_rows(m, mjOBJ_GEOM, i);
            _material_section(frame, mjOBJ_GEOM, i);
        }
        ImGui::Spacing();
        if ((_was_added(m, mjOBJ_GEOM, i) || (_can_edit_geometry(m, i) && m->body_geomnum[m->geom_bodyid[i]] > 1)) && property_button("Delete"))
            _remove_selection(m);
    }
}

/**
 * @brief _geometry_section edits the shape of a geometry, and its pose in its body (SceneBuilder::set_geometry_shape() and
 *        set_geometry_pose()).
 */
void MujocoGui::_geometry_section(const mjModel* m, const int& geom)
{
    SceneEdit edit = _geometry_edit(m, geom);
    bool changed = false;
    const int types[] = {mjGEOM_BOX, mjGEOM_SPHERE, mjGEOM_CYLINDER, mjGEOM_CAPSULE, mjGEOM_ELLIPSOID};
    int shape = static_cast<int>(std::find(types, types + 5, edit.shape) - types);
    if (shape < 5)
    {
        ImGui::SeparatorText("Shape");
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Shape");
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
        const int old_sizes = shape_sizes(edit.shape);
        bool new_shape = ImGui::Combo("##shape", &shape, "Box\0Sphere\0Cylinder\0Capsule\0Ellipsoid\0");
        edit.shape = static_cast<mjtGeom>(types[shape]);
        const int sizes = shape_sizes(edit.shape);
        for (int k = old_sizes; k < sizes; k++)  // the sizes that the shape before did not have
            edit.size[k] = edit.size[0];
        const char* const round_labels[] = {"Radius", "Half length", ""};
        const char* const labels[] = {"Half size X", "Half size Y", "Half size Z"};
        for (int k = 0; k < sizes; k++)
        {
            new_shape |= scalar_row(sizes < 3 ? round_labels[k] : labels[k], &edit.size[k], 0.0005f, "%.4f m");
            edit.size[k] = std::max(edit.size[k], 1e-4);
        }
        edit.new_shape |= new_shape;
        changed |= new_shape;
    }
    ImGui::SeparatorText("Pose in its body");
    mjtNum pos[3], quat[4];
    mju_copy3(pos, edit.pos);
    mju_copy4(quat, edit.quat);
    if (quat[0] < 0)
        mju_scl(quat, quat, -1, 4);
    if (_pose_fields(mjOBJ_GEOM, geom, pos, quat, true, edit.pos, edit.quat))
        changed = edit.has_pose = true;
    if (changed)
    {
        draft_.edit = edit;
        draft_.changed = true;
        draft_.sent = false;
    }
}

/**
 * @brief _connection_section shows the connection of a site, which joins it to another one (SceneBuilder::add_connection()).
 */
void MujocoGui::_connection_section(const Frame& frame, const int& site)
{
    const mjModel* m = frame.m;
    const State& s = frame.state;
    for (int i = 0; i < m->neq; i++)
    {
        const char* name = mj_id2name(m, mjOBJ_EQUALITY, i);
        if (!name || m->eq_type[i] != mjEQ_CONNECT || m->eq_objtype[i] != mjOBJ_SITE || (m->eq_obj1id[i] != site && m->eq_obj2id[i] != site))
            continue;
        const int other = m->eq_obj1id[i] == site ? m->eq_obj2id[i] : m->eq_obj1id[i], body = m->site_bodyid[other];
        ImGui::PushID(i);
        ImGui::SeparatorText("Connection");
        ImGui::AlignTextToFramePadding();
        ImGui::Text("%s, with", name);
        ImGui::SameLine();
        if (ImGui::TextLink(object_label(m, mjOBJ_SITE, other, "site").c_str()))
        {
            _select(m, mjOBJ_SITE, other);
            reveal_selection_ = true;
        }
        ImGui::SetItemTooltip("On %s", body_label(m, body).c_str());
        const char *other_name = mj_id2name(m, mjOBJ_SITE, other), *body_name = mj_id2name(m, mjOBJ_BODY, body);
        const bool has_state = 3 * std::max(site, other) + 2 < static_cast<int>(s.site_pos.size());
        mjtNum apart[3] = {0, 0, 0};
        if (has_state)
            mju_sub3(apart, s.site_pos.data() + 3 * site, s.site_pos.data() + 3 * other);
        const double distance = mju_norm3(apart);
        ImGui::TextDisabled(distance < 1e-4 ? "They are together" : "They are %.4f m apart", distance);
        if (_was_added(m, mjOBJ_SITE, other) && body_name && has_state)
        {
            ImGui::BeginDisabled(distance < 1e-6);
            if (property_button("Bring the other site here"))
            {
                SceneEdit edit;
                edit.action = SceneEdit::Action::SET_PARENT;
                edit.type = mjOBJ_SITE;
                edit.name = other_name;
                edit.parent = body_name;
                edit.has_pose = true;
                mjtNum from[3], inverse[4];
                mju_sub3(from, s.site_pos.data() + 3 * site, s.xpos.data() + 3 * body);
                mju_negQuat(inverse, s.xquat.data() + 4 * body);
                mju_rotVecQuat(edit.pos, from, inverse);
                mju_copy4(edit.quat, s.site_local_quat.data() + 4 * other);
                _request_edit(edit);
            }
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("It moves on its body to the point of this one, without moving the bodies");
        }
        if (_was_added(m, mjOBJ_SITE, site) && property_button("Delete the connection"))
        {
            SceneEdit edit;
            edit.action = SceneEdit::Action::REMOVE;
            edit.type = mjOBJ_EQUALITY;
            edit.name = name;
            _request_edit(edit);
        }
        ImGui::SetItemTooltip("The two sites stay");
        ImGui::PopID();
    }
}

/**
 * @brief _name_field shows the name of an object, and asks to rename it when the user types another one.
 */
void MujocoGui::_name_field(const int& type, const char* name, const char* body_name)
{
    if (edited_name_of_ != std::pair<int, std::string>(type, name))
    {
        edited_name_of_ = {type, name};
        std::snprintf(edited_name_, sizeof(edited_name_), "%s", name);
    }
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Name");
    ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::InputText("##name", edited_name_, sizeof(edited_name_));
    if (!ImGui::IsItemDeactivatedAfterEdit())
        return;
    if (edited_name_[0] && edited_name_of_.second != edited_name_)
    {
        SceneEdit edit;
        edit.action = SceneEdit::Action::RENAME;
        edit.type = static_cast<mjtObj>(type);
        edit.name = name;
        edit.new_name = edited_name_;
        edit.parent = body_name;
        _request_edit(edit);
    }
    edited_name_of_ = {0, ""};  // it shows the name that the object has then
}

/**
 * @brief _joint_section edits a joint: where its axis is, how it moves, and its actuators.
 */
void MujocoGui::_joint_section(const mjModel* m, const int& j)
{
    SceneEdit edit = _joint_edit(m, j);
    const bool is_ball = m->jnt_type[j] == mjJNT_BALL, is_slide = m->jnt_type[j] == mjJNT_SLIDE;
    const char* const unit = is_slide ? "%.4f m" : "%.4f rad";
    bool changed = false;
    auto keep = [&changed](const bool& new_value, bool& flag) {
        flag |= new_value;
        changed |= new_value;
    };

    ImGui::SeparatorText(is_ball ? "Center" : "Axis");
    ImGui::SetItemTooltip("In the frame of the body that the joint moves. The gizmo also changes it:\nW moves it, and R turns it");
    static const char* const axes[] = {"X", "Y", "Z"};
    EditState position, direction;
    edit_row("Position", edit.pos, 3, axes, AXIS_COLORS, 0.001f, "%.4f", position);
    keep(position.edited, edit.joint.new_axis);
    if (!is_ball)
    {
        mjtNum axis[3];
        mju_copy3(axis, edit.joint.axis);
        edit_row("Direction", axis, 3, axes, AXIS_COLORS, 0.005f, "%.3f", direction);
        ImGui::Dummy(ImVec2(0, 0));
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        for (int k = 0; k < 3; k++)
        {
            ImGui::PushID(k);
            if (k > 0)
                ImGui::SameLine();
            if (ImGui::Button((std::string("Along ") + axes[k]).c_str()))
            {
                mju_zero3(axis);
                axis[k] = 1;
                direction.edited = true;
            }
            ImGui::PopID();
        }
        if (direction.edited && mju_norm3(axis) > 1e-6)
        {
            mju_copy3(edit.joint.axis, axis);  // SceneBuilder::set_joint_axis() gives it norm 1
            keep(true, edit.joint.new_axis);
        }
    }

    ImGui::SeparatorText("Motion");
    auto label = [](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
    };
    label("Limits");
    if (ImGui::Checkbox("##limited", &edit.joint.limited))
    {
        if (edit.joint.limited && !(edit.joint.range[0] < edit.joint.range[1]))
        {
            edit.joint.range[1] = is_slide ? 0.5 : is_ball ? mjPI / 4 : mjPI / 2;
            edit.joint.range[0] = is_ball ? 0 : -edit.joint.range[1];
        }
        keep(true, edit.joint.new_limits);
    }
    ImGui::SetItemTooltip("Between which positions it moves");
    if (edit.joint.limited)
        for (int k = is_ball ? 1 : 0; k < 2; k++)
        {
            double& value = edit.joint.range[k];
            label(k == 0 ? "Minimum" : "Maximum");
            keep(ImGui::DragScalar(k == 0 ? "##minimum" : "##maximum", ImGuiDataType_Double, &value, is_slide ? 0.001f : 0.005f, nullptr,
                                   nullptr, unit, ImGuiSliderFlags_NoRoundToFormat), edit.joint.new_limits);
            value = k == 0 ? std::min(value, edit.joint.range[1] - 1e-3) : std::max(value, edit.joint.range[0] + 1e-3);
        }
    keep(scalar_row("Damping", &edit.joint.damping, 0.005f, is_slide ? "%.4g N s/m" : "%.4g N m s/rad"), edit.joint.new_damping);
    ImGui::SetItemTooltip("A force against its motion, proportional to its velocity");
    keep(scalar_row("Friction", &edit.joint.friction, 0.005f, is_slide ? "%.4g N" : "%.4g N m"), edit.joint.new_friction);
    ImGui::SetItemTooltip("It does not move until the force is larger");
    keep(scalar_row("Armature", &edit.joint.armature, 0.0005f, is_slide ? "%.4g kg" : "%.4g kg m\u00b2"), edit.joint.new_armature);
    ImGui::SetItemTooltip("The inertia of the rotor of its motor, seen from the joint.\nIt makes light links with strong actuators stable");
    if (changed)
    {
        draft_ = ObjectDraft();
        draft_.edit = edit;
        draft_.changed = true;
    }

    bool has_actuator = false;
    for (int a = 0; a < m->nu; a++)
        if ((m->actuator_trntype[a] == mjTRN_JOINT || m->actuator_trntype[a] == mjTRN_JOINTINPARENT) && m->actuator_trnid[2 * a] == j)
        {
            has_actuator = true;
            _actuator_section(m, a);
        }
    if (!has_actuator && !is_ball)
    {
        if (property_button("Add an actuator"))
            ImGui::OpenPopup("##actuator");
        ImGui::SetItemTooltip("To move the joint with commands. Without one, it swings freely");
        if (ImGui::BeginPopup("##actuator"))
        {
            _add_actuator_menu(m, j);
            _help_item(Simulator::HELP::ACTUATOR);
            ImGui::EndPopup();
        }
    }
    ImGui::Spacing();
    if (property_button("Delete the joint"))
        _remove_selection(m);
    ImGui::SetItemTooltip("With its actuators and its sensors. Its body is then fixed to the one that carries it");
}

/**
 * @brief _actuator_section edits an actuator of the selected joint: its name and its gains.
 */
void MujocoGui::_actuator_section(const mjModel* m, const int& a)
{
    using ACTUATOR = SceneBuilder::ACTUATOR;
    const char* name = mj_id2name(m, mjOBJ_ACTUATOR, a);
    const std::optional<ActuatorGains> gains = actuator_gains(m, a);
    ImGui::PushID("actuator");
    ImGui::PushID(a);
    ImGui::SeparatorText(!gains                              ? "Actuator"
                         : gains->type == ACTUATOR::MOTOR    ? "Motor"
                         : gains->type == ACTUATOR::POSITION ? "Position actuator"
                                                             : "Velocity actuator");
    if (!name)
        ImGui::TextDisabled("(it has no name in the model)");
    else
    {
        // ImGui keeps the text while it is typed
        char text[128];
        std::snprintf(text, sizeof(text), "%s", name);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Name");
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
        ImGui::InputText("##name", text, sizeof(text));
        if (ImGui::IsItemDeactivatedAfterEdit() && text[0] && std::string(text) != name)
        {
            SceneEdit edit;
            edit.action = SceneEdit::Action::RENAME;
            edit.type = mjOBJ_ACTUATOR;
            edit.name = name;
            edit.new_name = text;
            _request_edit(edit);
        }
    }
    if (name && gains)
    {
        const bool editing = (draft_.changed || draft_.sent) && draft_.edit.action == SceneEdit::Action::EDIT_ACTUATOR && draft_.edit.name == name;
        ActuatorGains values = editing ? draft_.edit.actuator : *gains;
        const bool is_slide = m->jnt_type[m->actuator_trnid[2 * a]] == mjJNT_SLIDE;
        auto speed = [](const double& value) { return static_cast<float>(std::max(0.001, 0.01 * value)); };
        bool changed = false;
        if (values.type == ACTUATOR::MOTOR)
        {
            changed = scalar_row("Gain", &values.gain, speed(values.gain), "%.4g");
            ImGui::SetItemTooltip("How many times its command is its force");
        }
        else if (values.type == ACTUATOR::POSITION)
        {
            changed = scalar_row("Stiffness", &values.gain, speed(values.gain), is_slide ? "%.4g N/m" : "%.4g N m/rad");
            ImGui::SetItemTooltip("kp: how strongly it takes the joint to its command");
            changed |= scalar_row("Damping", &values.damping, speed(values.damping), is_slide ? "%.4g N s/m" : "%.4g N m s/rad");
            ImGui::SetItemTooltip("kv: so that it arrives without oscillations");
        }
        else
        {
            changed = scalar_row("Gain", &values.gain, speed(values.gain), is_slide ? "%.4g N s/m" : "%.4g N m s/rad");
            ImGui::SetItemTooltip("kv: how strongly it takes the joint to the velocity of its command");
        }
        if (changed)
        {
            draft_ = ObjectDraft();
            draft_.edit.action = SceneEdit::Action::EDIT_ACTUATOR;
            draft_.edit.type = mjOBJ_ACTUATOR;
            draft_.edit.name = name;
            draft_.edit.actuator = values;
            draft_.edit.actuator.gain = std::max(values.gain, 1e-6);
            draft_.changed = true;
        }
    }
    else if (name)
        ImGui::TextDisabled("Its gains cannot be changed here");
    if (name && property_button("Delete the actuator"))
    {
        SceneEdit edit;
        edit.action = SceneEdit::Action::REMOVE;
        edit.type = mjOBJ_ACTUATOR;
        edit.name = name;
        _request_edit(edit);
    }
    ImGui::PopID();
    ImGui::PopID();
}

void MujocoGui::_selection_actions(const mjModel* m, const bool& duplicate, const bool& remove)
{
    const float extra = ImGui::GetStyle().ItemSpacing.x + action_width("Delete");
    const bool beside = duplicate && remove && action_width("Duplicate") + extra <= ImGui::GetContentRegionAvail().x;
    if (duplicate && property_button("Duplicate", beside ? extra : 0))
        _duplicate_selection(m);
    if (beside)
        ImGui::SameLine();
    if (remove && property_button("Delete"))
        _remove_selection(m);
}

/**
 * @brief _object_section edits an object with physics: a body with one geometry, which is fixed, free or kinematic.
 */
void MujocoGui::_object_section(const mjModel* m, const int& b)
{
    const char* name = mj_id2name(m, mjOBJ_BODY, b);
    const bool added = _was_added(m, mjOBJ_BODY, b);
    if (added)
    {
        _name_field(mjOBJ_BODY, name, name);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("On");
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
        const int parent = m->body_parentid[b];
        if (ImGui::BeginCombo("##parent", body_label(m, parent).c_str()))
        {
            for (int other = 0; other < m->nbody; other++)
                if (const char* other_name = mj_id2name(m, mjOBJ_BODY, other); other_name && !is_on(m, other, b))
                    if (ImGui::Selectable(other_name, other == parent))
                        _move_to_body(m, b, other);
            ImGui::EndCombo();
        }
        ImGui::SetItemTooltip("The body that carries it. It can also be dropped on a body or a joint of the Scene panel");
    }
    // That of a link is only its own. That of an object, as in SceneBuilder::set_mass(), that of everything on it
    const bool is_link = has_joints(m, b), own_mass = is_link || !has_children(m, b);
    if (added && is_object(m, b))
    {
        const int g = m->body_geomadr[b];
        const bool in_world = m->body_parentid[b] == 0;
        SceneEdit now;
        now.action = SceneEdit::Action::EDIT;
        now.type = mjOBJ_BODY;
        now.name = name;
        now.shape = static_cast<mjtGeom>(m->geom_type[g]);
        mju_copy3(now.size, m->geom_size + 3 * g);
        const float* rgba = drawn_color(m, g);
        std::copy(rgba, rgba + 4, now.rgba);
        now.mass = m->body_mass[b];
        now.friction = m->geom_friction[3 * g];
        now.collides = m->geom_contype[g] || m->geom_conaffinity[g];
        now.body = has_free_joint(m, b) ? Movable::FREE : m->body_mocapid[b] >= 0 ? Movable::KINEMATIC : Movable::FIXED;
        const bool editing = (draft_.changed || draft_.sent) && draft_.edit.action == now.action && draft_.edit.name == name;
        SceneEdit edit = editing ? draft_.edit : now;

        auto label = [](const char* text) {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(text);
            ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
            ImGui::SetNextItemWidth(-FLT_MIN);
        };
        bool changed = false;
        auto keep = [&changed](const bool& new_value, bool& flag) {
            flag |= new_value;
            changed |= new_value;
        };
        const bool is_static = now.shape == mjGEOM_PLANE || now.shape == mjGEOM_HFIELD;  // MuJoCo does not move them
        if (in_world && !is_static && (m->body_jntnum[b] == 0 || has_free_joint(m, b)))
        {
            const Movable bodies[] = {Movable::FIXED, Movable::FREE, Movable::KINEMATIC};
            int body = static_cast<int>(std::find(bodies, bodies + 3, edit.body) - bodies);
            label("Type");
            keep(ImGui::Combo("##type", &body, "Fixed\0Free\0Kinematic\0"), edit.new_body);
            ImGui::SetItemTooltip("Free: moved by the physics. Kinematic: it moves and pushes, but nothing moves it");
            edit.body = bodies[body];
            if (edit.body == Movable::FREE && !(edit.mass > 0))
                edit.mass = 1;
        }
        const int types[] = {mjGEOM_BOX, mjGEOM_SPHERE, mjGEOM_CYLINDER, mjGEOM_CAPSULE, mjGEOM_ELLIPSOID};
        int shape = static_cast<int>(std::find(types, types + 5, edit.shape) - types);
        if (shape < 5)
        {
            label("Shape");
            const int old_sizes = shape_sizes(edit.shape);
            keep(ImGui::Combo("##shape", &shape, "Box\0Sphere\0Cylinder\0Capsule\0Ellipsoid\0"), edit.new_shape);
            edit.shape = static_cast<mjtGeom>(types[shape]);
            const int sizes = shape_sizes(edit.shape);
            for (int k = old_sizes; k < sizes; k++)  // the sizes that the shape before did not have
                edit.size[k] = edit.size[0];
            const char* const round_labels[] = {"Radius", "Half length", ""};
            const char* const labels[] = {"Half size X", "Half size Y", "Half size Z"};
            for (int k = 0; k < sizes; k++)
            {
                keep(scalar_row(sizes < 3 ? round_labels[k] : labels[k], &edit.size[k], 0.0005f, "%.4f m"), edit.new_shape);
                edit.size[k] = std::max(edit.size[k], 1e-4);
            }
        }
        label("Color");
        keep(material_color(edit.rgba), edit.new_color);
        if (own_mass && (edit.body == Movable::FREE || !in_world || m->body_jntnum[b] > 0))
        {
            keep(scalar_row("Mass", &edit.mass, 0.005f, "%.4g kg"), edit.new_mass);
            edit.mass = std::max(edit.mass, 1e-6);
        }
        label("Collides");
        keep(ImGui::Checkbox("##collides", &edit.collides), edit.new_collisions);
        if (edit.collides)
        {
            keep(scalar_row("Friction", &edit.friction, 0.005f, "%.3f"), edit.new_friction);
            ImGui::SetItemTooltip("Sliding. A contact uses the largest one of the two objects");
        }
        if (changed)
        {
            draft_.edit = edit;
            draft_.changed = true;
            draft_.sent = false;
        }
    }
    // Of several geometries, as most of the objects of the library and the links of many robots: only the mass of all of them
    const double whole_mass = is_link ? m->body_mass[b] : m->body_subtreemass[b];
    if (added && !(is_object(m, b) && own_mass) && (is_link || can_scale(m, b)) && whole_mass > 0
        && (m->body_jntnum[b] > 0 || m->body_parentid[b] != 0))
    {
        const bool editing = (draft_.changed || draft_.sent) && draft_.edit.action == SceneEdit::Action::SET_MASS && draft_.edit.name == name;
        double mass = editing ? draft_.edit.mass : whole_mass;
        const bool changed = scalar_row("Mass", &mass, 0.005f, "%.4g kg");
        ImGui::SetItemTooltip(is_link ? "Of this link, without those that it carries. Its inertia changes as its mass" : "Of all its parts. Each one keeps its share");
        if (changed)
        {
            draft_ = ObjectDraft();
            draft_.edit.action = SceneEdit::Action::SET_MASS;
            draft_.edit.type = mjOBJ_BODY;
            draft_.edit.name = name;
            draft_.edit.mass = std::max(mass, 1e-6);
            draft_.changed = true;
        }
    }
    _selection_actions(m, _can_duplicate(m, mjOBJ_BODY, b), added);
}

/**
 * @brief _can_set_material whether the Properties panel can change the material of a site, a body or a geometry: any site
 *        with a name. The others, in the editor, any with a name, and otherwise the objects added in the GUI.
 */
bool MujocoGui::_can_set_material(const mjModel* m, const int& type, const int& id) const
{
    const char* name = mj_id2name(m, type, id);
    if (!name)
        return false;
    if (type == mjOBJ_SITE)  // as its color
        return true;
    if (type == mjOBJ_GEOM)  // set_material() looks for a body with that name first
        return (is_editor_ || _was_added(m, type, id)) && mj_name2id(m, mjOBJ_BODY, name) < 0;
    return id > 0 && m->body_geomnum[id] > 0 && (is_editor_ || _was_added(m, type, id));
}

/**
 * @brief _can_set_color whether the Properties panel can change the color of a body or a geometry. As the material, but
 *        also that of a geometry without a name, which is found by its body.
 */
bool MujocoGui::_can_set_color(const mjModel* m, const int& type, const int& id) const
{
    if (type != mjOBJ_GEOM)
        return _can_set_material(m, type, id);
    return _can_set_material(m, type, id) || (is_editor_ && mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[id]));
}

/**
 * @brief _color_rows edits the colors of a body or of a geometry (SceneBuilder::set_color()): one row for each
 *        color of the body, which changes all its geometries that have it.
 */
void MujocoGui::_color_rows(const mjModel* m, const int& type, const int& id)
{
    const bool is_body = type == mjOBJ_BODY;
    const int body = is_body ? id : m->geom_bodyid[id];
    const char* body_name = mj_id2name(m, mjOBJ_BODY, body);
    const int first = is_body ? m->body_geomadr[id] : id;
    const int count = is_body ? m->body_geomnum[id] : 1;
    bool any_seen = false;  // the others are for the collisions
    for (int g = first; is_body && g < first + count; g++)
        any_seen |= m->geom_group[g] < 3;
    std::vector<std::pair<std::array<float, 4>, std::vector<int>>> colors;  // with the numbers of its geometries
    for (int g = first; g < first + count; g++)
    {
        if (any_seen && m->geom_group[g] >= 3)
            continue;
        const float* rgba = drawn_color(m, g);
        const std::array<float, 4> color = {rgba[0], rgba[1], rgba[2], rgba[3]};
        auto it = std::find_if(colors.begin(), colors.end(), [&](const auto& c) { return c.first == color; });
        if (it == colors.end())
            it = colors.insert(colors.end(), {color, {}});
        it->second.push_back(g - m->body_geomadr[body]);
    }
    for (std::size_t c = 0; c < colors.size(); c++)
    {
        const std::vector<int>& geometries = colors[c].second;
        SceneEdit edit;
        edit.action = SceneEdit::Action::SET_COLOR;
        edit.type = static_cast<mjtObj>(type);
        edit.name = body_name ? body_name : mj_id2name(m, type, id);
        if (body_name)
            edit.geometries = geometries;
        std::copy(colors[c].first.begin(), colors[c].first.end(), edit.rgba);
        if ((draft_.changed || draft_.sent) && draft_.edit.action == edit.action && draft_.edit.name == edit.name
            && draft_.edit.geometries == edit.geometries)
            edit = draft_.edit;
        ImGui::PushID(geometries[0]);
        ImGui::AlignTextToFramePadding();
        if (colors.size() == 1)
            ImGui::TextUnformatted("Color");
        else
            ImGui::Text("Color %d", static_cast<int>(c) + 1);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
        const bool changed = material_color(edit.rgba);
        if (colors.size() > 1)
            ImGui::SetItemTooltip("%d of the shapes of this body", static_cast<int>(geometries.size()));
        ImGui::PopID();
        if (changed)
        {
            draft_.edit = edit;
            draft_.changed = true;
            draft_.sent = false;
        }
    }
}

/**
 * @brief _material_section edits what a body, a geometry or a site looks made of (SceneBuilder::set_material()).
 */
void MujocoGui::_material_section(const Frame& frame, const int& type, const int& id)
{
    using MATERIAL = SceneBuilder::MATERIAL;
    using VIEW_MODE = Simulator::VIEW_MODE;
    static constexpr std::pair<const char*, MATERIAL> materials[] = {
        {"Polished metal", MATERIAL::POLISHED_METAL}, {"Brushed metal", MATERIAL::BRUSHED_METAL},
        {"Gold", MATERIAL::GOLD},                     {"Metallic paint", MATERIAL::METALLIC_PAINT},
        {"Glossy plastic", MATERIAL::GLOSSY_PLASTIC}, {"Matte plastic", MATERIAL::MATTE_PLASTIC},
        {"Rubber", MATERIAL::RUBBER},                 {"Glass, crystal", MATERIAL::CRYSTAL}};
    const mjModel* m = frame.m;
    SceneEdit edit;
    edit.action = SceneEdit::Action::SET_MATERIAL;
    edit.type = static_cast<mjtObj>(type);
    edit.name = mj_id2name(m, type, id);

    // The values that it has now: those of the geometries that are seen (the others are for the collisions)
    const bool is_body = type == mjOBJ_BODY;
    const int* const materials_of = type == mjOBJ_SITE ? m->site_matid : m->geom_matid;
    const float* const colors = type == mjOBJ_SITE ? m->site_rgba : m->geom_rgba;
    const int first = is_body ? m->body_geomadr[id] : id;
    const int count = is_body ? m->body_geomnum[id] : 1;
    bool any_seen = false;
    for (int g = first; is_body && g < first + count; g++)
        any_seen |= m->geom_group[g] < 3;
    bool is_default = true, is_mixed = false, is_first = true;
    const float* color = nullptr;  // of the first one
    for (int g = first; g < first + count; g++)
    {
        if (any_seen && m->geom_group[g] >= 3)
            continue;
        if (!color)
            color = colors + 4*g;
        const int material = materials_of[g];
        const bool no_values = material < 0 || m->mat_metallic[material] < 0 || m->mat_roughness[material] < 0;
        const double metallic = no_values ? edit.metallic : m->mat_metallic[material];
        const double roughness = no_values ? edit.roughness : m->mat_roughness[material];
        if (is_first)
        {
            is_default = no_values;
            edit.metallic = metallic;
            edit.roughness = roughness;
        }
        else
            is_mixed |= no_values != is_default || metallic != edit.metallic || roughness != edit.roughness;
        is_first = false;
    }
    if ((draft_.changed || draft_.sent) && draft_.edit.action == edit.action && draft_.edit.type == type
        && draft_.edit.name == edit.name)
    {
        edit = draft_.edit;
        is_default = is_mixed = false;
    }

    auto label = [](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
    };
    bool changed = false;
    const char* look = is_mixed ? "Several" : is_default ? "Default" : "Custom";
    auto is_like = [&](const MATERIAL& material) {
        if (edit.material)
            return *edit.material == material;  // the one chosen now: the color of the model is still the old one
        const MaterialValues values = material_values(material);
        if (values.color && !(color && std::equal(values.color->begin(), values.color->end(), color)))
            return false;
        return !is_mixed && !is_default && std::abs(values.metallic - edit.metallic) < 1e-3
               && std::abs(values.roughness - edit.roughness) < 1e-3;
    };
    for (const auto& [name, material] : materials)
        if (is_like(material))
            look = name;
    label("Made of");
    if (ImGui::BeginCombo("##material", look))
    {
        for (const auto& [name, material] : materials)
        {
            if (ImGui::Selectable(name, is_like(material)))
            {
                edit.metallic = material_values(material).metallic;
                edit.roughness = material_values(material).roughness;
                edit.material = material;
                changed = true;
            }
            if (material == MATERIAL::CRYSTAL)
                ImGui::SetItemTooltip("Also makes it transparent, in all the views. The opacity of its color changes how much.\n"
                                      "The realistic view distorts what is behind it, as real glass");
        }
        ImGui::EndCombo();
    }
    ImGui::SetItemTooltip("It keeps its color, except with gold. Crystal is transparent: the last value of the color is how much\n"
                          "it is seen");
    // Two decimals: each combination is another material in the file
    auto slider = [&](const char* text, const char* id, double& value, const char* tooltip) {
        label(text);
        float number = static_cast<float>(value);
        if (ImGui::SliderFloat(id, &number, 0.0f, 1.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp))
        {
            value = std::round(100.0 * number) / 100.0;
            edit.material.reset();
            changed = true;
        }
        ImGui::SetItemTooltip("%s", tooltip);
    };
    slider("Metallic", "##metallic", edit.metallic, "1 for a metal, and 0 for anything else");
    slider("Roughness", "##roughness", edit.roughness, "From 0 (polished) to 1 (matte)");
    if (changed)
    {
        draft_.edit = edit;
        draft_.changed = true;
        draft_.sent = false;
    }

    // The classic renderer does not show it
    if (frame.view_mode == VIEW_MODE::REALISTIC)
        return;
    const bool available = Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT);
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped(available ? "The relief, Metallic and Roughness are only seen in the realistic view."
                                 : "The relief, Metallic and Roughness are only seen in the realistic view, which this library was built "
                                   "without.");
    ImGui::PopStyleColor();
    if (available && !frame.local_body && property_button("Realistic view"))
        _call([](Simulator& sim) { sim.set_view_mode(VIEW_MODE::REALISTIC); }, "The view mode was not changed");
}

/**
 * @brief _texture_rows edits the image of a body, a geometry or a site (SceneBuilder::set_texture()), its relief
 *        (set_normal_map()) and its roughness map (set_roughness_map()).
 */
void MujocoGui::_texture_rows(const mjModel* m, const int& type, const int& id)
{
    SceneEdit edit;
    edit.action = SceneEdit::Action::SET_TEXTURE;
    edit.type = static_cast<mjtObj>(type);
    edit.name = mj_id2name(m, type, id);

    struct Row
    {
        const char* label;
        const char* tooltip;
        mjtTextureRole role;
        int texture = -1;
        bool is_mixed = false;
    };
    Row rows[] = {{"Image", "Choose an image (.png), e.g., of wood. The color tints it: with white, it is seen as it is",
                   mjTEXROLE_RGB},
                  {"Relief", "Choose a normal map (.png) of the OpenGL kind, e.g., bricks_nor_gl.png. Only seen in the realistic view",
                   mjTEXROLE_NORMAL},
                  {"Rough. map", "Choose a roughness map (.png), from black (polished) to white (matte). Roughness multiplies it. "
                                 "Only seen in the realistic view", mjTEXROLE_ROUGHNESS}};

    // The first images of the geometries that are seen
    const bool is_body = type == mjOBJ_BODY;
    const int first = is_body ? m->body_geomadr[id] : id;
    const int count = is_body ? m->body_geomnum[id] : 1;
    bool any_seen = false;
    for (int g = first; is_body && g < first + count; g++)
        any_seen |= m->geom_group[g] < 3;
    bool is_first = true, endless = false;
    int texture = -1;  // any of them
    for (int g = first; g < first + count; g++)
    {
        if (any_seen && m->geom_group[g] >= 3)
            continue;
        const int material = type == mjOBJ_SITE ? m->site_matid[g] : m->geom_matid[g];
        for (Row& row : rows)
        {
            int image = material < 0 ? -1 : m->mat_texid[mjNTEXROLE * material + row.role];
            if (material >= 0 && image < 0 && row.role == mjTEXROLE_RGB)
                image = m->mat_texid[mjNTEXROLE * material + mjTEXROLE_RGBA];
            row.is_mixed |= !is_first && image != row.texture;
            if (row.texture < 0)
                row.texture = image;
            if (texture >= 0 || image < 0)
                continue;
            texture = image;
            edit.repeat[0] = m->mat_texrepeat[2 * material];
            edit.repeat[1] = m->mat_texrepeat[2 * material + 1];
            endless = type != mjOBJ_SITE && m->geom_type[g] == mjGEOM_PLANE && m->geom_size[3 * g] <= 0;
        }
        is_first = false;
    }
    if ((draft_.changed || draft_.sent) && draft_.edit.action == edit.action && draft_.edit.type == type
        && draft_.edit.name == edit.name)
        edit = draft_.edit;

    auto label = [](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
    };
    auto texture_name = [m](const int& texture) {
        const char* name = texture < 0 ? nullptr : mj_id2name(m, mjOBJ_TEXTURE, texture);
        return std::string(name ? name : "");
    };
    const ImGuiStyle& style = ImGui::GetStyle();
    for (const Row& row : rows)
    {
        ImGui::PushID(row.label);
        std::string image = row.texture < 0 ? "None" : row.is_mixed ? "Several" : "Of the model";
        if (const std::string name = row.is_mixed ? "" : texture_name(row.texture); !name.empty())
        {
            image = name;
            // Those of set_texture(), etc. are "image=<file>_<16 digits>"
            if (const std::size_t n = image.find("image="); n != std::string::npos && image.size() > n + 6 + 17)
                image = image.substr(n + 6, image.size() - n - 6 - 17);
        }
        label(row.label);
        const float remove_width = row.texture < 0 ? 0 : ImGui::CalcTextSize("Remove").x + 2 * style.FramePadding.x
                                                             + style.ItemSpacing.x;
        if (ImGui::Button((image + "##image").c_str(), ImVec2(ImGui::GetContentRegionAvail().x - remove_width, 0)))
        {
            texture_edit_ = edit;
            texture_edit_.new_texture = true;
            texture_edit_.map = row.role;
            // Those of the model (e.g., the squares of the floor) have other sizes
            if (texture_name(texture).find("image=") == std::string::npos)
                texture_edit_.repeat[0] = texture_edit_.repeat[1] = 1;
            _open_file_dialog(FileRequest::Action::TEXTURE, "", "");
        }
        ImGui::SetItemTooltip("%s%s%s", row.texture < 0 ? "" : image.c_str(), row.texture < 0 ? "" : "\n", row.tooltip);
        if (row.texture >= 0)
        {
            ImGui::SameLine();
            if (ImGui::Button("Remove"))
            {
                SceneEdit removal = edit;
                removal.new_texture = true;
                removal.map = row.role;
                removal.file.clear();
                _request_edit(removal);
            }
        }
        ImGui::PopID();
    }
    if (texture < 0)
        return;
    if (m->tex_type[texture] != mjTEXTURE_2D)  // around the object
        return;
    label("Repeat");
    ImGui::SetNextItemWidth(-FLT_MIN);
    float repeat[2] = {static_cast<float>(edit.repeat[0]), static_cast<float>(edit.repeat[1])};
    if (ImGui::DragFloat2("##repeat", repeat, 0.02f, 0.05f, 100.0f, "%.2f", ImGuiSliderFlags_AlwaysClamp))
    {
        edit.new_texture = false;
        for (int k = 0; k < 2; k++)
            edit.repeat[k] = std::round(100.0 * repeat[k]) / 100.0;
        draft_.edit = edit;
        draft_.changed = true;
        draft_.sent = false;
    }
    if (endless)
        ImGui::SetItemTooltip("Each image measures %.3g x %.3g m", 2 / edit.repeat[0], 2 / edit.repeat[1]);
    else
        ImGui::SetItemTooltip("How many times the image is repeated along each side");
}

/**
 * @brief _finish_object_edit asks for the change of the object when the user releases the mouse, since it recompiles the
 *        scene. Until then, highlight_selection() shows it.
 */
void MujocoGui::_finish_object_edit()
{
    if (!draft_.changed || ImGui::IsAnyItemActive() || scaling_ || joint_dragging_ || geometry_dragging_)
        return;
    const double* size = draft_.edit.size;
    if (draft_.edit.action == SceneEdit::Action::SCALE && std::all_of(size, size + 3, [](const double& f) { return std::abs(f - 1) < 1e-6; }))
    {
        draft_ = ObjectDraft();  // the handle was only clicked, or it is back at its place
        return;
    }
    _request_edit(draft_.edit);
    draft_.changed = false;
    draft_.sent = true;
}

/**
 * @brief _site_properties edits a site, a camera or a light: its pose, and its shape, its field of view or how it shines,
 *        and also its name and its body if it was added in the GUI.
 */
void MujocoGui::_site_properties(const Frame& frame, const int& type, const int& i)
{
    const mjModel* m = frame.m;
    const State& s = frame.state;
    const bool is_site = type == mjOBJ_SITE;
    const bool is_light = type == mjOBJ_LIGHT;
    const int body = object_body(m, type, i);
    const char* name = mj_id2name(m, type, i);
    const std::vector<mjtNum>& positions = is_site ? s.site_pos : is_light ? s.light_pos : s.camera_pos;
    const std::vector<mjtNum>& rotations = is_site ? s.site_mat : s.camera_mat;
    const char* body_name = mj_id2name(m, mjOBJ_BODY, body);
    if (3 * i + 2 >= static_cast<int>(positions.size()))
        return;
    auto label = [](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
    };

    const bool added = _was_added(m, type, i) && body_name;
    if (added)
        _name_field(type, name, body_name);
    // Many models have lights without a name, by which a change finds its object
    if (is_light && !name)
    {
        if (property_button("Name it to change it"))
        {
            SceneEdit edit;
            edit.action = SceneEdit::Action::RENAME;
            edit.type = mjOBJ_LIGHT;
            edit.id = i;
            edit.new_name = "light";
            for (int k = 2; mj_name2id(m, mjOBJ_LIGHT, edit.new_name.c_str()) >= 0; k++)
                edit.new_name = "light_" + std::to_string(k);
            _request_edit(edit);
        }
        ImGui::SetItemTooltip("It has no name in the model");
    }
    label("On");
    if (!added)
    {
        if (ImGui::TextLink(body_label(m, body).c_str()))
        {
            _select(m, mjOBJ_BODY, body);
            reveal_selection_ = true;
        }
    }
    else if (ImGui::BeginCombo("##body", body_name))
    {
        for (int b = 0; b < m->nbody; b++)
        {
            const char* other = mj_id2name(m, mjOBJ_BODY, b);
            if (other && ImGui::Selectable(other, b == body) && b != body)
            {
                SceneEdit edit;
                edit.action = SceneEdit::Action::SET_PARENT;
                edit.type = static_cast<mjtObj>(type);
                edit.name = name;
                edit.parent = other;
                _request_edit(edit);
            }
        }
        ImGui::EndCombo();
    }
    if (added)
        ImGui::SetItemTooltip("The body that carries it. It can also be dropped on a body or a joint of the Scene panel");

    // The pose, in the world or in the frame of the body. Some cameras and lights move by themselves to look at a body
    const bool can_move = name && (is_site || (is_light ? m->light_mode : m->cam_mode)[i] == mjCAMLIGHT_FIXED);
    if (type == mjOBJ_CAMERA || is_site || (is_light && m->light_type[i] != mjLIGHT_IMAGE))  // of the sites, those with sensors
        _element_layer(frame.layers, layer_element(static_cast<mjtObj>(type)), name);
    ImGui::SeparatorText("Pose");
    label("Relative to");
    int in_body = site_in_body_ && body > 0 ? 1 : 0;
    ImGui::BeginDisabled(body == 0);
    const std::string frames = std::string("world") + '\0' + body_label(m, body) + '\0';
    if (ImGui::Combo("##frame", &in_body, frames.c_str()))
    {
        site_in_body_ = in_body == 1;
        transform_editing_ = false;
    }
    ImGui::EndDisabled();
    const mjtNum *body_pos = s.xpos.data() + 3 * body, *body_quat = s.xquat.data() + 4 * body;
    mjtNum pos[3], quat[4], inverse_pos[3], inverse_quat[4], new_pos[3], new_quat[4];
    mju_copy3(pos, positions.data() + 3 * i);
    mju_negPose(inverse_pos, inverse_quat, body_pos, body_quat);
    if (in_body)
        mju_copy3(pos, (is_site ? s.site_local_pos : is_light ? s.light_local_pos : s.camera_local_pos).data() + 3 * i);
    bool moved = false;
    if (is_light)
        moved = _light_pose_fields(i, pos, (in_body ? s.light_local_dir : s.light_dir).data() + 3 * i, can_move, new_pos,
                                   new_quat);
    else
    {
        if (in_body)
            mju_copy4(quat, (is_site ? s.site_local_quat : s.camera_local_quat).data() + 4 * i);
        else
            mju_mat2Quat(quat, rotations.data() + 9 * i);
        if (quat[0] < 0)
            mju_scl(quat, quat, -1, 4);
        moved = _pose_fields(type, i, pos, quat, can_move, new_pos, new_quat);
    }
    if (moved)
    {
        site_.moved = true;
        site_.type = static_cast<mjtObj>(type);
        site_.id = i;
        if (in_body)
        {
            mju_copy3(site_.pos, new_pos);
            mju_copy4(site_.quat, new_quat);
        }
        else
            mju_mulPose(site_.pos, site_.quat, inverse_pos, inverse_quat, new_pos, new_quat);
    }

    if (!is_site && can_move)
    {
        // Not to the view of a camera
        ImGui::BeginDisabled(frame.cam.type == mjCAMERA_FIXED);
        if (property_button("Align with the view"))
        {
            const ViewCamera camera = camera_of_view(mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1), frame.cam, 1, 1);
            mju_mulPose(site_.pos, site_.quat, inverse_pos, inverse_quat, camera.pos, camera.quat);
            site_.moved = true;
            site_.type = static_cast<mjtObj>(type);
            site_.id = i;
        }
        ImGui::EndDisabled();
        ImGui::SetItemTooltip(is_light ? "It will shine from where the 3D view looks now, in the same direction"
                                       : "It will see what the 3D view shows now");
    }
    if (is_light)
        _light_properties(m, i);
    else if (!is_site)
    {
        ImGui::SeparatorText("Image");
        ImGui::Text("%d x %d pixels", m->cam_resolution[2 * i], m->cam_resolution[2 * i + 1]);
        // Some models give the size of the sensor and the focal length instead
        if (name && m->cam_projection[i] == mjPROJ_PERSPECTIVE && m->cam_sensorsize[2 * i + 1] == 0)
        {
            label("Field of view");
            double fovy = m->cam_fovy[i];
            const double low = 1, high = 170;
            if (ImGui::SliderScalar("##fovy", ImGuiDataType_Double, &fovy, &low, &high, "%.1f\u00b0", ImGuiSliderFlags_AlwaysClamp))
            {
                site_.new_shape = true;
                site_.type = mjOBJ_CAMERA;
                site_.id = i;
                site_.fovy = fovy;
            }
            ImGui::SetItemTooltip("Vertical");
        }
        if (name)
        {
            const auto window = camera_windows_.find(name);
            bool open = window != camera_windows_.end() && window->second.open;
            if (ImGui::Checkbox("Show its images", &open))
                show_camera_window(name, open);
        }
    }
    if (!is_site)
    {
        ImGui::Spacing();
        _selection_actions(m, name != nullptr, added);
        return;
    }

    _sensors_section(m, s, mjOBJ_SITE, i);
    _connection_section(frame, i);

    ImGui::SeparatorText("Shape");
    const int types[] = {mjGEOM_SPHERE, mjGEOM_CAPSULE, mjGEOM_CYLINDER, mjGEOM_ELLIPSOID, mjGEOM_BOX};
    int shape = static_cast<int>(std::find(types, types + 5, m->site_type[i]) - types);
    if (shape < 5 && name)
    {
        ElementValues& input = site_;
        mjtNum size[3];
        mju_copy3(size, m->site_size + 3 * i);
        float rgba[4];
        std::copy(m->site_rgba + 4 * i, m->site_rgba + 4 * i + 4, rgba);
        label("Type");
        bool changed = ImGui::Combo("##shape", &shape, "Sphere\0Capsule\0Cylinder\0Ellipsoid\0Box\0");
        const int type = types[shape];
        const int sizes = shape_sizes(type);
        // The sizes that the shape before did not have
        for (int k = shape_sizes(m->site_type[i]); k < sizes; k++)
            size[k] = sizes == 2 ? 2 * size[0] : size[0];
        const char* const round_labels[] = {"Radius", "Half length", ""};
        const char* const labels[] = {"Half size X", "Half size Y", "Half size Z"};
        for (int k = 0; k < sizes; k++)
        {
            changed |= scalar_row(sizes < 3 ? round_labels[k] : labels[k], &size[k], 0.0005f, "%.4f m");
            size[k] = std::max(size[k], 1e-4);
        }
        label("Color");
        changed |= material_color(rgba);
        if (changed)
        {
            input.new_shape = true;
            input.type = mjOBJ_SITE;
            input.id = i;
            input.shape = type;
            mju_copy3(input.size, size);
            std::copy(rgba, rgba + 4, input.rgba);
        }
    }
    if (_can_set_material(m, mjOBJ_SITE, i))
    {
        ImGui::SeparatorText("Material");
        _texture_rows(m, mjOBJ_SITE, i);
        _material_section(frame, mjOBJ_SITE, i);
    }
    ImGui::Spacing();
    _selection_actions(m, name != nullptr, added);
}

/**
 * @brief _light_properties edits how a light shines, if it has a name.
 */
void MujocoGui::_light_properties(const mjModel* m, const int& i)
{
    auto label = [](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
    };
    ImGui::SeparatorText("Light");
    ImGui::BeginDisabled(!mj_id2name(m, mjOBJ_LIGHT, i));
    int light_type = m->light_type[i];
    bool active = m->light_active[i], shadows = m->light_castshadow[i];
    float cutoff = m->light_cutoff[i];
    ElementValues colors;
    std::copy(m->light_diffuse + 3 * i, m->light_diffuse + 3 * i + 3, colors.rgba);
    std::copy(m->light_ambient + 3 * i, m->light_ambient + 3 * i + 3, colors.ambient);
    std::copy(m->light_specular + 3 * i, m->light_specular + 3 * i + 3, colors.specular);

    bool changed = ImGui::Checkbox("Turned on", &active);
    changed |= ImGui::Checkbox("Casts shadows", &shadows);
    label("Type");
    static_assert(mjLIGHT_SPOT == 0 && mjLIGHT_DIRECTIONAL == 1);
    if (light_type <= mjLIGHT_DIRECTIONAL)
    {
        changed |= ImGui::Combo("##type", &light_type, "Spot\0Sun\0");
        ImGui::SetItemTooltip("Spot: a cone of light from a point, as a lamp.\n"
                              "Sun: a directional light, which comes from far away, always in the same direction.");
    }
    else
        ImGui::TextUnformatted(light_type == mjLIGHT_POINT ? "point (MuJoCo does not draw it)"
                                                           : "image (MuJoCo does not draw it)");
    label("Color");
    changed |= ImGui::ColorEdit3("##color", colors.rgba);
    label("Intensity");
    float intensity = colors.intensity();
    if (ImGui::SliderFloat("##intensity", &intensity, 0.01f, 1, "%.2f", ImGuiSliderFlags_AlwaysClamp))
    {
        colors.set_intensity(intensity);
        changed = true;
    }
    ImGui::SetItemTooltip("How bright the color is. The lights add up: with many, the white parts look burnt.");
    if (light_type == mjLIGHT_SPOT)
    {
        label("Half angle");
        changed |= ImGui::SliderFloat("##cutoff", &cutoff, 1, 90, "%.1f\u00b0", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetItemTooltip("Of its cone, from its axis");
    }
    ImGui::EndDisabled();

    // Those of OpenGL
    int before = m->vis.headlight.active ? 1 : 0;
    for (int k = 0; k < i; k++)
        before += m->light_active[k] ? 1 : 0;
    if (active && before >= 8)
        ImGui::TextWrapped("It is not drawn: MuJoCo only draws the first 8 lights that are turned on, with the headlight.");

    if (changed)
    {
        site_.new_shape = true;
        site_.type = mjOBJ_LIGHT;
        site_.id = i;
        site_.light_type = light_type;
        site_.active = active;
        site_.shadows = shadows;
        site_.cutoff = cutoff;
        std::copy(colors.rgba, colors.rgba + 3, site_.rgba);
        std::copy(colors.ambient, colors.ambient + 3, site_.ambient);
        std::copy(colors.specular, colors.specular + 3, site_.specular);
    }
}

namespace
{
/**
 * @brief project_point finds the place in the window of a point of the world, and its depth (w). False if it is behind the camera.
 */
bool project_point(const mjtNum p[3], const float view[16], const float projection[16], const ImVec2& origin, const ImVec2& size,
                   ImVec2& point, float& depth)
{
    float eye[4], clip[4];
    for (int r = 0; r < 4; r++)
        eye[r] = static_cast<float>(view[r] * p[0] + view[4 + r] * p[1] + view[8 + r] * p[2] + view[12 + r]);
    for (int r = 0; r < 4; r++)
        clip[r] = projection[r] * eye[0] + projection[4 + r] * eye[1] + projection[8 + r] * eye[2] + projection[12 + r] * eye[3];
    depth = clip[3];
    if (depth < 1e-4f || eye[2] > 0)
        return false;
    point = origin + ImVec2(0.5f + 0.5f * clip[0] / depth, 0.5f - 0.5f * clip[1] / depth) * size;
    return true;
}

std::string distance_label(const double& distance)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.3f m", std::abs(distance) < 0.0005 ? 0 : distance);
    return text;
}
}  // namespace

/**
 * @brief _update_library_drag follows an object that is dragged from the Library panel. On the 3D view, take_drop_query() asks where
 *        it would be, and it is added there when the button is released (Esc cancels it).
 */
void MujocoGui::_update_library_drag(const Frame& frame, const float view_rect[4])
{
    LibraryDrag& drag = library_drag_;
    drag.ask = false;
    if (drag.object.empty())
        return;
    if (!drag.dropped)
    {
        const ImGuiPayload* payload = ImGui::GetDragDropPayload();
        if (!payload || !payload->IsDataType(LIBRARY_PAYLOAD))
        {
            drag = LibraryDrag();  // cancelled, or released out of the 3D view
            return;
        }
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const ImGuiWindow* hovered = ImGui::GetCurrentContext()->HoveredWindow;  // nullptr: nothing covers the 3D view there
        const ImRect rect(view_rect[0], view_rect[1], view_rect[2], view_rect[3]);
        drag.on_view = rect.Contains(mouse) && !hovered;
        if (!drag.on_view)
        {
            drag.placed = false;
            return;
        }
        drag.pick.relx = (mouse.x - rect.Min.x) / rect.GetWidth();
        drag.pick.rely = (rect.Max.y - mouse.y) / rect.GetHeight();  // from the bottom
        drag.pick.aspect_ratio = rect.GetWidth() / rect.GetHeight();
        drag.dropped = ImGui::IsMouseReleased(ImGuiMouseButton_Left);
    }
    const auto item = std::find_if(library_.begin(), library_.end(),
                                   [&](const LibraryItem& i) { return i.object == drag.object; });
    if (item == library_.end())
    {
        drag = LibraryDrag();
        return;
    }
    if (item->category == 2 || item->category == 3)  // a floor or an environment has only one place
    {
        if (drag.dropped)
        {
            _add_library_item(frame.cam, *item, drag.file);
            drag = LibraryDrag();
        }
        return;
    }
    // Its box can still be unknown, if it was dropped very soon: the next frames wait for it
    if (item->folder.empty())
    {
        if (const auto image = library_images_.find(item->object); image != library_images_.end())
        {
            std::copy(image->second.low, image->second.low + 3, drag.low);
            std::copy(image->second.high, image->second.high + 3, drag.high);
            drag.has_box = true;
        }
    }
    else if (const auto details = library_details_.find(drag.file); details != library_details_.end())
    {
        std::copy(details->second.low, details->second.low + 3, drag.low);
        std::copy(details->second.high, details->second.high + 3, drag.high);
        drag.has_box = true;
    }
    drag.ask = drag.has_box || !drag.dropped || !frame.thumbnails;
}

bool MujocoGui::take_drop_query(DropQuery& query)
{
    if (!std::exchange(library_drag_.ask, false))
        return false;
    query.pick = library_drag_.pick;
    std::copy(library_drag_.low, library_drag_.low + 3, query.low);
    std::copy(library_drag_.high, library_drag_.high + 3, query.high);
    return true;
}

void MujocoGui::set_drop_place(const mjvCamera& cam, const mjtNum* pos)
{
    LibraryDrag& drag = library_drag_;
    drag.placed = pos != nullptr;
    if (pos)
        mju_copy3(drag.pos, pos);
    if (!drag.dropped)
        return;
    const auto item = std::find_if(library_.begin(), library_.end(),
                                   [&](const LibraryItem& i) { return i.object == drag.object; });
    if (!pos)
        show_message("Not added: there is nothing there", "Drop it on the floor, or on an object", true);
    else if (item != library_.end())
        _add_library_item(cam, *item, drag.file, pos);
    drag = LibraryDrag();
}

/**
 * @brief _drop_overlay draws over the 3D view the box of the object that is dragged from the Library panel, where it would be.
 */
void MujocoGui::_drop_overlay(const float view_rect[4], const float view[16], const float projection[16])
{
    const LibraryDrag& drag = library_drag_;
    if (drag.object.empty() || !drag.on_view)
        return;
    const ImVec2 origin(view_rect[0], view_rect[1]);
    const ImVec2 size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImU32 amber = ImGui::GetColorU32(color(SELECTION));
    const auto item = std::find_if(library_.begin(), library_.end(),
                                   [&](const LibraryItem& i) { return i.object == drag.object; });
    const int category = item == library_.end() ? 0 : item->category;
    if (drag.placed)
    {
        ImVec2 corners[8];
        bool seen[8], all_seen = true;
        float depth = 0;
        for (int i = 0; i < 8; i++)
        {
            mjtNum corner[3];
            for (int k = 0; k < 3; k++)
                corner[k] = drag.pos[k] + (i >> k & 1 ? drag.high[k] : drag.low[k]);
            seen[i] = project_point(corner, view, projection, origin, size, corners[i], depth);
            all_seen &= seen[i];
        }
        if (drag.has_box && all_seen)
            draw->AddQuadFilled(corners[0], corners[1], corners[3], corners[2], ImGui::GetColorU32(color(SELECTION, 0.25f)));
        for (int i = 0; i < 8 && drag.has_box; i++)
            for (int k = 0; k < 3; k++)
                if (const int j = i | 1 << k; j != i && seen[i] && seen[j])
                    draw->AddLine(corners[i], corners[j], amber, 2 * content_scale_);
        if (ImVec2 center; project_point(drag.pos, view, projection, origin, size, center, depth))
            draw->AddCircleFilled(center, 4 * content_scale_, amber);
    }
    const std::string text = category == 2 ? drag.label + ": it replaces the floor"
                             : category == 3 ? drag.label + ": it replaces the floor and the lights"
                             : drag.placed ? drag.label : "Point at the floor, or at an object";
    const ImVec2 corner = ImGui::GetIO().MousePos + ImVec2(16, 12) * content_scale_, padding = ImVec2(4, 2) * content_scale_;
    draw->AddRectFilled(corner - padding, corner + ImGui::CalcTextSize(text.c_str()) + padding,
                        ImGui::GetColorU32(color(BACKGROUND, 0.75f)), 3 * content_scale_);
    draw->AddText(corner, amber, text.c_str());
}

void MujocoGui::_choose_tool(const Tool& tool)
{
    tool_ = tool;
    measured_body_.clear();
}

Simulator::BODY_SCOPE MujocoGui::_measurement_scope(const mjModel* m, int body) const
{
    // MuJoCo numbers bodies in tree order. A leaf and the world count alone.
    const bool has_children = body > 0 && body + 1 < m->nbody && m->body_parentid[body + 1] == body;
    return has_children && scene_expansion_.with_children(body, false) ? Simulator::BODY_SCOPE::BRANCH : Simulator::BODY_SCOPE::BODY;
}

void MujocoGui::pick_to_measure(const mjModel* m, const int& body, const mjtNum local_point[3])
{
    if (body < 0)
    {
        show_message("Not measured: there is nothing there", "Click an object, or a floor of the scene: the one of the preview is only drawn", true);
        return;
    }
    const char* name = mj_id2name(m, mjOBJ_BODY, body);
    if (!name || !*name)
    {
        show_message("Not measured: this body has no name", "Give it one in the model, to measure from it", true);
        return;
    }
    if (measured_body_.empty())
    {
        measured_body_ = name;
        measured_scope_ = _measurement_scope(m, body);
        mju_copy3(measured_point_, local_point);
        return;
    }
    if (measured_body_ == name)
    {
        show_message("It is the same object", "Click another one, or Esc to begin again", true);
        return;
    }
    const std::string first = std::exchange(measured_body_, ""), pair = first + " - " + name;
    std::string new_name = pair;
    for (int i = 2; std::find(measurement_names_.begin(), measurement_names_.end(), new_name) != measurement_names_.end(); i++)
        new_name = pair + " " + std::to_string(i);
    new_measurement_ = new_name;
    _choose_tool(Tool::SELECT);  // the next click is for an object, not for another line
    _call([new_name, first, second = std::string(name), from = measured_scope_, to = _measurement_scope(m, body)](Simulator& sim) {
        sim.add_measurement(new_name, first, second, Simulator::MEASUREMENT::SURFACES, from, to);
        sim.set_layer_visible(sim.get_layer(Simulator::LAYER_ELEMENT::MEASUREMENT, new_name), true);  // it was just asked for
    }, "The distance was not measured");
}

bool MujocoGui::take_measure_query(Pick& query)
{
    if (!std::exchange(measure_target_.ask, false))
        return false;
    query = measure_target_.pick;
    return true;
}

void MujocoGui::set_measure_target(const mjModel* m, const int& body, const int& geom)
{
    MeasureTarget& target = measure_target_;
    target.known = true;
    target.body = body;
    const char* name = body >= 0 ? mj_id2name(m, mjOBJ_BODY, body) : nullptr;
    target.name = name ? name : "";
    const char* geometry = body == 0 && geom >= 0 ? mj_id2name(m, mjOBJ_GEOM, geom) : nullptr;
    target.geometry = geometry ? geometry : "";
}

/**
 * @brief _measure_overlay says what a click with the ruler would measure, beside the cursor, and draws the corners of a box around it and around
 *        the first object, with a line from it. The box has what counts for the distance: what hangs from the body too.
 */
void MujocoGui::_measure_overlay(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16])
{
    MeasureTarget& target = measure_target_;
    target.ask = false;
    if (tool_ != Tool::MEASURE)
    {
        target = MeasureTarget();
        return;
    }
    const mjModel* m = frame.m;
    const int first = measured_body_.empty() ? -1 : mj_name2id(m, mjOBJ_BODY, measured_body_.c_str());
    if (first < 0)
        measured_body_.clear();  // it was removed, or renamed
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const ImRect rect(view_rect[0], view_rect[1], view_rect[2], view_rect[3]);
    // A panel or a bar can cover the 3D view there
    const bool is_over_view = rect.Contains(mouse) && !ImGui::GetCurrentContext()->HoveredWindow;
    const bool is_dragging = ImGui::IsMouseDragging(ImGuiMouseButton_Left) || ImGui::IsMouseDragging(ImGuiMouseButton_Right)
                             || ImGui::IsMouseDragging(ImGuiMouseButton_Middle);  // the camera
    if (!is_over_view || is_dragging)
        target = MeasureTarget();
    else
    {
        target.ask = true;
        target.pick.relx = (mouse.x - rect.Min.x) / rect.GetWidth();
        target.pick.rely = (rect.Max.y - mouse.y) / rect.GetHeight();  // from the bottom
        target.pick.aspect_ratio = rect.GetWidth() / rect.GetHeight();
    }
    // The model can be another one since the answer
    const char* name = target.known && target.body >= 0 && target.body < m->nbody ? mj_id2name(m, mjOBJ_BODY, target.body) : nullptr;
    const int second = !target.name.empty() && name && target.name == name ? target.body : -1;

    const auto draw_box = [&](const int& body, const int& other, Simulator::BODY_SCOPE scope) {
        bool has_box = body > 0;  // the world, e.g., the floor, has no end
        for (int i = 0; i < m->nlight; i++)
            has_box &= m->light_type[i] != mjLIGHT_IMAGE || m->light_bodyid[i] != body;  // an environment: the view is inside it
        for (int g = has_box ? m->body_geomadr[body] : 0; has_box && g >= 0 && g < m->body_geomadr[body] + m->body_geomnum[body]; g++)
            has_box &= m->geom_type[g] != mjGEOM_PLANE;  // a floor
        // As the distance: if the other one hangs from it, only the body itself
        OrientedBox box;
        const bool children = scope == Simulator::BODY_SCOPE::BRANCH && (other < 0 || !is_attached_to(m, other, body));
        if (has_box && selection_box_.find(m, frame.scn, body, -1, frame.state.xpos, frame.state.xquat, box, children))
            _draw_box(frame, box, MEASUREMENT, true, view_rect, view, projection);
    };
    ImDrawList* draw = ImGui::GetWindowDrawList();
    if (first >= 0)
        draw_box(first, second == first ? -1 : second, measured_scope_);
    if (second >= 0 && second != first)
        draw_box(second, first, _measurement_scope(m, second));
    if (!is_over_view)
        return;
    const ImU32 line_color = ImGui::GetColorU32(color(MEASUREMENT));
    if (first >= 0 && !is_dragging && 3 * first + 2 < static_cast<int>(frame.state.xpos.size()))
    {
        mjtNum point[3];
        mju_rotVecQuat(point, measured_point_, frame.state.xquat.data() + 4 * first);
        mju_addTo3(point, frame.state.xpos.data() + 3 * first);
        float depth = 0;
        if (ImVec2 start; project_point(point, view, projection, rect.Min, rect.GetSize(), start, depth))
        {
            draw->AddCircleFilled(start, 4 * content_scale_, line_color);
            draw->AddLine(start, mouse, line_color, 2 * content_scale_);
        }
    }

    bool can_click = true;
    std::string text;
    if (!target.known)
        text = first < 0 ? "Click the first object" : "From " + measured_body_ + ": click the other object";
    else if (second < 0)
    {
        can_click = false;
        text = target.body < 0 ? "Nothing to measure here" : "This body has no name: it cannot be measured";
    }
    else if (second == first)
    {
        can_click = false;
        text = measured_body_ + ": it is the same object";
    }
    else
    {
        const std::string other = target.name + (target.geometry.empty() ? "" : " (" + target.geometry + ")");
        text = first < 0 ? other + ": click to measure from it" : "From " + measured_body_ + " to " + other;
    }
    const ImVec2 text_size = ImGui::CalcTextSize(text.c_str()), padding = ImVec2(4, 2) * content_scale_;
    ImVec2 corner = mouse + ImVec2(16, 12) * content_scale_;
    // On the left of the cursor if it would be below the bar of the camera. A long name does not leave the view
    if (corner.x + text_size.x + padding.x > rect.Max.x - 3.4f * ImGui::GetFontSize())
        corner.x = mouse.x - text_size.x - 12 * content_scale_;
    corner.x = std::max(corner.x, rect.Min.x + 2 * padding.x);
    if (corner.y + text_size.y + padding.y > rect.Max.y)
        corner.y = mouse.y - text_size.y - 12 * content_scale_;
    draw->AddRectFilled(corner - padding, corner + text_size + padding, ImGui::GetColorU32(color(BACKGROUND, 0.75f)), 3 * content_scale_);
    draw->AddText(corner, can_click ? ImGui::GetColorU32(color(SELECTION)) : ImGui::GetColorU32(ImGuiCol_TextDisabled), text.c_str());
}

/**
 * @brief _selection_box draws a yellow box around the selected body, with what hangs from it, or around the selected geometry or site, since the
 *        color of highlight_selection() is hardly seen over some textures. The edges behind the object are fainter.
 */
void MujocoGui::_selection_box(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16])
{
    const mjModel* m = frame.m;
    const int body = selected_body_ > 0 && selected_body_ < m->nbody ? selected_body_ : -1;
    const int geom = body < 0 && object_.type == mjOBJ_GEOM ? object_.id : -1;
    for (int i = 0; i < m->nlight; i++)
        if (m->light_type[i] == mjLIGHT_IMAGE && m->light_bodyid[i] == body)
            return;  // an environment: the view is inside it
    OrientedBox box;
    if (body < 0 && object_.type == mjOBJ_SITE)
    {
        if (!SelectionBox::find_site(frame.scn, object_.id, box))
            return;
    }
    else if (mjtNum change[9]; _is_scaled(m, body, change))
    {
        if (!unscaled_box_)
            return;  // nothing of the selection had a box
        box = *unscaled_box_;
        mjtNum from[3], to[3], in_axes[9], factors[3];
        mju_sub3(from, box.pos, scale_pos_);
        mju_mulMatVec3(to, change, from);
        mju_add3(box.pos, scale_pos_, to);
        mju_mulMatTMat(in_axes, scale_mat_, box.mat, 3, 3, 3);
        factors_of_shape(in_axes, draft_.edit.size, factors);
        for (int k = 0; k < 3; k++)
            box.half[k] *= factors[k];
    }
    else if ((body < 0 && geom < 0)
             || !selection_box_.find(m, frame.scn, body, geom, frame.state.xpos, frame.state.xquat, box, _selection_with_children()))
    {
        unscaled_box_.reset();  // not that of another object
        return;
    }
    else
        unscaled_box_ = box;
    if (geom >= 0 && (draft_.changed || draft_.sent) && draft_.edit.action == SceneEdit::Action::EDIT_GEOMETRY && _can_edit_geometry(m, geom))
    {
        // As it will be: see highlight_selection(). Its box moves with it
        const SceneEdit edit = _geometry_edit(m, geom);
        SceneEdit now;
        read_geometry(m, geom, now);
        const mjtNum *body_pos = frame.state.xpos.data() + 3 * m->geom_bodyid[geom], *body_quat = frame.state.xquat.data() + 4 * m->geom_bodyid[geom];
        mjtNum pos[3], quat[4], inverse_pos[3], inverse_quat[4], box_quat[4];
        mju_mulPose(pos, quat, body_pos, body_quat, now.pos, now.quat);
        mju_negPose(inverse_pos, inverse_quat, pos, quat);
        mju_mat2Quat(box_quat, box.mat);
        mju_mulPose(pos, quat, inverse_pos, inverse_quat, box.pos, box_quat);  // the box in the geometry
        mjtNum new_pos[3], new_quat[4];
        mju_mulPose(new_pos, new_quat, body_pos, body_quat, edit.pos, edit.quat);
        mju_mulPose(box.pos, box_quat, new_pos, new_quat, pos, quat);
        mju_quat2Mat(box.mat, box_quat);
        if (edit.new_shape)
        {
            const bool is_round = shape_sizes(edit.shape) < 3;
            box.half[0] = edit.size[0];
            box.half[1] = edit.size[is_round ? 0 : 1];
            box.half[2] = edit.shape == mjGEOM_SPHERE ? edit.size[0] : edit.shape == mjGEOM_CAPSULE ? edit.size[0] + edit.size[1] : edit.size[is_round ? 1 : 2];
        }
    }
    _draw_box(frame, box, SELECTION_BOX, false, view_rect, view, projection);
}

void MujocoGui::_draw_box(const Frame& frame, const OrientedBox& object, const unsigned int& rgb, const bool& only_corners, const float view_rect[4],
                          const float view[16], const float projection[16]) const
{
    OrientedBox box = object;
    // A little larger, so that its lines are not over the edges of the object
    const mjtNum margin = 0.02 * std::max({box.half[0], box.half[1], box.half[2]});
    for (mjtNum& half : box.half)
        half += margin;

    // The faces that are seen: along each axis, that of the low and that of the high side
    const mjvGLCamera camera = mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1);
    bool seen_face[3][2], outside = false;
    for (int k = 0; k < 3; k++)
    {
        double position = 0, direction = 0;  // of the camera, along the axis of the box
        for (int l = 0; l < 3; l++)
        {
            position += box.mat[3 * l + k] * (camera.pos[l] - box.pos[l]);
            direction += box.mat[3 * l + k] * camera.forward[l];
        }
        seen_face[k][0] = camera.orthographic ? direction > 0 : position < -box.half[k];
        seen_face[k][1] = camera.orthographic ? direction < 0 : position > box.half[k];
        outside |= seen_face[k][0] || seen_face[k][1];
    }

    const ImVec2 origin(view_rect[0], view_rect[1]), size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    // The ends of each edge. Of a box with only its corners, the other end is on the way to the next corner
    struct End
    {
        ImVec2 point;
        bool seen = false;
    };
    const auto end_of = [&](const int& corner, const int& axis, const mjtNum& along) {
        mjtNum p[3];
        for (int l = 0; l < 3; l++)
        {
            p[l] = box.pos[l];
            for (int k = 0; k < 3; k++)
                p[l] += box.mat[3 * l + k] * (corner >> k & 1 ? box.half[k] : -box.half[k]) * (k == axis ? 1 - 2 * along : 1);
        }
        End end;
        float depth = 0;
        end.seen = project_point(p, view, projection, origin, size, end.point, depth);
        return end;
    };
    const mjtNum length = only_corners ? 0.22 : 1;  // relative to the edge
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const float line = 2 * content_scale_;
    for (const bool front : {false, true})
        for (int i = 0; i < 8; i++)
            for (int k = 0; k < 3; k++)
            {
                const int a = (k + 1) % 3, b = (k + 2) % 3;  // the edge is between a face of the axis a and one of b
                if ((!only_corners && (i >> k & 1)) || front != (!outside || seen_face[a][i >> a & 1] || seen_face[b][i >> b & 1]))
                    continue;
                const End from = end_of(i, k, 0), to = end_of(i, k, length);
                if (!from.seen || !to.seen)
                    continue;
                if (front)
                    draw->AddLine(from.point, to.point, IM_COL32(0, 0, 0, 110), line + 2);  // also seen over an object of its color
                draw->AddLine(from.point, to.point, ImGui::GetColorU32(color(rgb, front ? 1.0f : 0.35f)), line);
            }
}

/**
 * @brief _measurement_outline draws a yellow outline around the line of the selected measurement, with a ring at each end, to find it among the
 *        others. Its color is still seen inside.
 */
void MujocoGui::_measurement_outline(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16])
{
    const auto measurement = std::find_if(frame.measurements.begin(), frame.measurements.end(), [this](const Measurement& x) {
        return x.name == selected_measurement_; });
    if (measurement == frame.measurements.end() || !measurement->distance)
        return;
    const ImVec2 origin(view_rect[0], view_rect[1]), size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    ImVec2 ends[2];
    bool seen[2];
    float depth = 0;
    for (int i = 0; i < 2; i++)
        seen[i] = project_point(measurement->points[i].data(), view, projection, origin, size, ends[i], depth);
    if (!seen[0] && !seen[1])
        return;
    for (int i = 0; i < 2; i++)
    {
        // An end behind the camera: the line is outlined up to it
        mjtNum inside = 0, outside = 1;
        for (int k = 0; k < 16 && !seen[i]; k++)
        {
            const mjtNum t = 0.5 * (inside + outside);
            mjtNum p[3];
            for (int l = 0; l < 3; l++)
                p[l] = measurement->points[1 - i][l] + t * (measurement->points[i][l] - measurement->points[1 - i][l]);
            (project_point(p, view, projection, origin, size, ends[i], depth) ? inside : outside) = t;
        }
    }

    // The ring is around the corners at the end of the line, whose size follows that of the view: smaller if the ends are together. The sides are
    // closer to the line than its text
    const ImVec2 along = ends[1] - ends[0];
    const float ring = std::max(std::clamp(0.7f * std::hypot(along.x, along.y), 0.019f * size.y, 0.028f * size.y), 8 * content_scale_);
    const float side = 6 * content_scale_;
    const float angle = std::atan2(along.y, along.x), pi = IM_PI;
    const float gap = std::hypot(along.x, along.y) > 2 * ring ? std::asin(side / ring) : 0.5f * pi;  // together, the rings are only one
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const float line = 2 * content_scale_;
    for (const bool shadow : {true, false})
    {
        draw->PathArcTo(ends[1], ring, angle - pi + gap, angle + pi - gap);
        draw->PathArcTo(ends[0], ring, angle + gap, angle + 2 * pi - gap);
        draw->PathStroke(shadow ? IM_COL32(0, 0, 0, 110) : ImGui::GetColorU32(color(SELECTION_BOX)), shadow ? line + 2 : line, ImDrawFlags_Closed);
    }
}

/**
 * @brief _scale_gizmo draws the handles that scale the selected object or site, along its own axes. Those that its shapes need to
 *        scale together change at the same time, as those of the radius of a cylinder. The drag is measured on the screen: the handles
 *        of ImGuizmo do not work when the view is aligned with an axis, as it is at the start.
 */
void MujocoGui::_scale_gizmo(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16])
{
    const mjModel* m = frame.m;
    const int b = selected_body_, i = object_.id;
    const State& s = frame.state;
    const bool is_site = object_.type == mjOBJ_SITE && i >= 0 && i < m->nsite && !object_.name.empty()
                         && 3 * i + 2 < static_cast<int>(s.site_pos.size()) && m->site_type[i] != mjGEOM_MESH;
    const bool is_body = !is_site && b > 0 && 3 * b + 2 < static_cast<int>(s.xpos.size()) && perturb_button_ < 0
                         && _was_added(m, mjOBJ_BODY, b) && can_scale(m, b);
    const std::string name = is_site ? object_.name : is_body ? mj_id2name(m, mjOBJ_BODY, b) : "";
    if (name.empty() || (scaling_ && name != scaled_name_))
    {
        scaling_ = false;
        return;
    }

    mjtNum pos[3], mat[9];
    AxisTies ties;
    if (is_site)
    {
        const mjtNum identity[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
        ties.add(identity, m->site_type[i]);
        mju_copy3(pos, s.site_pos.data() + 3 * i);
        mju_copy(mat, s.site_mat.data() + 9 * i, 9);
    }
    else
    {
        ties = axis_ties(m, b);
        mjtNum axes[4], quat[4];
        scale_axes(m, b, axes);
        mju_copy3(pos, s.xpos.data() + 3 * b);
        mju_mulQuat(quat, s.xquat.data() + 4 * b, axes);
        mju_quat2Mat(mat, quat);
        mju_copy3(scale_pos_, pos);
        mju_copy(scale_mat_, mat, 9);
    }

    const ImVec2 origin(view_rect[0], view_rect[1]), size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    ImVec2 center, ends[3];
    float depth = 0, unused = 0;
    if (!project_point(pos, view, projection, origin, size, center, depth))
    {
        scaling_ = false;
        return;
    }
    const double length = 2.0 * 75 * content_scale_ * depth / (size.y * projection[5]);
    bool seen[3];  // not an axis that points to the camera
    for (int k = 0; k < 3; k++)
    {
        const mjtNum end[3] = {pos[0] + length * mat[k], pos[1] + length * mat[3 + k], pos[2] + length * mat[6 + k]};
        seen[k] = project_point(end, view, projection, origin, size, ends[k], unused)
                  && std::sqrt(ImLengthSqr(ends[k] - center)) > 18 * content_scale_;
    }

    // The handle under the mouse: that of an axis (0 to 2), or the one in the center, for all of them (3)
    const ImGuiIO& io = ImGui::GetIO();
    constexpr int CENTER = 3;
    int hovered = -1;
    if (!scaling_ && ImGui::GetCurrentContext()->HoveredWindow == nullptr && ImGui::IsMousePosValid()
        && ImRect(origin, origin + size).Contains(io.MousePos))
    {
        float nearest = 10 * content_scale_;
        for (int k = 0; k < 3; k++)
            if (seen[k])
                if (const float d = std::sqrt(ImLengthSqr(ImLineClosestPoint(center, ends[k], io.MousePos) - io.MousePos)); d < nearest)
                    nearest = d, hovered = k;
        if (ImLengthSqr(io.MousePos - center) < std::pow(12 * content_scale_, 2))
            hovered = CENTER;
        if (hovered >= 0 && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
        {
            scaling_ = true;
            scale_changed_ = false;
            scaled_name_ = name;
            scale_handle_ = hovered;
            scale_mouse_[0] = io.MousePos.x, scale_mouse_[1] = io.MousePos.y;
            // From the center to the end of the handle. To the right and up, for the one in the center
            const ImVec2 drag = hovered == CENTER ? ImVec2(70, -70) * content_scale_ : ends[hovered] - center;
            scale_drag_[0] = drag.x, scale_drag_[1] = drag.y;
            if (is_site)
                mju_copy3(scaled_site_size_, m->site_size + 3 * i);
        }
    }
    mjtNum factors[3] = {1, 1, 1};
    if (scaling_)
    {
        hovered = scale_handle_;
        const ImVec2 moved = io.MousePos - ImVec2(scale_mouse_[0], scale_mouse_[1]), drag(scale_drag_[0], scale_drag_[1]);
        const double factor = std::clamp(1.0 + (moved.x * drag.x + moved.y * drag.y) / ImLengthSqr(drag), 0.05, 100.0);
        for (int k = 0; k < 3; k++)
            if (hovered == CENTER || hovered == k)
                factors[k] = factor;
        ties.fit(factors);
    }
    gizmo_hovered_ = hovered >= 0;
    if (gizmo_hovered_)
        ImGui::SetNextFrameWantCaptureMouse(true);

    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImU32 highlight = ImGui::GetColorU32(color(SELECTION));
    for (int k = 0; k < 3; k++)
    {
        if (!seen[k])
            continue;
        const ImU32 col = hovered == k || hovered == CENTER ? highlight : AXIS_COLORS[k];
        const ImVec2 end = center + (ends[k] - center) * static_cast<float>(std::min(factors[k], 4.0)), half = ImVec2(5, 5) * content_scale_;
        draw->AddLine(center, end, col, 3.0f * content_scale_);
        draw->AddRectFilled(end - half, end + half, col);
    }
    if (hovered == CENTER)
        draw->AddCircleFilled(center, 12 * content_scale_, ImGui::GetColorU32(color(SELECTION, 0.35f)));

    if (!scaling_)
        return;
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
    {
        scaling_ = false;  // _finish_object_edit() asks for the change
        if (scale_changed_)
            _choose_tool(Tool::SELECT);  // the next click is for another object
        return;
    }
    scale_changed_ = std::any_of(factors, factors + 3, [](const mjtNum& f) { return std::abs(f - 1) >= 1e-6; });
    if (is_site)
    {
        site_.new_shape = true;
        site_.type = mjOBJ_SITE;
        site_.id = i;
        site_.shape = m->site_type[i];
        mju_copy3(site_.size, scaled_site_size_);
        scale_size(site_.shape, factors, site_.size);
        for (mjtNum& half : site_.size)
            half = std::max(half, 1e-4);
        std::copy(m->site_rgba + 4 * i, m->site_rgba + 4 * i + 4, site_.rgba);
        return;
    }
    draft_ = ObjectDraft();
    draft_.edit.action = SceneEdit::Action::SCALE;
    draft_.edit.type = mjOBJ_BODY;
    draft_.edit.name = name;
    std::copy(factors, factors + 3, draft_.edit.size);
    draft_.changed = true;
}

/**
 * @brief _move_guide_label writes the position in the world of the origin of what is being moved, beside the circle of its guide (see
 *        VIEW_OPTION::MOVE_GUIDE), which is a part of the scene.
 */
void MujocoGui::_move_guide_label(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16])
{
    if (!frame.move_guide)
        return;
    const ImVec2 origin(view_rect[0], view_rect[1]), size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    ImVec2 ground;
    float depth = 0;
    const MoveGuide& guide = *frame.move_guide;
    // The surface can be behind the view, e.g., when it looks up
    if (!project_point(guide.ground, view, projection, origin, size, ground, depth)
        && !project_point(guide.point, view, projection, origin, size, ground, depth))
        return;
    auto shown = [&guide](const int& k) { return std::abs(guide.point[k]) < 0.0005 ? 0 : guide.point[k]; };  // without "-0.000"
    char text[128];
    std::snprintf(text, sizeof(text), "X: %.3f  Y: %.3f  Z: %.3f m", shown(0), shown(1), shown(2));
    const ImVec2 padding = ImVec2(4, 2) * content_scale_, text_size = ImGui::CalcTextSize(text);
    // The circle can be out of the view: the position is then at its edge
    const ImVec2 low = origin + padding * 2, high = origin + size - text_size - padding * 2;
    ImVec2 corner = ground + ImVec2(20, 8) * content_scale_;
    corner.x = std::max(low.x, std::min(high.x, corner.x));
    corner.y = std::max(low.y, std::min(high.y, corner.y));
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(corner - padding, corner + text_size + padding, ImGui::GetColorU32(color(BACKGROUND, 0.75f)), 3 * content_scale_);
    draw->AddText(corner, ImGui::GetColorU32(ImGuiCol_Text), text);
}

/**
 * @brief _selection_mark draws the origin of the selected object over the 3D view: an orange point in a white ring, with a circle of red and
 *        white dashes between them if the physics moves it.
 */
void MujocoGui::_selection_mark(const Frame& frame, const float view_rect[4], const float view[16], const float projection[16])
{
    const State& s = frame.state;
    const std::size_t b = static_cast<std::size_t>(std::max(0, selected_body_)), i = static_cast<std::size_t>(std::max(0, object_.id));
    const mjtNum* pos = nullptr;
    bool by_physics = false;
    if (b > 0 && 3 * b + 2 < s.xpos.size())
    {
        pos = s.xpos.data() + 3 * b;
        const int moving = frame.m->body_weldid[b];  // the body that carries it, as in VIEW_MODE::DYNAMIC
        by_physics = moving != 0 && frame.m->body_mocapid[moving] < 0;
    }
    else if (object_.id < 0 || (object_.type == mjOBJ_CAMERA && frame.cam.type == mjCAMERA_FIXED && frame.cam.fixedcamid == object_.id))
        return;
    else if (object_.type == mjOBJ_SITE && 3 * i + 2 < s.site_pos.size())
        pos = s.site_pos.data() + 3 * i;
    else if (object_.type == mjOBJ_CAMERA && 3 * i + 2 < s.camera_pos.size())
        pos = s.camera_pos.data() + 3 * i;
    else if (object_.type == mjOBJ_LIGHT && 3 * i + 2 < s.light_pos.size())
        pos = s.light_pos.data() + 3 * i;
    ImVec2 center;
    float depth = 0;
    if (!pos || !project_point(pos, view, projection, ImVec2(view_rect[0], view_rect[1]),
                               ImVec2(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]), center, depth))
        return;

    ImDrawList* draw = ImGui::GetWindowDrawList();
    const ImU32 white = IM_COL32(255, 255, 255, 230), shade = IM_COL32(0, 0, 0, 90);
    const float ring = 15 * content_scale_, line = 2.5f * content_scale_;
    draw->AddCircle(center, ring, shade, 48, line + 2);  // it is also seen over a white object
    draw->AddCircle(center, ring, white, 48, line);
    if (by_physics)
    {
        constexpr int dashes = 12;
        for (int k = 0; k < dashes; k++)
        {
            draw->PathArcTo(center, 9.5f * content_scale_, 2 * IM_PI * k / dashes, 2 * IM_PI * (k + 1) / dashes, 6);
            draw->PathStroke(k % 2 == 0 ? RECORDING : white, 2 * content_scale_);
        }
    }
    draw->AddCircleFilled(center, 4.5f * content_scale_, IM_COL32(40, 40, 40, 255));
    draw->AddCircleFilled(center, 3.5f * content_scale_, IM_COL32(255, 150, 40, 255));
}

/**
 * @brief _object_overlay draws over the 3D view the axes and the name of the selected object, or the axis of a joint, so
 *        that they are seen also if a body covers them. Their size on the screen is always the same.
 */
void MujocoGui::_object_overlay(const Frame& frame, const float view_rect[4], const float view[16],
                                const float projection[16])
{
    const State& s = frame.state;
    const std::size_t i = static_cast<std::size_t>(std::max(0, object_.id));
    const mjtNum* pos = nullptr;
    const mjtNum* mat = nullptr;  // its axes, or none
    const mjtNum* dir = nullptr;  // a single direction
    if (object_.id < 0 || (object_.type == mjOBJ_CAMERA && frame.cam.type == mjCAMERA_FIXED && frame.cam.fixedcamid == object_.id))
        return;
    if (object_.type == mjOBJ_SITE && 3 * i + 2 < s.site_pos.size())
        pos = s.site_pos.data() + 3 * i, mat = s.site_mat.data() + 9 * i;
    else if (object_.type == mjOBJ_CAMERA && 3 * i + 2 < s.camera_pos.size())
        pos = s.camera_pos.data() + 3 * i, mat = s.camera_mat.data() + 9 * i;
    else if (object_.type == mjOBJ_LIGHT && 3 * i + 2 < s.light_pos.size())
        pos = s.light_pos.data() + 3 * i, dir = s.light_dir.data() + 3 * i;
    else if (object_.type == mjOBJ_JOINT && 3 * i + 2 < s.joint_anchor.size())
        pos = s.joint_anchor.data() + 3 * i, dir = s.joint_axis.data() + 3 * i;
    // The axis that is being edited, where it will be
    mjtNum edited_pos[3], edited_dir[3];
    if (const SceneEdit& edit = draft_.edit; pos && object_.type == mjOBJ_JOINT && (draft_.changed || draft_.sent) && edit.joint.new_axis
        && edit.action == SceneEdit::Action::EDIT_JOINT && edit.name == object_.name && static_cast<int>(s.qpos.size()) >= frame.m->nq)
    {
        mjtNum frame_pos[3], frame_quat[4];
        joint_frame(frame.m, s, object_.id, frame_pos, frame_quat);
        mju_rotVecQuat(edited_pos, edit.pos, frame_quat);
        mju_addTo3(edited_pos, frame_pos);
        mju_rotVecQuat(edited_dir, edit.joint.axis, frame_quat);
        mju_normalize3(edited_dir);
        pos = edited_pos;
        dir = edited_dir;
    }
    if (!pos)
        return;

    const ImVec2 origin(view_rect[0], view_rect[1]);
    const ImVec2 size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    float depth = 0;
    auto project = [&](const mjtNum p[3], ImVec2& point) { return project_point(p, view, projection, origin, size, point, depth); };
    ImVec2 center;
    if (!project(pos, center))
        return;
    const double length = 2.0 * 45 * content_scale_ * depth / (size.y * projection[5]);
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const float line = 2.5f * content_scale_;
    const ImU32 amber = ImGui::GetColorU32(color(SELECTION));
    auto axis = [&](const double direction[3], const double& from, const ImU32& col) {
        const mjtNum a[3] = {pos[0] + from * direction[0], pos[1] + from * direction[1], pos[2] + from * direction[2]};
        const mjtNum b[3] = {pos[0] + length * direction[0], pos[1] + length * direction[1], pos[2] + length * direction[2]};
        ImVec2 start, end;
        if (project(a, start) && project(b, end))
            draw->AddLine(start, end, col, line);
    };
    auto draw_wires = [&](const std::vector<WireStrip>& strips) {
        for (const WireStrip& strip : strips)
            for (std::size_t k = 0; k + 1 < strip.size(); k++)
                if (ImVec2 start, end; project(strip[k].data(), start) && project(strip[k + 1].data(), end))
                    draw->AddLine(start, end, amber, 2 * content_scale_);
    };
    // Its own shape, instead of other axes at the same place as those of the gizmo
    if (object_.type == mjOBJ_CAMERA || (object_.type == mjOBJ_LIGHT && frame.m->light_type[object_.id] != mjLIGHT_IMAGE))
    {
        const mjvGLCamera eye = mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1);
        draw_wires(mat ? camera_wires(frame.m, object_.id, pos, mat, eye) : light_wires(frame.m, object_.id, pos, dir, eye));
    }
    else if (mat)
        for (int k = 0; k < 3; k++)
        {
            const double direction[3] = {mat[k], mat[3 + k], mat[6 + k]};
            axis(direction, 0, AXIS_COLORS[k]);
        }
    else if (const int body = object_body(frame.m, object_.type, i); object_.type == mjOBJ_JOINT && 4 * body + 3 < static_cast<int>(s.xquat.size()))
    {
        mjtNum rotation[9];
        mju_quat2Mat(rotation, s.xquat.data() + 4 * body);
        draw_wires(joint_wires(frame.m, i, pos, dir, rotation, mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1)));
    }
    else if (dir)
        axis(dir, 0, amber);
    if (object_.type == mjOBJ_SITE)
    {
        const mjvGLCamera eye = mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1);
        const std::vector<std::set<SensorKind>> kinds = sensor_kinds(frame.m);
        for (const SensorKind& kind : kinds[i])
            draw_wires(sensor_wires(kind, pos, mat, eye));
    }
    draw->AddCircleFilled(center, 4 * content_scale_, amber);

    const std::string label = object_label(frame.m, static_cast<mjtObj>(object_.type), object_.id, object_kind(object_.type));
    const ImVec2 corner = center + ImVec2(10, 8) * content_scale_, padding = ImVec2(4, 2) * content_scale_;
    draw->AddRectFilled(corner - padding, corner + ImGui::CalcTextSize(label.c_str()) + padding,
                        ImGui::GetColorU32(color(BACKGROUND, 0.75f)), 3 * content_scale_);
    draw->AddText(corner, amber, label.c_str());
}

void MujocoGui::_harness_section(const Harness& shown)
{
    static const char* const xyz[3] = {"X", "Y", "Z"};
    Harness harness = shown;
    bool changed = ImGui::Checkbox("Holds the body", &harness.enabled);

    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Type");
    ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
    ImGui::SetNextItemWidth(-FLT_MIN);
    int type = harness.spring ? 1 : 0;
    if (ImGui::Combo("##type", &type, "Rope (only pulls)\0Spring (pulls and pushes)\0"))
    {
        harness.spring = type == 1;
        changed = true;
    }
    changed |= scalar_row("Length", &harness.length, 0.005f, "%.3f m");
    changed |= scalar_row("Stiffness", &harness.stiffness, 1.0f, "%.1f N/m");
    changed |= scalar_row("Damping", &harness.damping, 1.0f, "%.1f N s/m");
    changed |= scalar_row("Swing damp.", &harness.swing_damping, 0.01f, "%.2f 1/s");
    EditState anchor;
    edit_row("Anchor", harness.anchor, 3, xyz, AXIS_COLORS, 0.005f, "%.3f", anchor);
    changed |= anchor.edited;

    // How far the attachment point is from the anchor, and whether the harness pulls
    mjtNum offset[3];
    mju_sub3(offset, harness.anchor, harness.point);
    const double distance = mju_norm3(offset);
    const char* status = !harness.enabled ? "released"
                         : distance > harness.length ? "taut"
                         : harness.spring ? "compressed" : "slack";
    ImGui::TextDisabled("Distance to the anchor: %.3f m (%s)", distance, status);

    if (changed)
    {
        harness_.changed = true;
        harness_.harness = harness;
    }
}

/**
 * @brief _trails_section adds, edits and removes the trails of a body and of its sites. The trails that the program
 *        added to them are also listed, to hide them.
 */
void MujocoGui::_trails_section(const Frame& frame, const int& b)
{
    const mjModel* m = frame.m;
    auto trails_of = [&](const bool& of_site, const int& id) {
        const char* name = mj_id2name(m, of_site ? mjOBJ_SITE : mjOBJ_BODY, id);
        ImGui::PushID(of_site ? id + m->nbody : id);
        const Trajectory* shown = nullptr;
        for (const Trajectory& t : frame.trajectories)
            if (t.of_gui && t.of_site == of_site && t.source_id == id)
                shown = &t;

        // The trails follow their body or site by its name
        ImGui::BeginDisabled(!name);
        bool active = shown != nullptr;
        const std::string label = of_site ? "Site " + std::string(name ? name : "(unnamed)") : "Body";
        if (ImGui::Checkbox(label.c_str(), &active))
        {
            static const std::array<float, 4> colors[] = {
                {1.0f, 0.55f, 0.1f, 1.0f}, {0.2f, 0.85f, 1.0f, 1.0f}, {0.4f, 0.9f, 0.35f, 1.0f},
                {1.0f, 0.35f, 0.65f, 1.0f}, {1.0f, 0.9f, 0.2f, 1.0f}, {0.7f, 0.55f, 1.0f, 1.0f}};
            const std::string trail = gui_trail_name(of_site, name);
            if (active)
            {
                const std::array<float, 4>& c = colors[trails_added_++ % IM_ARRAYSIZE(colors)];
                _call([trail, of_site, source = std::string(name), rgba = Eigen::Vector4d(c[0], c[1], c[2], c[3])]
                      (Simulator& sim) {
                    int max_points;
                    double min_distance;
                    trail_points(1, max_points, min_distance);
                    sim.add_trail_trajectory(trail, source, of_site ? Simulator::TRAIL_SOURCE::SITE
                                                                    : Simulator::TRAIL_SOURCE::BODY,
                                             max_points, min_distance, rgba, 2);
                }, "The trail was not added");
            }
            else
                _call([trail](Simulator& sim) { sim.remove_trajectory(trail); }, "The trail was not removed");
        }
        ImGui::EndDisabled();
        if (!name && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("It has no name in the model.");

        if (shown)
        {
            Trajectory trail = *shown;
            ImGui::Indent();
            bool changed = ImGui::ColorEdit4("##color", trail.rgba.data(),
                                             ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_AlphaBar);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Color");
            ImGui::SameLine();
            const float width = 0.5f * (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x);
            ImGui::SetNextItemWidth(width);
            const bool is_air = trail.style == Simulator::TRAIL_STYLE::AIR;
            if (is_air)
            {
                float radius = 100*trail.radius;
                if (ImGui::SliderFloat("##radius", &radius, 0.5f, 50, "%.1f cm", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp))
                {
                    trail.radius = radius/100;
                    changed = true;
                }
            }
            else
                changed |= ImGui::SliderFloat("##width", &trail.line_width, 1, 10, "%.0f px", ImGuiSliderFlags_AlwaysClamp);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(is_air ? "Radius of the rings where they start: about that of the object" : "Line width");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(width);
            changed |= ImGui::SliderFloat("##length", &trail.length, 0.1f, 50, "%.1f m",
                                          ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Length of the trail");
            int style = is_air ? 1 : 0;
            ImGui::SetNextItemWidth(ImGui::CalcTextSize("Line").x + ImGui::GetFrameHeight() + 4*ImGui::GetStyle().FramePadding.x);
            if (ImGui::Combo("##style", &style, "Line\0Air\0"))
            {
                trail.style = style == 1 ? Simulator::TRAIL_STYLE::AIR : Simulator::TRAIL_STYLE::LINE;
                changed = true;
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Air: transparent rings that bend what is behind them, as those of a bullet in slow motion");
            if (is_air)
            {
                ImGui::SameLine();
                ImGui::SetNextItemWidth(width);
                changed |= ImGui::SliderFloat("##duration", &trail.duration, 0.05f, 10, "%.2f s", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("How long the air moves, in simulation time");
            }
            ImGui::SameLine();
            if (changed)
                trajectory_ = {true, trail};
            if (ImGui::Button("Clear"))
                _call([name = trail.name](Simulator& sim) { sim.clear_trajectory(name); });
            ImGui::Unindent();
        }
        for (const Trajectory& t : frame.trajectories)
        {
            if (t.of_gui || !t.is_trail || t.of_site != of_site || t.source_id != id)
                continue;
            bool visible = !t.hidden;
            if (ImGui::Checkbox((t.name + " (of the program)").c_str(), &visible))
                _call([name = t.name, visible](Simulator& sim) { sim.set_trajectory_visible(name, visible); });
        }
        ImGui::PopID();
    };

    trails_of(false, b);
    for (int i = 0; i < m->nsite; i++)
        if (m->site_bodyid[i] == b && mj_id2name(m, mjOBJ_SITE, i))
            trails_of(true, i);
}

void MujocoGui::trail_points(const float& length, int& max_points, double& min_distance)
{
    min_distance = std::max(0.002, length / 2000.0);
    max_points = static_cast<int>(std::lround(std::max(0.01f, length) / min_distance)) + 1;
}

/**
 * @brief _trajectories_section lists all the lines, of the program and of the GUI, to hide them.
 */
void MujocoGui::_trajectories_section(const Frame& frame)
{
    if (frame.trajectories.empty())
    {
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        ImGui::TextWrapped("None. Add a trail to a body in the Properties panel.");
        ImGui::PopStyleColor();
        return;
    }

    const bool any_visible = std::any_of(frame.trajectories.begin(), frame.trajectories.end(),
                                         [](const Trajectory& t) { return !t.hidden; });
    bool visible = any_visible;
    if (ImGui::Checkbox("Show", &visible))
        _call([visible](Simulator& sim) { sim.set_trajectories_visible(visible); });
    ImGui::SameLine();
    if (ImGui::Button("Clear trails"))
        _call([](Simulator& sim) { sim.clear_trails(); });
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The trails start again from where their bodies are");

    if (!ImGui::TreeNodeEx("##trajectories", ImGuiTreeNodeFlags_SpanAvailWidth, "Lines (%zu)",
                           frame.trajectories.size()))
        return;
    for (std::size_t i = 0; i < frame.trajectories.size(); i++)
    {
        const Trajectory& t = frame.trajectories[i];
        ImGui::PushID(static_cast<int>(i));
        const float size = ImGui::GetFrameHeight();
        ImGui::ColorButton("##color", ImVec4(t.rgba[0], t.rgba[1], t.rgba[2], 1),
                           ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoDragDrop, ImVec2(0.4f * size, size));
        ImGui::SameLine();
        bool shown = !t.hidden;
        const std::string label = t.of_gui ? t.name.substr(gui_trail_name(t.of_site, "").size()) : t.name;
        if (ImGui::Checkbox(label.c_str(), &shown))
            _call([name = t.name, shown](Simulator& sim) { sim.set_trajectory_visible(name, shown); });
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s, %s", t.is_trail ? "Trail" : "Trajectory",
                              t.of_gui ? "added in the GUI" : "added by the program");
        ImGui::PopID();
    }
    ImGui::TreePop();
}

/**
 * @brief _effects_section has a checkbox for each smoke, flame, laser, arrow, text, zone, ghost or point cloud of the program, and its intensity if there is an input for it.
 *        Nothing if there are none.
 */
void MujocoGui::_effects_section(const char* title, const std::vector<Effect>& effects, const char* tooltip,
                                 void (Simulator::*set_enabled)(const std::string&, const bool&), EffectInput* input)
{
    if (effects.empty())
        return;
    ImGui::SeparatorText(title);
    ImGui::PushID(title);
    for (const Effect& effect : effects)
    {
        ImGui::PushID(effect.name.c_str());
        bool enabled = effect.enabled;
        if (ImGui::Checkbox(effect.name.c_str(), &enabled))
            _call([name = effect.name, enabled, set_enabled](Simulator& sim) { (sim.*set_enabled)(name, enabled); });
        ImGui::SetItemTooltip("%s", tooltip);
        if (input)
        {
            ImGui::Indent();
            float intensity = effect.intensity;
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::SliderFloat("##intensity", &intensity, 0, 1, "Intensity %.2f", ImGuiSliderFlags_AlwaysClamp))
                *input = {true, effect.name, intensity};
            ImGui::Unindent();
        }
        ImGui::PopID();
    }
    ImGui::PopID();
}

void MujocoGui::_select_measurement(const std::string& name)
{
    deselect();
    selected_measurement_ = name;
}

/**
 * @brief _update_measurement forgets the selected measurement if it was removed, and selects the one that was just added with the ruler.
 */
void MujocoGui::_update_measurement(const Frame& frame)
{
    measurement_names_.clear();
    for (const Measurement& measurement : frame.measurements)
        measurement_names_.push_back(measurement.name);
    auto exists = [this](const std::string& name) {
        return std::find(measurement_names_.begin(), measurement_names_.end(), name) != measurement_names_.end(); };
    if (!new_measurement_.empty() && exists(new_measurement_))
    {
        _select_measurement(std::exchange(new_measurement_, ""));
        reveal_selection_ = true;
    }
    if (!exists(selected_measurement_))
        selected_measurement_.clear();
}

/**
 * @brief _measurement_nodes lists the measurements in the Scene panel, below the tree, since they are between two bodies, not on one: all in a group,
 *        and each one with shortcuts to its two bodies. In a search, they are a flat list.
 */
void MujocoGui::_measurement_nodes(const Frame& frame)
{
    if (!show_tree_measurements_ || frame.measurements.empty())
        return;
    const bool searching = filter_[0] != 0;
    const float icon = 0.85f * ImGui::GetFontSize();
    const int spaces = static_cast<int>(std::ceil((icon + 0.35f * ImGui::GetFontSize()) / ImGui::CalcTextSize(" ").x));
    ImDrawList* draw = ImGui::GetWindowDrawList();
    // The place of the icon of the next node
    auto icon_center = [&]() {
        return ImGui::GetCursorScreenPos() + ImVec2(ImGui::GetTreeNodeToLabelSpacing() + 0.5f * icon, 0.5f * ImGui::GetTextLineHeight());
    };
    ImGui::PushID("measurements");
    if (!searching)
    {
        if (reveal_selection_ && !selected_measurement_.empty())
            ImGui::SetNextItemOpen(true);
        const ImVec2 center = icon_center();
        _scene_row();
        const bool is_open = ImGui::TreeNodeEx("##group", ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth, "%*sMeasurements", spaces, "");
        ImGui::SetItemTooltip("The distances of the ruler (M), and of the program");
        if (ImGui::BeginPopupContextItem("##menu"))
        {
            const bool any_shown = std::any_of(frame.measurements.begin(), frame.measurements.end(), [](const Measurement& x) { return x.enabled; });
            if (ImGui::MenuItem(any_shown ? "Hide all" : "Show all"))
                _call([names = measurement_names_, any_shown](Simulator& sim) {
                    for (const std::string& name : names)
                        sim.set_measurement_visible(name, !any_shown);
                });
            if (ImGui::MenuItem("Delete all"))
                _call([names = measurement_names_](Simulator& sim) {
                    for (const std::string& name : names)
                        sim.remove_measurement(name);
                });
            ImGui::SetItemTooltip("The objects stay");
            ImGui::EndPopup();
        }
        const ImU32 gray = object_color(mjOBJ_BODY);
        draw_ruler(draw, center, 0.42f * icon, gray, gray);
        ImGui::SameLine();
        ImGui::TextDisabled("(%zu)", frame.measurements.size());
        if (!is_open)
        {
            ImGui::PopID();
            return;
        }
    }
    for (const Measurement& measurement : frame.measurements)
    {
        const std::string& name = measurement.name;
        const std::string pair = measurement.body + " - " + measurement.other_body;
        if (searching && !contains_case_insensitive(name, filter_) && !contains_case_insensitive(pair, filter_))
            continue;
        const bool selected = name == selected_measurement_;
        ImGui::PushID(name.c_str());
        const ImVec2 center = icon_center();
        const ImGuiTreeNodeFlags kind = searching ? ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen
                                                  : ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_OpenOnDoubleClick;
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(measurement.distance ? ImGuiCol_Text : ImGuiCol_TextDisabled));
        _scene_row();
        const bool is_open = ImGui::TreeNodeEx("##node", kind | ImGuiTreeNodeFlags_SpanAvailWidth | (selected ? ImGuiTreeNodeFlags_Selected : 0),
                                               "%*s%s", spaces, "", name.c_str());
        ImGui::PopStyleColor();
        if (ImGui::IsItemClicked() && !ImGui::IsItemToggledOpen())
            _select_measurement(name);
        if (selected && reveal_selection_)
            ImGui::SetScrollHereY(0.5f);
        ImGui::SetItemTooltip("Distance from %s to %s%s", measurement.body.c_str(), measurement.other_body.c_str(),
                              measurement.distance ? "" : "\nIt is hidden");
        if (ImGui::BeginPopupContextItem("##menu"))
        {
            if (ImGui::MenuItem(measurement.enabled ? "Hide" : "Show"))
                _call([name, flag = !measurement.enabled](Simulator& sim) { sim.set_measurement_visible(name, flag); });
            if (ImGui::MenuItem("Delete", "Del"))
                _call([name](Simulator& sim) { sim.remove_measurement(name); });
            ImGui::EndPopup();
        }
        const auto& c = measurement.rgba;
        const ImU32 ink = ImGui::GetColorU32(ImVec4(c[0], c[1], c[2], measurement.distance ? 1.0f : 0.4f));
        draw_ruler(draw, center, 0.42f * icon, ink, ink);
        // The names of the ruler already say it
        const std::string details = (name.compare(0, pair.size(), pair) == 0 ? "" : pair + "  ")
                                    + (measurement.distance ? distance_label(*measurement.distance) : "hidden");
        ImGui::SameLine();
        ImGui::TextDisabled("%s", details.c_str());
        if (is_open && !searching)
        {
            // They are not on the measurement, as the children of the tree: they are fainter, with the arrow of a shortcut
            const ImU32 faint = ImGui::GetColorU32(ImGuiCol_TextDisabled);
            for (const auto& [id, body] : {std::make_pair(0, &measurement.body), std::make_pair(1, &measurement.other_body)})
            {
                const int b = mj_name2id(frame.m, mjOBJ_BODY, body->c_str());
                const ImVec2 place = icon_center();
                ImGui::PushID(id);
                ImGui::PushStyleColor(ImGuiCol_Text, faint);
                _scene_row();
                ImGui::TreeNodeEx("##shortcut", ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_SpanAvailWidth,
                                  "%*s%s", spaces, "", body->c_str());
                ImGui::PopStyleColor();
                if (ImGui::IsItemClicked() && b >= 0)
                {
                    _select(frame.m, mjOBJ_BODY, b);
                    reveal_after_search_ = true;  // in the tree, which was already drawn
                }
                ImGui::SetItemTooltip("%s of the two measured objects\nClick: select it in the tree", id == 0 ? "The first" : "The second");
                const float r = 0.36f * icon, line = std::max(1.0f, 0.1f * icon);
                const ImVec2 points[] = {place + ImVec2(-r, -r), place + ImVec2(-r, 0.35f * r), place + ImVec2(0.4f * r, 0.35f * r)};
                draw->AddPolyline(points, 3, faint, line);
                draw->AddTriangleFilled(place + ImVec2(0.3f * r, -0.4f * r), place + ImVec2(1.2f * r, 0.35f * r), place + ImVec2(0.3f * r, 1.1f * r), faint);
                ImGui::PopID();
            }
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
    if (!searching)
        ImGui::TreePop();
    ImGui::PopID();
}

/**
 * @brief _measurement_properties shows the properties of the selected measurement.
 */
void MujocoGui::_measurement_properties(const Frame& frame, const Measurement& measurement)
{
    const std::string& name = measurement.name;
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.2f);
    ImGui::TextUnformatted(name.c_str());
    ImGui::PopFont();
    ImGui::TextDisabled("Measurement");
    ImGui::Spacing();
    _element_layer(frame.layers, Simulator::LAYER_ELEMENT::MEASUREMENT, name.c_str());

    auto label = [](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
    };
    ImGui::PushID(name.c_str());
    // The two bodies, to select them
    for (const auto& [text, body] : {std::make_pair("From", &measurement.body), std::make_pair("To", &measurement.other_body)})
    {
        label(text);
        const int b = mj_name2id(frame.m, mjOBJ_BODY, body->c_str());
        ImGui::PushID(text);
        if (ImGui::TextLink(body->c_str()) && b >= 0)
        {
            _select(frame.m, mjOBJ_BODY, b);
            reveal_selection_ = true;
        }
        if (measurement.type == Simulator::MEASUREMENT::SURFACES)
        {
            using Scope = Simulator::BODY_SCOPE;
            auto scopes = measurement.scopes;
            auto& end = body == &measurement.body ? scopes.from : scopes.to;
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ImGui::GetFontSize() * 6.0f);
            const float width = ImGui::GetContentRegionAvail().x * 0.5f;
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
            for (const auto scope : {Scope::BODY, Scope::BRANCH})
            {
                if (scope == Scope::BRANCH)
                    ImGui::SameLine(0, 0);
                const bool active = scope == end;
                if (active)
                    ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_Header));
                if (ImGui::Button(scope == Scope::BODY ? "Body##scope" : "Branch##scope", ImVec2(width, 0)) && !active)
                {
                    end = scope;
                    _call([name, scopes](Simulator& sim) { sim.set_measurement_scopes(name, scopes.from, scopes.to); },
                          "The measurement was not changed");
                }
                if (active)
                    ImGui::PopStyleColor();
                ImGui::SetItemTooltip("%s", scope == Scope::BODY ? "Only this body" :
                                      "Include children unless the other end is in this branch");
            }
            ImGui::PopStyleVar();
        }
        ImGui::PopID();
    }
    label("Distance");
    ImGui::TextUnformatted(measurement.distance ? distance_label(*measurement.distance).c_str() : "Hidden");
    label("Between");
    _measurement_type(measurement);
    label("Color");
    std::array<float, 4> rgba = measurement.rgba;
    if (ImGui::ColorEdit4("##color", rgba.data(), ImGuiColorEditFlags_AlphaBar | ImGuiColorEditFlags_AlphaPreviewHalf))
    {
        Eigen::Vector4d color;
        for (int k = 0; k < 4; k++)
            color(k) = std::clamp(rgba[k], 0.0f, 1.0f);
        _call([name, color](Simulator& sim) { sim.set_measurement_color(name, color); });
    }
    label("Shown");
    bool enabled = measurement.enabled;
    if (ImGui::Checkbox("##shown", &enabled))
        _call([name, enabled](Simulator& sim) { sim.set_measurement_visible(name, enabled); });
    ImGui::Spacing();
    if (property_button("Delete"))
        _call([name](Simulator& sim) { sim.remove_measurement(name); });
    ImGui::SetItemTooltip("Del. The two objects stay");
    ImGui::PopID();
}

void MujocoGui::_measurement_type(const Measurement& measurement)
{
    int type = measurement.type == Simulator::MEASUREMENT::ORIGINS;
    if (ImGui::Combo("##type", &type, "Surfaces\0Origins\0"))
        _call([name = measurement.name, type](Simulator& sim) {
            sim.set_measurement_type(name, type ? Simulator::MEASUREMENT::ORIGINS : Simulator::MEASUREMENT::SURFACES);
        }, "The measurement was not changed");
    ImGui::SetItemTooltip("Surfaces: the shortest distance between them, with what is attached to each one. It is negative if they overlap.\n"
                          "Origins: from the origin of one to that of the other");
}

//--------------------------------------------------------------------------------------------------
// Callouts and texts on the screen
//--------------------------------------------------------------------------------------------------

template<typename T>
void MujocoGui::_set_caption(const CaptionId& id, void (Simulator::*of_callout)(const std::string&, const T&),
                             void (Simulator::*of_text)(const std::string&, const T&), const T& value)
{
    _call([name = id.name, function = id.is_callout ? of_callout : of_text, value](Simulator& sim) { (sim.*function)(name, value); },
          "The text was not changed");
}

void MujocoGui::_show_caption(const CaptionId& id, const bool& flag)
{
    _set_caption<bool>(id, &Simulator::set_callout_visible, &Simulator::set_screen_text_visible, flag);
}

void MujocoGui::_remove_caption(const CaptionId& id)
{
    _call([id](Simulator& sim) { id.is_callout ? sim.remove_callout(id.name) : sim.remove_screen_text(id.name); });
}

void MujocoGui::_select_caption(const CaptionId& id)
{
    deselect();
    selected_caption_ = id;
}

/**
 * @brief _update_caption forgets the selected callout or text if it was removed, and selects the one that was just added here.
 */
void MujocoGui::_update_caption(const Frame& frame)
{
    caption_ids_.clear();
    for (const Caption& caption : frame.captions)
        caption_ids_.push_back(caption.id);
    auto exists = [this](const CaptionId& id) { return std::find(caption_ids_.begin(), caption_ids_.end(), id) != caption_ids_.end(); };
    if (!new_caption_.name.empty() && exists(new_caption_))
    {
        _select_caption(std::exchange(new_caption_, CaptionId()));
        reveal_selection_ = true;
        show_properties_ = focus_caption_text_ = true;
    }
    if (!exists(selected_caption_))
        selected_caption_ = CaptionId();
    if (!exists(dragged_caption_))
        dragged_caption_ = CaptionId();
}

namespace
{
/// The name for a new callout or text: this one, or with a number if there is one with it
std::string free_caption_name(const std::vector<MujocoGui::Caption>& captions, const bool& is_callout, const std::string& name)
{
    std::string free = name;
    auto is_used = [&]() {
        return std::any_of(captions.begin(), captions.end(), [&](const auto& c) { return c.id.is_callout == is_callout && c.id.name == free; }); };
    for (int i = 2; is_used(); i++)
        free = name + " " + std::to_string(i);
    return free;
}

/// Moves the place of a new one down while there is another one there
Eigen::Vector2d free_caption_place(const std::vector<MujocoGui::Caption>& captions, Eigen::Vector2d place)
{
    auto is_used = [&]() {
        return std::any_of(captions.begin(), captions.end(), [&](const auto& c) {
            return std::abs(c.position[0] - place(0)) < 0.1 && std::abs(c.position[1] - place(1)) < 0.06; });
    };
    for (int i = 0; i < 10 && is_used(); i++)
        place(1) = place(1) > 0.8 ? 0.12 : place(1) + 0.08;
    return place;
}
}  // namespace

/**
 * @brief _add_callout adds a callout to a body or a site, whose text is its name, next to where it is seen.
 */
void MujocoGui::_add_callout(const Frame& frame, const int& type, const int& id)
{
    const mjModel* m = frame.m;
    const char* object = mj_id2name(m, type, id);
    if (!object)
        return;
    const bool is_site = type == mjOBJ_SITE;
    const int body = object_body(m, type, id);
    // On the side with more room
    Eigen::Vector2d place(0.75, 0.25);
    if (3 * body + 2 < static_cast<int>(frame.state.xpos.size()) && view_size_[0] > 0 && view_size_[1] > 0)
    {
        float view[16], projection[16], depth = 0;
        camera_matrices(mjv_averageCamera(frame.scn.camera, frame.scn.camera + 1), view_size_[0] / view_size_[1], view, projection);
        ImVec2 point;
        if (project_point(frame.state.xpos.data() + 3 * body, view, projection, ImVec2(0, 0), ImVec2(1, 1), point, depth))
            place = {std::clamp(point.x + (point.x > 0.5f ? -0.25 : 0.25), 0.12, 0.88), std::clamp(point.y - 0.25, 0.15, 0.85)};
    }
    place = free_caption_place(frame.captions, place);
    const std::string name = free_caption_name(frame.captions, true, object);
    new_caption_ = {true, name};
    // A whole robot, if it is its base
    const bool with_children = !is_site && m->body_parentid[body] == 0 && body + 1 < m->nbody && m->body_parentid[body + 1] == body;
    _call([name, object = std::string(object), is_site, place, with_children](Simulator& sim) {
        sim.add_callout(name, object, is_site ? Simulator::TRAIL_SOURCE::SITE : Simulator::TRAIL_SOURCE::BODY, object, place);
        sim.set_callout_with_children(name, with_children);
        sim.set_layer_visible(sim.get_layer(Simulator::LAYER_ELEMENT::CALLOUT, name), true);  // it was just asked for
    }, "The callout was not added");
}

void MujocoGui::_add_screen_text(const Frame& frame)
{
    const Eigen::Vector2d place = free_caption_place(frame.captions, {0.5, 0.15});  // below the bar of the view modes
    const std::string name = free_caption_name(frame.captions, false, "text");
    new_caption_ = {false, name};
    _call([name, place](Simulator& sim) {
        sim.add_screen_text(name, "Text", place, 48);
        sim.set_layer_visible(sim.get_layer(Simulator::LAYER_ELEMENT::SCREEN_TEXT, name), true);
    }, "The text was not added");
}

/**
 * @brief _add_text_menu adds a callout to what is selected, or a text on the screen.
 */
void MujocoGui::_add_text_menu(const Frame& frame)
{
    const mjModel* m = frame.m;
    const bool is_site = object_.id >= 0 && object_.type == mjOBJ_SITE;
    const int type = is_site ? mjOBJ_SITE : mjOBJ_BODY, id = is_site ? object_.id : _body_to_add(m);
    const bool is_selected = is_site || id > 0;
    const bool valid = is_selected && mj_id2name(m, type, id);
    if (valid)
        ImGui::TextDisabled("For %s", mj_id2name(m, type, id));
    if (add_item(AddIcon::CALLOUT, mjOBJ_UNKNOWN, "Callout", valid))
        _add_callout(frame, type, id);
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", valid ? "A text with a line to the selected object, which has a frame around it. They follow it"
                                : is_selected ? "It has no name in the model" : "Select the object first");
    if (add_item(AddIcon::TEXT, mjOBJ_UNKNOWN, "Text on the screen"))
        _add_screen_text(frame);
    ImGui::SetItemTooltip("It stays in its place, e.g., a title");
}

/**
 * @brief _caption_nodes lists the callouts and the texts on the screen in the Scene panel, below the tree. In a search, they are a flat list.
 */
void MujocoGui::_caption_nodes(const Frame& frame)
{
    if (!show_tree_captions_ || frame.captions.empty())
        return;
    const bool searching = filter_[0] != 0;
    const float icon = 0.85f * ImGui::GetFontSize();
    const int spaces = static_cast<int>(std::ceil((icon + 0.35f * ImGui::GetFontSize()) / ImGui::CalcTextSize(" ").x));
    ImDrawList* draw = ImGui::GetWindowDrawList();
    auto icon_corner = [&]() {
        return ImGui::GetCursorScreenPos() + ImVec2(ImGui::GetTreeNodeToLabelSpacing(), 0.5f * (ImGui::GetTextLineHeight() - icon));
    };
    ImGui::PushID("captions");
    if (!searching)
    {
        if (reveal_selection_ && !selected_caption_.name.empty())
            ImGui::SetNextItemOpen(true);
        const ImVec2 corner = icon_corner();
        _scene_row();
        const bool is_open = ImGui::TreeNodeEx("##group", ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth, "%*sCallouts and texts", spaces, "");
        if (ImGui::BeginPopupContextItem("##menu"))
        {
            const bool any_shown = std::any_of(frame.captions.begin(), frame.captions.end(), [](const Caption& c) { return c.enabled; });
            if (ImGui::MenuItem(any_shown ? "Hide all" : "Show all"))
                for (const CaptionId& id : caption_ids_)
                    _show_caption(id, !any_shown);
            if (ImGui::MenuItem("Delete all"))
                for (const CaptionId& id : caption_ids_)
                    _remove_caption(id);
            ImGui::SetItemTooltip("The objects stay");
            ImGui::EndPopup();
        }
        draw_add_icon(draw, AddIcon::CALLOUT, mjOBJ_UNKNOWN, corner, icon);
        ImGui::SameLine();
        ImGui::TextDisabled("(%zu)", frame.captions.size());
        if (!is_open)
        {
            ImGui::PopID();
            return;
        }
    }
    for (const Caption& caption : frame.captions)
    {
        const std::string& name = caption.id.name;
        if (searching && !contains_case_insensitive(name, filter_) && !contains_case_insensitive(caption.text, filter_))
            continue;
        const bool selected = caption.id == selected_caption_;
        ImGui::PushID(caption.id.is_callout);
        ImGui::PushID(name.c_str());
        const ImVec2 corner = icon_corner();
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(caption.enabled ? ImGuiCol_Text : ImGuiCol_TextDisabled));
        _scene_row();
        ImGui::TreeNodeEx("##node", ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_SpanAvailWidth
                                    | (selected ? ImGuiTreeNodeFlags_Selected : 0), "%*s%s", spaces, "", name.c_str());
        ImGui::PopStyleColor();
        if (ImGui::IsItemClicked())
            _select_caption(caption.id);
        if (selected && reveal_selection_)
            ImGui::SetScrollHereY(0.5f);
        const std::string kind = caption.id.is_callout ? "Callout of " + caption.source_name : "Text on the screen";
        ImGui::SetItemTooltip("%s%s", kind.c_str(), caption.enabled ? "" : "\nIt is hidden");
        if (ImGui::BeginPopupContextItem("##menu"))
        {
            if (ImGui::MenuItem(caption.enabled ? "Hide" : "Show"))
                _show_caption(caption.id, !caption.enabled);
            if (ImGui::MenuItem("Delete", "Del"))
                _remove_caption(caption.id);
            ImGui::EndPopup();
        }
        draw_add_icon(draw, caption.id.is_callout ? AddIcon::CALLOUT : AddIcon::TEXT, mjOBJ_UNKNOWN, corner, icon);
        // Its first line, if the name does not say it
        const std::string line = caption.text.substr(0, caption.text.find('\n'));
        if (line != name)
        {
            ImGui::SameLine();
            ImGui::TextDisabled("%s", line.c_str());
        }
        ImGui::PopID();
        ImGui::PopID();
    }
    if (!searching)
        ImGui::TreePop();
    ImGui::PopID();
}

/**
 * @brief _caption_font chooses one of the fonts of the library, or a file.
 */
void MujocoGui::_caption_font(const Caption& caption)
{
    using FONT = Simulator::FONT;
    const std::pair<FONT, const char*> fonts[] = {{FONT::SANS, "Sans"}, {FONT::CONDENSED, "Condensed"}, {FONT::SERIF, "Serif"},
                                                  {FONT::MONO, "Mono"}, {FONT::HANDWRITTEN, "Handwritten"}};
    std::string current = std::filesystem::path(caption.font_file).filename().string();
    for (const auto& [font, label] : fonts)
        if (caption.font == font)
            current = label;
    if (ImGui::BeginCombo("##font", current.c_str()))
    {
        for (const auto& [font, label] : fonts)
            if (ImGui::Selectable(label, caption.font == font))
                _set_caption<FONT>(caption.id, &Simulator::set_callout_font, &Simulator::set_screen_text_font, font);
        ImGui::Separator();
        if (ImGui::Selectable("From a file...", caption.font == FONT::CUSTOM))
        {
            font_of_ = caption.id;
            _open_file_dialog(FileRequest::Action::FONT, std::filesystem::path(caption.font_file).parent_path().string(), "");
        }
        ImGui::EndCombo();
    }
    else if (caption.font == FONT::CUSTOM)
        ImGui::SetItemTooltip("%s", caption.font_file.c_str());
}

/**
 * @brief _caption_properties shows the properties of the selected callout or text on the screen.
 */
void MujocoGui::_caption_properties(const Frame& frame, const Caption& caption)
{
    const CaptionId& id = caption.id;
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 1.2f);
    ImGui::TextUnformatted(id.name.c_str());
    ImGui::PopFont();
    ImGui::TextDisabled("%s", id.is_callout ? "Callout" : "Text on the screen");
    ImGui::Spacing();
    _element_layer(frame.layers, id.is_callout ? Simulator::LAYER_ELEMENT::CALLOUT : Simulator::LAYER_ELEMENT::SCREEN_TEXT, id.name.c_str());

    auto label = [](const char* text) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(text);
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
    };
    ImGui::PushID(id.is_callout);
    ImGui::PushID(id.name.c_str());
    label("Text");
    // The program can change it, but not while it is written here
    if (ImGui::GetActiveID() != ImGui::GetID("##text"))
        std::snprintf(caption_text_, sizeof(caption_text_), "%s", caption.text.c_str());
    if (focus_caption_text_ && ImGui::GetActiveID() != ImGui::GetID("##text"))
        ImGui::SetKeyboardFocusHere();
    if (ImGui::InputTextMultiline("##text", caption_text_, sizeof(caption_text_), ImVec2(-FLT_MIN, 3.5f * ImGui::GetTextLineHeight())))
        _set_caption<std::string>(id, &Simulator::set_callout_text, &Simulator::set_screen_text, caption_text_);
    // ImGuiInputTextFlags_AutoSelectAll is only for one line
    if (focus_caption_text_ && ImGui::GetActiveID() == ImGui::GetID("##text"))
    {
        if (ImGuiInputTextState* state = ImGui::GetInputTextState(ImGui::GetID("##text")))
            state->SelectAll();
        focus_caption_text_ = false;
    }
    if (id.is_callout)
    {
        label("Object");
        const int type = caption.source == Simulator::TRAIL_SOURCE::SITE ? mjOBJ_SITE : mjOBJ_BODY;
        const int object = caption.source == Simulator::TRAIL_SOURCE::REFERENCE_FRAME ? -1 : mj_name2id(frame.m, type, caption.source_name.c_str());
        if (object < 0)
            ImGui::TextUnformatted(caption.source_name.c_str());
        else if (ImGui::TextLink(caption.source_name.c_str()))
        {
            _select(frame.m, type, object);
            reveal_selection_ = true;
        }
        label("Style");
        using STYLE = Simulator::CALLOUT_STYLE;
        struct Style
        {
            STYLE style;
            const char *name, *help;
        };
        constexpr Style STYLES[] = {{STYLE::FRAME, "Frame", "The corners of a frame around the object, and all the text with its color"},
                                    {STYLE::CARD, "Card", "The text on a dark card, with a bar of its color"},
                                    {STYLE::UNDERLINE, "Underline", "The text with a line of its color, without a card"},
                                    {STYLE::LABEL, "Label", "The first line on a dark card, and the others on a label of its color"}};
        const Style* current = std::find_if(std::begin(STYLES), std::end(STYLES), [&](const Style& s) { return s.style == caption.style; });
        if (ImGui::BeginCombo("##style", current != std::end(STYLES) ? current->name : ""))
        {
            for (const Style& s : STYLES)
            {
                if (ImGui::Selectable(s.name, s.style == caption.style))
                    _call([name = id.name, style = s.style](Simulator& sim) { sim.set_callout_style(name, style); });
                ImGui::SetItemTooltip("%s", s.help);
            }
            ImGui::EndCombo();
        }
        if (caption.source == Simulator::TRAIL_SOURCE::BODY && caption.style == STYLE::FRAME)
        {
            label("Frame");
            bool with_children = caption.with_children;
            if (ImGui::Checkbox("With its children", &with_children))
                _call([name = id.name, with_children](Simulator& sim) { sim.set_callout_with_children(name, with_children); });
            ImGui::SetItemTooltip("Around what hangs from the body too, e.g., a whole robot");
        }
    }
    label("Font");
    _caption_font(caption);
    label("Size");
    float font_size = caption.font_size;
    if (ImGui::DragFloat("##size", &font_size, 0.5f, 1, 500, "%.0f", ImGuiSliderFlags_AlwaysClamp))
        _set_caption<double>(id, &Simulator::set_callout_font_size, &Simulator::set_screen_text_font_size, font_size);
    ImGui::SetItemTooltip("In pixels of a view with a height of 1080. It follows the height of the view");
    using SetColor = void (Simulator::*)(const std::string&, const Eigen::Vector4d&);
    auto edit_color = [&](const char* name, const char* item, std::array<float, 4> rgba, const SetColor& of_callout) {
        label(name);
        if (ImGui::ColorEdit4(item, rgba.data(), ImGuiColorEditFlags_AlphaBar | ImGuiColorEditFlags_AlphaPreviewHalf))
        {
            Eigen::Vector4d color;
            for (int k = 0; k < 4; k++)
                color(k) = std::clamp(rgba[k], 0.0f, 1.0f);
            _set_caption<Eigen::Vector4d>(id, of_callout, &Simulator::set_screen_text_color, color);
        }
    };
    edit_color("Color", "##color", caption.rgba, &Simulator::set_callout_color);
    if (id.is_callout)
    {
        edit_color("Line color", "##line_color", caption.line_rgba, &Simulator::set_callout_line_color);
        edit_color("Text color", "##text_color", caption.text_rgba, &Simulator::set_callout_text_color);
        if (caption.has_own_colors)
        {
            label("");
            if (property_button("Colors of the style"))
                _call([name = id.name](Simulator& sim) { sim.reset_callout_colors(name); });
            ImGui::SetItemTooltip("The line and the text have those of the style again");
        }
    }
    label("Position");
    std::array<float, 2> position = caption.position;
    if (ImGui::DragFloat2("##position", position.data(), 0.002f, 0, 1, "%.3f", ImGuiSliderFlags_AlwaysClamp))
        _set_caption<Eigen::Vector2d>(id, &Simulator::set_callout_position, &Simulator::set_screen_text_position, Eigen::Vector2d(position[0], position[1]));
    ImGui::SetItemTooltip("Of the middle of the text, from the top left corner of the 3D view (0, 0) to the bottom right one (1, 1).\n"
                          "The text can also be dragged with the mouse");
    label("Shown");
    bool enabled = caption.enabled;
    if (ImGui::Checkbox("##shown", &enabled))
        _show_caption(id, enabled);
    ImGui::Spacing();
    if (property_button("Delete"))
        _remove_caption(id);
    ImGui::SetItemTooltip(id.is_callout ? "Del. The object stays" : "Del");
    ImGui::PopID();
    ImGui::PopID();
}

/**
 * @brief _drag_caption selects the callout or the text under the mouse with a click, and moves it while it is dragged. There is an outline around
 *        the text of the one that is selected, and of the one under the mouse.
 */
void MujocoGui::_drag_caption(const Frame& frame, const float view_rect[4])
{
    const ImVec2 origin(view_rect[0], view_rect[1]), size(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    if (size.x <= 0 || size.y <= 0 || frame.captions.empty())
        return;
    const ImGuiIO& io = ImGui::GetIO();
    auto place_of = [&](const Caption& caption) {
        const std::array<float, 4>& p = *caption.place;
        ImRect rect(origin + ImVec2(p[0], p[1]) * size, origin + ImVec2(p[2], p[3]) * size);
        rect.Expand(5 * content_scale_);
        return rect;
    };
    bool is_dragging = !dragged_caption_.name.empty();
    const Caption* hovered = nullptr;
    const bool is_over_view = ImGui::GetCurrentContext()->HoveredWindow == nullptr && ImGui::IsMousePosValid()
                              && ImRect(origin, origin + size).Contains(io.MousePos);
    // The gizmo, and what is done with the other keys and tools, come first
    if (!is_dragging && is_over_view && !gizmo_hovered_ && !io.KeyCtrl && tool_ != Tool::MEASURE && library_drag_.object.empty()
        && (ImGui::IsMouseClicked(ImGuiMouseButton_Left) || !ImGui::IsAnyMouseDown()))
        for (const Caption& caption : frame.captions)  // the last ones are in front
            if (caption.place && place_of(caption).Contains(io.MousePos))
                hovered = &caption;
    if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
    {
        const ImVec2 grab = place_of(*hovered).GetCenter() - io.MousePos;
        caption_grab_[0] = grab.x, caption_grab_[1] = grab.y;
        caption_moved_ = false;
        dragged_caption_ = hovered->id;
        is_dragging = true;
        if (!(selected_caption_ == hovered->id))
            _select_caption(hovered->id);
        reveal_selection_ = true;
    }
    if (is_dragging)
    {
        caption_moved_ = caption_moved_ || ImGui::IsMouseDragging(ImGuiMouseButton_Left);
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
            dragged_caption_ = CaptionId();
        else if (caption_moved_ && (io.MouseDelta.x != 0 || io.MouseDelta.y != 0))
        {
            const ImVec2 middle = (io.MousePos + ImVec2(caption_grab_[0], caption_grab_[1]) - origin) / size;
            _set_caption<Eigen::Vector2d>(dragged_caption_, &Simulator::set_callout_position, &Simulator::set_screen_text_position,
                                          Eigen::Vector2d(std::clamp(middle.x, 0.0f, 1.0f), std::clamp(middle.y, 0.0f, 1.0f)));
        }
    }
    if (hovered || is_dragging)
    {
        gizmo_hovered_ = true;  // the camera stays
        ImGui::SetNextFrameWantCaptureMouse(true);
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
    }
    ImDrawList* draw = ImGui::GetBackgroundDrawList();
    for (const Caption& caption : frame.captions)
    {
        const bool selected = caption.id == selected_caption_;
        if (!caption.place || !(selected || &caption == hovered))
            continue;
        const ImRect rect = place_of(caption);
        draw->AddRect(rect.Min, rect.Max, selected ? ImGui::GetColorU32(color(SELECTION_BOX)) : ImGui::GetColorU32(ImGuiCol_Text, 0.5f),
                      3 * content_scale_, 1.5f * content_scale_);
    }
}

/**
 * @brief _measurements_section lists the distances of the ruler and of the program, to hide, change and remove them. Nothing if there are none.
 */
void MujocoGui::_measurements_section(const Frame& frame)
{
    if (frame.measurements.empty())
        return;
    ImGui::SeparatorText("Measurements");
    ImGui::PushID("Measurements");
    for (const Measurement& measurement : frame.measurements)
    {
        const std::string& name = measurement.name;
        ImGui::PushID(name.c_str());
        bool enabled = measurement.enabled;
        if (ImGui::Checkbox(name.c_str(), &enabled))
            _call([name, enabled](Simulator& sim) { sim.set_measurement_visible(name, enabled); });
        ImGui::SetItemTooltip("Show or hide the distance from %s to %s", measurement.body.c_str(), measurement.other_body.c_str());
        ImGui::Indent();
        const char* remove = "Remove";
        const float width = ImGui::CalcTextSize(remove).x + 2 * ImGui::GetStyle().FramePadding.x;
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
        _measurement_type(measurement);
        ImGui::SameLine();
        if (measurement.distance)
            ImGui::TextUnformatted(distance_label(*measurement.distance).c_str());
        else
            ImGui::TextDisabled("Hidden");
        ImGui::SameLine();
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.0f, ImGui::GetContentRegionAvail().x - width));
        if (ImGui::Button(remove))
            _call([name](Simulator& sim) { sim.remove_measurement(name); });
        ImGui::Unindent();
        ImGui::PopID();
    }
    ImGui::PopID();
}

void MujocoGui::_pose_section(const Frame& frame, const int& b)
{
    // In the world frame (the bodies that can be moved are attached to the world)
    gizmo_.moved = _pose_fields(mjOBJ_BODY, b, frame.state.xpos.data() + 3 * b, frame.state.xquat.data() + 4 * b,
                                _can_move_body(frame.m, b), gizmo_.pos, gizmo_.quat);
    if (gizmo_.moved)
    {
        gizmo_.body = b;
        transform_holding_ = true;
    }
}

bool MujocoGui::_pose_fields(const int& type, const int& id, const mjtNum p[3], const mjtNum q[4], const bool& editable,
                             mjtNum new_pos[3], mjtNum new_quat[4])
{
    bool moved = false;
    static const char* const xyz[3] = {"X", "Y", "Z"};
    static const char* const wxyz[4] = {"W", "X", "Y", "Z"};
    static const ImU32 quaternion_colors[4] = {AXIS_COLORS[3], AXIS_COLORS[0], AXIS_COLORS[1], AXIS_COLORS[2]};

    // The values shown: those of the object, except while they are edited
    const bool is_new = type != transform_type_ || id != transform_body_;
    if (!transform_editing_ || is_new)
    {
        // Rounding errors would be shown as -0.0000
        for (int k = 0; k < 3; k++)
            transform_pos_[k] = std::abs(p[k]) < 1e-9 ? 0 : p[k];
        if (is_new || !same_orientation(q, transform_shown_quat_))
        {
            mju_copy4(transform_shown_quat_, q);
            mju_copy4(transform_quat_, q);
            quat_to_euler_xyz(q, transform_euler_);
        }
    }
    transform_type_ = type;
    transform_body_ = id;

    if (!editable)
    {
        vector_row("Position", p, 3, xyz, AXIS_COLORS);
        if (euler_rotation_)
            vector_row("Rotation", transform_euler_, 3, xyz, AXIS_COLORS);
        else
            vector_row("Rotation", q, 4, wxyz, quaternion_colors);
    }
    else
    {
        EditState state;
        edit_row("Position", transform_pos_, 3, xyz, AXIS_COLORS, 0.001f, "%.4f", state);
        if (euler_rotation_)
            edit_row("Rotation", transform_euler_, 3, xyz, AXIS_COLORS, 0.1f, "%.2f\u00b0", state);
        else
            edit_row("Rotation", transform_quat_, 4, wxyz, quaternion_colors, 0.001f, "%.4f", state);
        if (state.edited)
        {
            mjtNum quat[4];
            if (euler_rotation_)
                euler_xyz_to_quat(transform_euler_, quat);
            else
                mju_copy4(quat, transform_quat_);
            if (mju_normalize4(quat) > mjMINVAL)  // a zero quaternion is no orientation
            {
                moved = true;
                mju_copy3(new_pos, transform_pos_);
                mju_copy4(new_quat, quat);
                mju_copy4(transform_shown_quat_, quat);
            }
        }
        transform_editing_ = state.active;
    }

    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("Rotation as");
    ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
    ImGui::SetNextItemWidth(-FLT_MIN);
    int mode = euler_rotation_ ? 0 : 1;
    if (ImGui::Combo("##rotation_mode", &mode, "Euler XYZ (degrees)\0Quaternion (w, x, y, z)\0"))
        euler_rotation_ = mode == 0;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Euler XYZ: rotations about the world X, then Y, then Z axes (roll, pitch, yaw)");
    if (editable)
    {
        if (property_button("Move to origin"))
        {
            moved = true;
            mju_zero3(new_pos);
            mju_zero4(new_quat);
            new_quat[0] = 1;
            transform_editing_ = false;
        }
        ImGui::SetItemTooltip("To the position 0, 0, 0 %s, without rotation", type == mjOBJ_GEOM ? "of its body"
                              : type != mjOBJ_BODY && site_in_body_ ? "of what it is relative to" : "of the world");
    }
    return moved;
}

bool MujocoGui::_light_pose_fields(const int& id, const mjtNum p[3], const mjtNum d[3], const bool& editable,
                                   mjtNum new_pos[3], mjtNum new_quat[4])
{
    static const char* const xyz[3] = {"X", "Y", "Z"};
    // While they are edited, the direction is as it is typed: its length does not matter
    if (!transform_editing_ || transform_type_ != mjOBJ_LIGHT || id != transform_body_)
        for (int k = 0; k < 3; k++)
        {
            transform_pos_[k] = std::abs(p[k]) < 1e-9 ? 0 : p[k];
            transform_dir_[k] = std::abs(d[k]) < 1e-9 ? 0 : d[k];
        }
    transform_type_ = mjOBJ_LIGHT;
    transform_body_ = id;
    if (!editable)
    {
        vector_row("Position", p, 3, xyz, AXIS_COLORS);
        vector_row("Direction", d, 3, xyz, AXIS_COLORS);
        return false;
    }
    EditState state;
    edit_row("Position", transform_pos_, 3, xyz, AXIS_COLORS, 0.001f, "%.4f", state);
    edit_row("Direction", transform_dir_, 3, xyz, AXIS_COLORS, 0.005f, "%.4f", state);
    transform_editing_ = state.active;
    mjtNum direction[3];
    mju_copy3(direction, transform_dir_);
    if (!state.edited || mju_normalize3(direction) < 1e-6)  // zero is no direction
        return false;
    mju_copy3(new_pos, transform_pos_);
    light_quat(direction, new_quat);
    return true;
}

/**
 * @brief _sensors_section lists the sensors of a site or a joint, with what they measure. A click on one selects it. Nothing if it has none.
 */
void MujocoGui::_sensors_section(const mjModel* m, const State& s, const int& type, const int& id)
{
    std::vector<int> sensors;
    for (int k = 0; k < m->nsensor; k++)
        if (m->sensor_objtype[k] == type && m->sensor_objid[k] == id
            && m->sensor_adr[k] + m->sensor_dim[k] <= static_cast<int>(s.sensordata.size()))
            sensors.push_back(k);
    if (sensors.empty())
        return;
    ImGui::SeparatorText("Sensors");
    ImGui::SetItemTooltip("Those that the model has on this %s, and what they measure now", type == mjOBJ_JOINT ? "joint" : "site");
    if (!ImGui::BeginTable("##sensors", 2, ImGuiTableFlags_SizingStretchProp))
        return;
    const char* name = mj_id2name(m, type, id);
    const std::string prefix = name ? std::string(name) + "_" : "";
    for (const int& k : sensors)
    {
        ImGui::PushID(k);
        // If it is named after the site or the joint, the end of the name is enough
        std::string sensor = object_label(m, mjOBJ_SENSOR, k, "sensor");
        if (!prefix.empty() && sensor.size() > prefix.size() && sensor.rfind(prefix, 0) == 0)
        {
            sensor = sensor.substr(prefix.size());
            std::replace(sensor.begin(), sensor.end(), '_', ' ');
            sensor[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(sensor[0])));
        }
        std::string values;
        for (int d = 0; d < m->sensor_dim[k]; d++)
        {
            char value[32];
            std::snprintf(value, sizeof(value), "%s%.3f", d > 0 ? "  " : "", s.sensordata[m->sensor_adr[k] + d]);
            values += value;
        }
        if (m->sensor_type[k] == mjSENS_RANGEFINDER && m->sensor_dim[k] == 1 && s.sensordata[m->sensor_adr[k]] < 0)
            values = "nothing in sight";
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        if (ImGui::TextLink(sensor.c_str()))
        {
            _select(m, mjOBJ_SENSOR, k);
            reveal_selection_ = true;
        }
        ImGui::SetItemTooltip("%s\nClick: select it", object_label(m, mjOBJ_SENSOR, k, "sensor").c_str());
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(values.c_str());
        if (ImGui::BeginPopupContextItem("##plot"))
        {
            if (ImGui::MenuItem("Plot"))
                add_plot(m, PlotSource::Kind::SENSOR, k);
            ImGui::EndPopup();
        }
        ImGui::SetItemTooltip("What the sensor measures\nRight click: plot it");
        ImGui::PopID();
    }
    ImGui::EndTable();
}

/**
 * @brief _joint_slider is the slider of a hinge or slide joint, within its limits, which moves it as set_joint_positions() does. It is in the Joints
 *        panel, and in the Properties one: both can show the same joint. See _finish_joint_slider().
 */
void MujocoGui::_joint_slider(const mjModel* m, const int& j, const mjtNum& q)
{
    const bool hinge = m->jnt_type[j] == mjJNT_HINGE;
    const char* unit = hinge ? "rad" : "m";
    const mjtNum low = m->jnt_range[2 * j], high = m->jnt_range[2 * j + 1];
    const bool limited = m->jnt_limited[j] && high > low;
    mjtNum value = q;
    ImGui::SetNextItemWidth(-FLT_MIN);
    const bool changed = limited ? ImGui::SliderScalar("##position", ImGuiDataType_Double, &value, &low, &high, "%.3f", ImGuiSliderFlags_NoRoundToFormat)
                                 : ImGui::DragScalar("##position", ImGuiDataType_Double, &value, hinge ? 0.005f : 0.001f, nullptr, nullptr, "%.3f",
                                                     ImGuiSliderFlags_NoRoundToFormat);
    if (ImGui::IsItemHovered() && !ImGui::IsItemActive())
    {
        if (limited)
            ImGui::SetTooltip("%.4f %s, limits [%.4f, %.4f]\nDrag, or double-click to type a value", q, unit, low, high);
        else
            ImGui::SetTooltip("%.4f %s (no limits)\nDrag, or double-click to type a value", q, unit);
    }
    if (changed)
    {
        joint_.moved = true;
        joint_.joint = j;
        joint_.value = value;
        joint_holding_ = j;
    }
    joint_dragged_ = joint_dragged_ || (joint_holding_ == j && ImGui::IsItemActive());
}

/**
 * @brief _finish_joint_slider releases the joint when its slider is not dragged any more, or not drawn, e.g., if its panel was closed.
 */
void MujocoGui::_finish_joint_slider()
{
    if (!std::exchange(joint_dragged_, false) && joint_holding_ >= 0)
    {
        joint_.end = true;
        joint_.joint = std::exchange(joint_holding_, -1);
    }
}

void MujocoGui::_joints_panel(const Frame& frame)
{
    if (!show_joints_)
        return;
    if (ImGui::Begin("Joints", &show_joints_))
    {
        const mjModel* m = frame.m;
        const State& s = frame.state;
        const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable
                                      | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
        // Free and ball joints are not listed: see the pose of their body
        const std::vector<Robot> robots = joints_by_robot(m);
        if (is_editor_ && !robots.empty())
        {
            ImGui::BeginDisabled(frame.replay.active);
            if (ImGui::Button("Set as home", ImVec2(-FLT_MIN, 0)))
                _set_home(m, s);
            ImGui::EndDisabled();
            ImGui::SetItemTooltip("The joints are where they are now at the keyframe home, and the actuators of position hold them there.\n"
                                  "Simulation > Reset to keyframe > home takes them back");
        }
        if (robots.empty())
            ImGui::TextDisabled("The model has no hinge or slide joints.");
        else if (ImGui::BeginTable("##joints", 3, flags))
        {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Joint", ImGuiTableColumnFlags_None, 1.1f);
            ImGui::TableSetupColumn("Position (rad, m)", ImGuiTableColumnFlags_None, 1.2f);
            ImGui::TableSetupColumn("Velocity", ImGuiTableColumnFlags_None, 0.7f);
            ImGui::TableHeadersRow();
            // A small indent leaves room for the names of the joints
            ImGui::PushStyleVar(ImGuiStyleVar_IndentSpacing, 0.6f * ImGui::GetFontSize());

            auto group_row = [](const char* id, const std::string& label, const std::size_t& joints) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                return ImGui::TreeNodeEx(id, ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAllColumns
                                             | ImGuiTreeNodeFlags_LabelSpanAllColumns,
                                         "%s (%zu)", label.c_str(), joints);
            };
            auto joint_row = [&](const int& j) {
                const int qadr = m->jnt_qposadr[j];
                const int vadr = m->jnt_dofadr[j];
                if (qadr >= static_cast<int>(s.qpos.size()) || vadr >= static_cast<int>(s.qvel.size()))
                    return;
                const double q = s.qpos[qadr];

                ImGui::PushID(j);
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::AlignTextToFramePadding();
                if (ImGui::Selectable(object_label(m, mjOBJ_JOINT, j, "joint").c_str(),
                                      object_.type == mjOBJ_JOINT ? object_.id == j : m->jnt_bodyid[j] == selected_body_,
                                      ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap))
                {
                    _select(m, mjOBJ_JOINT, j);
                    reveal_selection_ = true;
                }
                if (ImGui::BeginPopupContextItem("##plot"))
                {
                    _joint_plot_menu(m, j);
                    ImGui::EndPopup();
                }
                ImGui::SetItemTooltip("Right click: plot it");
                ImGui::TableNextColumn();

                _joint_slider(m, j, q);
                ImGui::TableNextColumn();
                ImGui::Text("%.3f", s.qvel[vadr]);
                ImGui::PopID();
            };

            // A robot with a single limb lists its joints directly
            for (const Robot& robot : robots)
            {
                std::size_t robot_joints = 0;
                for (const Limb& limb : robot.limbs)
                    robot_joints += limb.joints.size();
                ImGui::PushID(robot.root);
                if (group_row("##robot", body_label(m, robot.root), robot_joints))
                {
                    for (const Limb& limb : robot.limbs)
                    {
                        if (robot.limbs.size() == 1)
                        {
                            for (const int& j : limb.joints)
                                joint_row(j);
                            continue;
                        }
                        ImGui::PushID(limb.body);
                        if (group_row("##limb", body_label(m, limb.body), limb.joints.size()))
                        {
                            for (const int& j : limb.joints)
                                joint_row(j);
                            ImGui::TreePop();
                        }
                        ImGui::PopID();
                    }
                    ImGui::TreePop();
                }
                ImGui::PopID();
            }
            ImGui::PopStyleVar();
            ImGui::EndTable();
        }
    }
    ImGui::End();
}

void MujocoGui::_sensors_panel(const Frame& frame)
{
    if (!show_sensors_)
        return;
    if (ImGui::Begin("Sensors", &show_sensors_))
    {
        const mjModel* m = frame.m;
        const State& s = frame.state;
        const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable
                                      | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp;
        if (m->nsensor == 0)
            ImGui::TextDisabled("The model has no sensors.");
        else if (ImGui::BeginTable("##sensors", 2, flags))
        {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Sensor", ImGuiTableColumnFlags_None, 1.0f);
            ImGui::TableSetupColumn("Values", ImGuiTableColumnFlags_None, 2.0f);
            ImGui::TableHeadersRow();
            ImGui::PushStyleVar(ImGuiStyleVar_IndentSpacing, 0.6f * ImGui::GetFontSize());

            // The sensors of each robot, and then those in the world
            std::map<int, std::vector<int>> sensors_by_robot;
            for (int i = 0; i < m->nsensor; i++)
                sensors_by_robot[sensor_robot(m, i)].push_back(i);
            std::vector<int> robots;
            for (const auto& [root, sensors] : sensors_by_robot)
                if (root > 0)
                    robots.push_back(root);
            if (sensors_by_robot.count(0))
                robots.push_back(0);

            for (const int& root : robots)
            {
                const std::vector<int>& sensors = sensors_by_robot[root];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::PushID(root);
                const bool open = ImGui::TreeNodeEx("##robot", ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAllColumns
                                                                   | ImGuiTreeNodeFlags_LabelSpanAllColumns,
                                                    "%s (%zu)", root > 0 ? body_label(m, root).c_str() : "World",
                                                    sensors.size());
                if (open)
                {
                    for (const int& i : sensors)
                    {
                        const int adr = m->sensor_adr[i];
                        const int dim = m->sensor_dim[i];
                        if (adr + dim > static_cast<int>(s.sensordata.size()))
                            continue;
                        ImGui::TableNextRow();
                        ImGui::TableNextColumn();
                        ImGui::PushID(i);
                        if (ImGui::Selectable(object_label(m, mjOBJ_SENSOR, i, "sensor").c_str(),
                                              object_.type == mjOBJ_SENSOR && object_.id == i,
                                              ImGuiSelectableFlags_SpanAllColumns))
                        {
                            _select(m, mjOBJ_SENSOR, i);
                            reveal_selection_ = true;
                        }
                        if (ImGui::BeginPopupContextItem("##plot"))
                        {
                            if (ImGui::MenuItem("Plot"))
                                add_plot(m, PlotSource::Kind::SENSOR, i);
                            ImGui::EndPopup();
                        }
                        ImGui::SetItemTooltip("Right click: plot it");
                        ImGui::PopID();
                        ImGui::TableNextColumn();
                        std::string values;
                        char value[32];
                        for (int k = 0; k < dim; k++)
                        {
                            std::snprintf(value, sizeof(value), k ? "  %.3f" : "%.3f", s.sensordata[adr + k]);
                            values += value;
                        }
                        ImGui::TextUnformatted(values.c_str());
                    }
                    ImGui::TreePop();
                }
                ImGui::PopID();
            }
            ImGui::PopStyleVar();
            ImGui::EndTable();
        }
    }
    ImGui::End();
}

void MujocoGui::_visualization_panel(const Frame& frame)
{
    if (!show_visualization_)
        return;
    if (ImGui::Begin("Visualization", &show_visualization_))
    {
        using VIEW_OPTION = Simulator::VIEW_OPTION;
        using VIEW_GROUP = Simulator::VIEW_GROUP;
        const mjvOption& opt = frame.opt;
        auto checkbox = [this](const char* name, bool value, const VIEW_OPTION& option) {
            if (ImGui::Checkbox(name, &value))
                _call([option, value](Simulator& sim) { sim.set_view_option(option, value); });
        };

        // Columns of checkboxes, as many as fit
        const int columns = std::clamp(static_cast<int>(ImGui::GetContentRegionAvail().x / (ImGui::GetFontSize() * 9.0f)), 1, 3);
        auto checkboxes = [&](const char* id, const std::initializer_list<VIEW_OPTION>& options) {
            if (!ImGui::BeginTable(id, columns))
                return;
            for (const VIEW_OPTION& option : options)
            {
                ImGui::TableNextColumn();
                const ViewFlag flag = view_flag(option);
                if (flag.is_effect)
                    checkbox(mjRNDSTRING[flag.index][0], frame.scn.flags[flag.index] != 0, option);
                else
                    checkbox(mjVISSTRING[flag.index][0], opt.flags[flag.index] != 0, option);
            }
            ImGui::EndTable();
        };

        ImGui::SeparatorText("Rendering");
        checkboxes("##rendering", {VIEW_OPTION::SHADOWS, VIEW_OPTION::REFLECTIONS, VIEW_OPTION::SKYBOX, VIEW_OPTION::HAZE,
                                   VIEW_OPTION::FOG});
        checkbox("Preview light", frame.preview_environment, VIEW_OPTION::PREVIEW_ENVIRONMENT);
        ImGui::SetItemTooltip("Add preview lighting and a background where needed.");
        {
            using Floor = Simulator::FLOOR_MODE;
            const Floor active = frame.floor;
            const bool realistic = frame.view_mode == Simulator::VIEW_MODE::REALISTIC;
            const float width = ImGui::CalcTextSize("MuJoCo").x + 2 * ImGui::GetStyle().FramePadding.x;
            const float available = ImGui::GetContentRegionAvail().x;
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted("Floor");
            if (available >= ImGui::CalcTextSize("Floor").x + ImGui::GetStyle().ItemSpacing.x + 3 * width)
                ImGui::SameLine();
            ImGui::BeginDisabled(frame.local_body || realistic);
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
            auto segment = [&](Floor floor, const char* label, const char* tip) {
                if (floor != Floor::MUJOCO)
                    ImGui::SameLine(0, 0);
                if (active == floor)
                    ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_Header));
                if (ImGui::Button(label, ImVec2(width, 0)) && floor != active)
                {
                    std::lock_guard<std::mutex> lock(requests_mutex_);
                    requests_.floor = floor;
                }
                if (active == floor)
                    ImGui::PopStyleColor();
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    ImGui::SetTooltip("%s", frame.local_body ? "Local View always uses Grid."
                                            : realistic ? "Realistic uses its own environment." : tip);
            };
            segment(Floor::MUJOCO, "MuJoCo", "Show the model floor or preview tiles if it has none.");
            segment(Floor::GRID, "Grid", "A metric grid at z = 0. Physics is unchanged.");
            segment(Floor::OFF, "Off", "Hide the preview floor. Keep the model floor.");
            ImGui::PopStyleVar();
            ImGui::EndDisabled();
        }

        ElementValues headlight = read_headlight(frame.m->vis);
        float intensity = headlight_intensity(headlight);
        ImGui::SetNextItemWidth(std::clamp(ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize("Headlight").x
                                               - ImGui::GetStyle().ItemInnerSpacing.x,
                                           ImGui::GetFontSize() * 3.0f, ImGui::GetFontSize() * 7.0f));
        if (ImGui::SliderFloat("Headlight", &intensity, 0, 1, intensity > 0 ? "%.2f" : "Off", ImGuiSliderFlags_AlwaysClamp))
        {
            set_headlight_intensity(headlight, intensity);
            headlight.new_shape = true;
            site_ = headlight;
        }
        ImGui::SetItemTooltip("The light that moves with the camera, without shadows. It is saved with the model.");

        ImGui::SeparatorText("Trajectories");
        _trajectories_section(frame);

        _measurements_section(frame);
        _effects_section("Smoke", frame.smokes, "Whether the smoke comes out", &Simulator::set_smoke_enabled, &smoke_);
        _effects_section("Flames", frame.flames, "Light the flame or put it out", &Simulator::set_flame_enabled, &flame_);
        _effects_section("Lasers", frame.lasers, "Turn the laser on or off", &Simulator::set_laser_enabled, &laser_);
        _effects_section("Pens", frame.pens, "Whether the pen draws on what it touches", &Simulator::set_pen_enabled, nullptr);
        if (!frame.pens.empty())
        {
            if (ImGui::Button("Clear the drawings"))
                for (const Effect& pen : frame.pens)
                    _call([name = pen.name](Simulator& sim) { sim.clear_pen(name); });
            ImGui::SetItemTooltip("Remove what the pens drew");
        }
        _effects_section("Arrows", frame.arrows, "Show or hide the arrow", &Simulator::set_arrow_visible, nullptr);
        _effects_section("Texts", frame.texts, "Show or hide the text", &Simulator::set_text_visible, nullptr);
        std::vector<Effect> screen_texts, callouts;
        for (const Caption& caption : frame.captions)
            (caption.id.is_callout ? callouts : screen_texts).push_back({caption.id.name, caption.enabled});
        _effects_section("Screen texts", screen_texts, "Show or hide the text", &Simulator::set_screen_text_visible, nullptr);
        _effects_section("Callouts", callouts, "Show or hide the callout", &Simulator::set_callout_visible, nullptr);
        _effects_section("Zones", frame.zones, "Show or hide the zone", &Simulator::set_zone_visible, nullptr);
        _effects_section("Ghosts", frame.ghosts, "Show or hide the ghost", &Simulator::set_ghost_visible, nullptr);
        _effects_section("Point clouds", frame.clouds, "Show or hide the point cloud", &Simulator::set_point_cloud_visible, nullptr);

        ImGui::SeparatorText("Show");
        checkbox("World axes", frame.world_axes, VIEW_OPTION::WORLD_AXES);
        ImGui::SetItemTooltip("The X axis (red) and the Y axis (green) of the world, which cross at its origin. They are only drawn.");
        checkbox("Cameras", frame.cameras_view, VIEW_OPTION::CAMERAS);
        ImGui::SetItemTooltip("Where the cameras of the model are, and where they look. The selected one is always drawn.");
        checkbox("Lights", frame.lights_view, VIEW_OPTION::LIGHTS);
        ImGui::SetItemTooltip("Where the lights of the model are, and where they shine. The selected one is always drawn.");
        checkbox("Sensors", frame.sensors_view, VIEW_OPTION::SENSORS);
        ImGui::SetItemTooltip("Where the sensors of the model are, and their sites, also through the bodies. The selected one is always drawn.");
        checkbox("Joint axes", frame.joints_view, VIEW_OPTION::JOINT_AXES);
        ImGui::SetItemTooltip("The joints of the model, with an arrow towards where their positions grow, also through the bodies. The selected one is "
                              "always drawn.\nThose of MuJoCo, below, are cylinders, that the bodies hide.");
        checkbox("Move guide", frame.move_guide_view, VIEW_OPTION::MOVE_GUIDE);
        ImGui::SetItemTooltip("While something is dragged with Move: a dashed line to the first surface below, with a circle there,\n"
                              "and the distance from its lowest point, which is 0 when it rests on the surface.");
        bool site_axes = opt.frame == mjFRAME_SITE;
        if (ImGui::Checkbox("Site axes", &site_axes))
            _call([site_axes](Simulator& sim) { sim.set_site_frame_view(site_axes); });
        ImGui::SetItemTooltip("The axes of all the sites, as Frames below. Without them, only their shapes are drawn.\n"
                              "The selected one always has its axes.");
        auto marker_size = [this](const char* id, Simulator::MarkerSize size, double initial_radius, auto setter) {
            using Mode = Simulator::MARKER_SIZE_MODE;
            ImGui::PushID(id);
            const float width = ImGui::CalcTextSize("Manual").x + ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().FramePadding.x;
            ImGui::SetNextItemWidth(width);
            bool changed = false;
            const char* label = size.mode == Mode::AUTO ? "Auto" : size.mode == Mode::MANUAL ? "Manual" : "Model";
            if (ImGui::BeginCombo("##mode", label))
            {
                for (const Mode mode : {Mode::AUTO, Mode::MANUAL, Mode::MODEL})
                {
                    const char* name = mode == Mode::AUTO ? "Auto" : mode == Mode::MANUAL ? "Manual" : "Model";
                    if (ImGui::Selectable(name, mode == size.mode) && mode != size.mode)
                    {
                        size = {mode, mode == Mode::MANUAL ? initial_radius : 1.0};
                        changed = true;
                    }
                    ImGui::SetItemTooltip("%s", mode == Mode::AUTO ? "Scale each robot by its own mean link size."
                                              : mode == Mode::MANUAL ? "Use the same radius in meters for every robot."
                                                                     : "Use the shared scale of the scene.");
                }
                ImGui::EndCombo();
            }
            if (ImGui::GetContentRegionAvail().x > width + 6 * ImGui::GetFontSize())
                ImGui::SameLine();
            const bool manual = size.mode == Mode::MANUAL;
            const double low = manual ? 0.0001 : 0.01, high = 100;
            ImGui::SetNextItemWidth(-1);
            changed |= ImGui::DragScalar("##size", ImGuiDataType_Double, &size.value, manual ? 0.0005f : 0.01f,
                                         &low, &high, manual ? "%.4f m" : "%.2fx", ImGuiSliderFlags_AlwaysClamp);
            ImGui::SetItemTooltip("%s", manual ? "Radius in meters" : "Scale factor");
            if (changed)
                _call([size, setter](Simulator& sim) { (sim.*setter)(size.mode, size.value); });
            ImGui::PopID();
        };
        const bool centers_of_mass = opt.flags[mjVIS_COM] != 0;
        checkbox("Center of Mass", centers_of_mass, VIEW_OPTION::CENTERS_OF_MASS);
        ImGui::Indent();
        if (centers_of_mass)
            marker_size("##sphere", frame.center_size, 0.025, &Simulator::set_center_of_mass_size);
        ImGui::BeginDisabled(!centers_of_mass);
        checkbox("Ground Projection", frame.center_of_mass_projection, VIEW_OPTION::GROUND_PROJECTIONS);
        if (centers_of_mass && frame.center_of_mass_projection)
            marker_size("##disc", frame.projection_size, 0.015, &Simulator::set_ground_projection_size);
        ImGui::EndDisabled();
        ImGui::Unindent();
        checkbox("Support Polygon", frame.support_polygons, VIEW_OPTION::SUPPORT_POLYGONS);
        checkboxes("##elements", {VIEW_OPTION::JOINTS, VIEW_OPTION::ACTUATORS, VIEW_OPTION::INERTIAS,
                                  VIEW_OPTION::CONTACT_POINTS, VIEW_OPTION::CONTACT_FORCES, VIEW_OPTION::TRANSPARENT,
                                  VIEW_OPTION::CONVEX_HULLS,
                                  VIEW_OPTION::TENDONS, VIEW_OPTION::RANGEFINDERS, VIEW_OPTION::CONSTRAINTS,
                                  VIEW_OPTION::STATIC_BODIES, VIEW_OPTION::TEXTURES, VIEW_OPTION::PERTURBED_BODY,
                                  VIEW_OPTION::PERTURBATION_FORCES});

        ImGui::SeparatorText("Frames and labels");
        const float width = ImGui::GetFontSize() * 7.0f;
        int frames = opt.frame, labels = opt.label;
        ImGui::SetNextItemWidth(width);
        if (ImGui::Combo("Frames", &frames, mjFRAMESTRING, mjNFRAME))
            _call([frames](Simulator& sim) {
                sim.set_view_frames(static_cast<Simulator::VIEW_FRAMES>(frames));
            });
        ImGui::SetNextItemWidth(width);
        if (ImGui::Combo("Labels", &labels, mjLABELSTRING, mjNLABEL))
            _call([labels](Simulator& sim) {
                sim.set_view_labels(static_cast<Simulator::VIEW_LABELS>(labels));
            });

        ImGui::SeparatorText("Groups");
        auto groups = [this](const char* name, const mjtByte* values, const VIEW_GROUP& type) {
            ImGui::PushID(name);
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(name);
            ImGui::SameLine(ImGui::GetFontSize() * 4.0f);
            for (int g = 0; g < mjNGROUP; g++)
            {
                if (g > 0)
                    ImGui::SameLine();
                bool value = values[g] != 0;
                char label[8];
                std::snprintf(label, sizeof(label), "%d", g);
                if (ImGui::Checkbox(label, &value))
                    _call([type, g, value](Simulator& sim) { sim.set_view_group(type, g, value); });
            }
            ImGui::PopID();
        };
        groups("Geoms", opt.geomgroup, VIEW_GROUP::GEOMETRIES);
        groups("Sites", opt.sitegroup, VIEW_GROUP::SITES);
        groups("Joints", opt.jointgroup, VIEW_GROUP::JOINTS);
    }
    ImGui::End();
}

void MujocoGui::clear_profiler()
{
    profiler_points_.clear();
    profiler_next_ = ProfilerPoint();
}

/**
 * @brief _update_profiler adds the steps since the last frame to the points of the Profiler panel.
 */
void MujocoGui::_update_profiler(const State& state)
{
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - profiler_last_update_).count();
    profiler_last_update_ = now;
    // The first frame since the panel was opened has all the steps since the GUI was last drawn
    if (state.step_times.steps == 0 || elapsed > 1)
        return;
    ProfilerPoint& next = profiler_next_;
    next.time += elapsed;
    next.times.add(state.step_times);
    next.contacts = state.contacts;
    next.constraints = state.constraints;
    next.solver_iterations = state.solver_iterations;
    if (next.time - (profiler_points_.empty() ? 0 : profiler_points_.back().time) < PROFILER_PERIOD)
        return;
    profiler_points_.push_back(next);
    next.times = StepTimes();
    while (profiler_points_.front().time < next.time - PROFILER_TIME)
        profiler_points_.pop_front();
}

namespace
{
// The phases of a step, from the bottom of the chart. The colors can be told apart with color blindness.
struct StepPhase
{
    const char* name;
    ImU32 color;
    const char* description;
    double (*time)(const MujocoGui::StepTimes& t);
};
const StepPhase STEP_PHASES[] = {
    {"Collisions", IM_COL32(51, 140, 237, 255), "Finding the contacts",
     [](const MujocoGui::StepTimes& t) { return t.collisions; }},
    {"Constraints", IM_COL32(231, 102, 36, 255), "Building the constraints: contacts, joint limits, friction, ...",
     [](const MujocoGui::StepTimes& t) { return t.constraints; }},
    {"Solver", IM_COL32(0, 168, 136, 255), "Computing the forces of the constraints",
     [](const MujocoGui::StepTimes& t) { return t.solver; }},
    {"Other", IM_COL32(112, 118, 128, 255), "The rest of the step: kinematics, dynamics, actuators, sensors, integration, ...",
     [](const MujocoGui::StepTimes& t) { return std::max(0.0, t.total - t.collisions - t.constraints - t.solver); }}};

/// The next round number (1, 2, 3 or 5 times a power of 10), for the top of an axis
double round_up(const double& value)
{
    const double power = std::pow(10.0, std::floor(std::log10(std::max(value, 1e-3))));
    for (const double& k : {1.0, 2.0, 3.0, 5.0})
        if (value <= k*power)
            return k*power;
    return 10*power;
}
}

/**
 * @brief _profiler_chart draws the time of the steps along time, as stacked areas (one per phase), and a line at
 *        their mean, in microseconds.
 */
void MujocoGui::_profiler_chart(const float& height, const double& mean)
{
    const ImVec2 size(std::max(1.0f, ImGui::GetContentRegionAvail().x), height);
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##step_times", size);
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(origin, origin + size, ImGui::GetColorU32(ImGuiCol_FrameBg));
    if (profiler_points_.size() < 2)
        return;

    double max_time = 0;
    for (const ProfilerPoint& p : profiler_points_)
        max_time = std::max(max_time, p.times.total/p.times.steps);
    const double top = round_up(1.1*max_time);
    const double end = profiler_points_.back().time;
    auto x_of = [&](const double& t) { return origin.x + size.x*static_cast<float>(1 - (end - t)/PROFILER_TIME); };
    auto y_of = [&](const double& us) { return origin.y + size.y*static_cast<float>(1 - us/top); };

    draw->PushClipRect(origin, origin + size, true);
    for (std::size_t i = 1; i < profiler_points_.size(); i++)
    {
        const ProfilerPoint& a = profiler_points_[i - 1];
        const ProfilerPoint& b = profiler_points_[i];
        double a_us = 0, b_us = 0;
        for (const StepPhase& phase : STEP_PHASES)
        {
            const double a_top = a_us + phase.time(a.times)/a.times.steps;
            const double b_top = b_us + phase.time(b.times)/b.times.steps;
            // Two triangles: without antialiasing, so that there are no seams between the points
            const ImVec2 a0(x_of(a.time), y_of(a_us)), a1(x_of(a.time), y_of(a_top));
            const ImVec2 b0(x_of(b.time), y_of(b_us)), b1(x_of(b.time), y_of(b_top));
            draw->PrimReserve(6, 4);
            draw->PrimQuadUV(a0, a1, b1, b0, ImGui::GetFontTexUvWhitePixel(), ImGui::GetFontTexUvWhitePixel(),
                             ImGui::GetFontTexUvWhitePixel(), ImGui::GetFontTexUvWhitePixel(), phase.color);
            a_us = a_top;
            b_us = b_top;
        }
    }
    // The mean, with its name on the right
    {
        const float em = ImGui::GetFontSize(), y = y_of(mean);
        const ImVec2 left(x_of(profiler_points_.front().time), y), right(origin.x + size.x, y);
        draw->AddLine(left, right, IM_COL32(0, 0, 0, 150), 0.2f*em);
        draw->AddLine(left, right, IM_COL32(255, 214, 64, 255), 0.09f*em);
        const ImVec2 label = ImGui::CalcTextSize("avg");
        const float above = y - label.y - 0.2f*em;
        const ImVec2 p(right.x - label.x - 0.3f*em, above > origin.y ? above : y + 0.2f*em);
        draw->AddRectFilled(p, p + label, IM_COL32(31, 33, 37, 170));
        draw->AddText(p, IM_COL32(255, 214, 64, 255), "avg");
    }
    // The axis: the top and the half, over the line of the mean
    const ImU32 text = ImGui::GetColorU32(ImGuiCol_Text);
    for (const double& us : {top, top/2})
    {
        const float y = y_of(us);
        if (us < top)
            draw->AddLine(ImVec2(origin.x, y), ImVec2(origin.x + size.x, y), IM_COL32(255, 255, 255, 40));
        char label[32];
        std::snprintf(label, sizeof(label), "%g us", us);
        const ImVec2 p(origin.x + 0.3f*ImGui::GetFontSize(), y + 0.1f*ImGui::GetFontSize());
        draw->AddRectFilled(p, p + ImGui::CalcTextSize(label), IM_COL32(31, 33, 37, 230));
        draw->AddText(p, text, label);
    }

    // The values under the mouse
    if (ImGui::IsItemHovered())
    {
        const float mouse_x = ImGui::GetIO().MousePos.x;
        const auto nearest = std::min_element(profiler_points_.begin(), profiler_points_.end(),
                                              [&](const ProfilerPoint& a, const ProfilerPoint& b) {
                                                  return std::abs(x_of(a.time) - mouse_x) < std::abs(x_of(b.time) - mouse_x);
                                              });
        const float x = x_of(nearest->time);
        draw->AddLine(ImVec2(x, origin.y), ImVec2(x, origin.y + size.y), text);
        const StepTimes& t = nearest->times;
        ImGui::BeginTooltip();
        ImGui::Text("%.1f s ago", end - nearest->time);
        ImGui::Text("Step %.0f us, slowest %.0f us", t.total/t.steps, t.slowest);
        for (const StepPhase& phase : STEP_PHASES)
            ImGui::Text("%s %.0f us", phase.name, phase.time(t)/t.steps);
        ImGui::Separator();
        ImGui::Text("Contacts %d", nearest->contacts);
        ImGui::Text("Constraints %d", nearest->constraints);
        ImGui::Text("Solver iterations %d", nearest->solver_iterations);
        ImGui::EndTooltip();
    }
    draw->PopClipRect();
}

namespace
{
constexpr const char* LAYER_ELEMENT_PAYLOAD = "LAYER_ELEMENT";  // of what is dragged to a layer

const char* layer_element_kind(const Simulator::LAYER_ELEMENT& type)
{
    using LAYER_ELEMENT = Simulator::LAYER_ELEMENT;
    switch (type)
    {
    case LAYER_ELEMENT::REFERENCE_FRAME: return "Frame";
    case LAYER_ELEMENT::TRAJECTORY:      return "Trajectory";
    case LAYER_ELEMENT::ARROW:           return "Arrow";
    case LAYER_ELEMENT::TEXT:            return "Text";
    case LAYER_ELEMENT::ZONE:            return "Zone";
    case LAYER_ELEMENT::GHOST:           return "Ghost";
    case LAYER_ELEMENT::BODY:            return "Body";
    case LAYER_ELEMENT::CAMERA:          return "Camera";
    case LAYER_ELEMENT::LIGHT:           return "Light";
    case LAYER_ELEMENT::SENSOR:          return "Sensor";
    case LAYER_ELEMENT::MEASUREMENT:     return "Distance";
    case LAYER_ELEMENT::SCREEN_TEXT:     return "Screen text";
    case LAYER_ELEMENT::CALLOUT:         return "Callout";
    case LAYER_ELEMENT::POINT_CLOUD:     break;
    }
    return "Points";
}

// Its name, without what the trails of the GUI have before that of their body or site
std::string layer_element_label(const LayerElement& element)
{
    if (element.type == Simulator::LAYER_ELEMENT::TRAJECTORY)
        for (const bool of_site : {false, true})
            if (const std::string start = gui_trail_name(of_site, ""); element.name.starts_with(start))
                return element.name.substr(start.size());
    return element.name;
}
}  // namespace

void MujocoGui::_edit_layers(const LayerEdit::Action& action, const std::string& layer, const LayerElement* element)
{
    SceneEdit edit;
    edit.action = SceneEdit::Action::CHANGE_LAYERS;
    edit.layers.action = action;
    edit.layers.layer = layer;
    if (element)
    {
        edit.layers.type = element->type;
        edit.layers.name = element->name;
        edit.layers.label = layer_element_label(*element);
    }
    _request_edit(edit);
}

/**
 * @brief _layers_panel lists the layers and what each one has, to hide them and to move their elements to another one.
 */
void MujocoGui::_layers_panel(const Frame& frame)
{
    if (!show_layers_)
    {
        layers_frames_ = 0;
        return;
    }
    // In the first frame, another panel can ask for the same, and the panels do not have their places yet
    if (layers_frames_ < 3)
    {
        layers_frames_++;
        ImGui::SetNextWindowFocus();
    }
    if (ImGui::Begin("Layers", &show_layers_, ImGuiWindowFlags_NoFocusOnAppearing))
    {
        using Action = LayerEdit::Action;
        const LayerList& list = frame.layers;
        if (ImGui::Button("New layer..."))
        {
            new_layer_ = NewLayer();
            new_layer_.open = true;
        }
        _new_layer_popup(list, false);
        std::map<std::string, std::vector<const LayerElement*>> elements;
        std::set<std::string> collide;
        for (const LayerElement& element : list.elements)
        {
            if (element.listed)
                elements[element.layer].push_back(&element);
            if (element.collides)
                collide.insert(element.layer);
        }

        for (const auto& [layer, visible] : list.layers)
        {
            const std::vector<const LayerElement*>& members = elements[layer];
            ImGui::PushID(layer.c_str());
            if (icon_button("##eye", visible ? Icon::EYE : Icon::EYE_CLOSED, visible ? "Hide the layer" : "Show the layer"))
                _edit_layers(visible ? Action::HIDE : Action::SHOW, layer);
            ImGui::SameLine(0, ImGui::GetStyle().ItemInnerSpacing.x);
            if (!visible)
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            const bool open = ImGui::TreeNodeEx("##layer", ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_FramePadding
                                                               | (members.empty() ? ImGuiTreeNodeFlags_Leaf : 0),
                                                "%s (%zu)", layer.c_str(), members.size());
            if (!visible)
                ImGui::PopStyleColor();
            const bool is_default = layer == Layers::DEFAULT;
            ImGui::SetItemTooltip("%s", is_default ? "Where everything is until it is moved to another layer"
                                        : layer == Layers::MEASUREMENTS ? "Where the measured distances are until they are moved to another layer. Right click: remove it"
                                        : layer == Layers::SENSORS ? "Where the sensors are until they are moved to another layer. Right click: remove it"
                                                   : "Drag here what goes to this layer. Right click: remove it");
            if (ImGui::BeginDragDropTarget())
            {
                if (ImGui::AcceptDragDropPayload(LAYER_ELEMENT_PAYLOAD) && dragged_element_ && dragged_element_->layer != layer)
                    _edit_layers(Action::MOVE, layer, &*dragged_element_);
                ImGui::EndDragDropTarget();
            }
            if (!is_default && ImGui::BeginPopupContextItem("##layer_menu"))
            {
                if (ImGui::MenuItem("Remove"))
                    _edit_layers(Action::REMOVE, layer);
                ImGui::SetItemTooltip("What it has goes to the layer \"%s\"", Layers::DEFAULT);
                ImGui::EndPopup();
            }
            const float indent = ICON_BUTTON_WIDTH * ImGui::GetFrameHeight();
            if (!visible && collide.count(layer))
            {
                ImGui::Indent(indent);
                hidden_but_collides();
                ImGui::Unindent(indent);
            }
            if (open)
            {
                // Below the name of the layer. Only those that are seen: there can be thousands
                ImGui::Indent(indent);
                ImGuiListClipper clipper;
                clipper.Begin(static_cast<int>(members.size()));
                while (clipper.Step())
                    for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; i++)
                        _layer_row(frame.m, list, *members[static_cast<std::size_t>(i)], visible);
                ImGui::Unindent(indent);
                ImGui::TreePop();
            }
            ImGui::PopID();
        }
        if (list.elements.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            ImGui::TextWrapped("The objects, robots, cameras, lights, sensors, reference frames, trails, arrows, texts, callouts, measurements, zones, ghosts and point clouds are listed here.");
            ImGui::PopStyleColor();
        }
    }
    ImGui::End();
}

// An element in its layer
void MujocoGui::_layer_row(const mjModel* m, const LayerList& list, const LayerElement& element, const bool& visible)
{
    const std::string label = layer_element_label(element);
    ImGui::PushID(static_cast<int>(element.type));
    ImGui::PushID(element.name.c_str());
    if (ImGui::Selectable("##element") && has_parent_layer(element.type))
    {
        const mjtObj type = object_type(element.type);
        if (const int id = mj_name2id(m, type, element.name.c_str()); id >= (type == mjOBJ_BODY ? 1 : 0))
        {
            _select(m, type, id);
            reveal_selection_ = true;
        }
    }
    // Its texts are drawn over it. They are cut at the side of the panel
    const ImU32 disabled = ImGui::GetColorU32(ImGuiCol_TextDisabled);
    const ImVec2 position = ImGui::GetItemRectMin() + ImVec2(0.5f * ImGui::GetStyle().ItemSpacing.x, 0.5f * ImGui::GetStyle().ItemSpacing.y);
    ImGui::GetWindowDrawList()->AddText(position, disabled, layer_element_kind(element.type));
    ImGui::GetWindowDrawList()->AddText(position + ImVec2(5.5f * ImGui::GetFontSize(), 0),
                                        visible && element.shown ? ImGui::GetColorU32(ImGuiCol_Text) : disabled, label.c_str());
    if (!element.shown)
        ImGui::SetItemTooltip("It is hidden in %s.\nDrag it to another layer, or right click",
                              element.type == Simulator::LAYER_ELEMENT::BODY ? "Scene" : "Visualization");
    else
        ImGui::SetItemTooltip("Drag it to another layer, or right click");
    if (ImGui::BeginDragDropSource())
    {
        dragged_element_ = element;
        ImGui::SetDragDropPayload(LAYER_ELEMENT_PAYLOAD, nullptr, 0);
        ImGui::TextUnformatted(label.c_str());
        ImGui::EndDragDropSource();
    }
    if (ImGui::BeginPopupContextItem("##element_menu"))
    {
        if (ImGui::BeginMenu("Move to"))
        {
            for (const auto& [layer, layer_visible] : list.layers)
            {
                ImGui::PushID(layer.c_str());
                if (ImGui::MenuItem(layer.c_str(), nullptr, layer == element.layer) && layer != element.layer)
                    _edit_layers(LayerEdit::Action::MOVE, layer, &element);
                ImGui::PopID();
            }
            ImGui::Separator();
            if (ImGui::MenuItem("New layer..."))
            {
                new_layer_ = NewLayer();
                new_layer_.open = true;
                new_layer_.element = element;
            }
            ImGui::EndMenu();
        }
        ImGui::EndPopup();
    }
    ImGui::PopID();
    ImGui::PopID();
}

/**
 * @brief _element_layer shows the layer of a body, a camera, a light or a sensor in the Properties panel, to change it.
 */
void MujocoGui::_element_layer(const LayerList& list, const Simulator::LAYER_ELEMENT& type, const char* name)
{
    const auto element = std::find_if(list.elements.begin(), list.elements.end(), [&](const LayerElement& e) {
        return name && e.type == type && e.name == name; });
    if (element == list.elements.end())
        return;
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted("Layer");
    ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##layer", element->layer.c_str()))
    {
        for (const auto& [layer, visible] : list.layers)
        {
            ImGui::PushID(layer.c_str());
            if (ImGui::Selectable(layer.c_str(), layer == element->layer) && layer != element->layer)
                _edit_layers(LayerEdit::Action::MOVE, layer, &*element);
            ImGui::PopID();
        }
        ImGui::Separator();
        if (ImGui::Selectable("New layer..."))
        {
            new_layer_ = NewLayer();
            new_layer_.open = new_layer_.in_properties = true;
            new_layer_.element = *element;
        }
        ImGui::EndCombo();
    }
    else
        ImGui::SetItemTooltip("%s", type == Simulator::LAYER_ELEMENT::CAMERA
                                        ? "To hide its drawing with the others of its layer (Layers panel). It has the same images"
                                        : type == Simulator::LAYER_ELEMENT::LIGHT
                                        ? "To hide its drawing with the others of its layer (Layers panel). It shines the same"
                                        : type == Simulator::LAYER_ELEMENT::SENSOR
                                        ? "To hide its drawing with the others of its layer (Layers panel). It measures the same"
                                        : type == Simulator::LAYER_ELEMENT::MEASUREMENT || type == Simulator::LAYER_ELEMENT::CALLOUT
                                              || type == Simulator::LAYER_ELEMENT::SCREEN_TEXT
                                        ? "To hide it with the others of its layer (Layers panel)"
                                        : "To hide it with the others of its layer (Layers panel), with what hangs from it");
    _new_layer_popup(list, true);
    if (const auto layer = list.layers.find(element->layer); layer != list.layers.end() && !layer->second)
    {
        if (element->collides)
            hidden_but_collides();
        else
            ImGui::TextDisabled("Its layer is hidden");
    }
    else if (type == Simulator::LAYER_ELEMENT::BODY && !element->shown)
    {
        if (element->collides)
            hidden_but_collides();
        else
            ImGui::TextDisabled("Hidden in Scene");
    }
    ImGui::Spacing();
}

void MujocoGui::_new_layer_popup(const LayerList& list, const bool& in_properties)
{
    if (new_layer_.in_properties != in_properties)
        return;
    if (std::exchange(new_layer_.open, false))
        ImGui::OpenPopup("##new_layer");
    if (!ImGui::BeginPopup("##new_layer"))
        return;
    ImGui::TextUnformatted("Name of the layer");
    if (ImGui::IsWindowAppearing())
        ImGui::SetKeyboardFocusHere();
    ImGui::SetNextItemWidth(12 * ImGui::GetFontSize());
    bool create = ImGui::InputText("##name", new_layer_.name, sizeof(new_layer_.name), ImGuiInputTextFlags_EnterReturnsTrue);
    const std::string name = new_layer_.name;
    const bool exists = list.layers.count(name) > 0;
    ImGui::SameLine();
    ImGui::BeginDisabled(name.empty() || exists);
    create = ImGui::Button("Create") || create;
    ImGui::EndDisabled();
    if (exists)
        ImGui::TextDisabled("There is already one");
    if (create && !name.empty() && !exists)
    {
        if (new_layer_.element)
            _edit_layers(LayerEdit::Action::MOVE, name, &*new_layer_.element);
        else
            _edit_layers(LayerEdit::Action::ADD, name);
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
}

/**
 * @brief _physics_panel shows how the simulation is computed, which is part of the model, to change it. Only in an editor: in a
 *        program, its code decides it.
 */
void MujocoGui::_physics_panel(const Frame& frame)
{
    if (!show_physics_ || !is_editor_)
        return;
    if (ImGui::Begin("Physics", &show_physics_))
    {
        using INTEGRATOR = SceneBuilder::INTEGRATOR;
        struct Choice
        {
            INTEGRATOR integrator;
            int value;  // mjtIntegrator
            const char* description;
        };
        static constexpr Choice CHOICES[] = {
            {INTEGRATOR::IMPLICITFAST, mjINT_IMPLICITFAST, "Stable with stiff actuators, damping and contacts: the best one for robots"},
            {INTEGRATOR::IMPLICIT, mjINT_IMPLICIT, "As implicitfast, with more terms in its derivatives. It is slower"},
            {INTEGRATOR::EULER, mjINT_EULER, "The default of MuJoCo: that of the files that do not have one"},
            {INTEGRATOR::RK4, mjINT_RK4, "Computes the forces four times per step. It is slower, but much more accurate\n"
                                         "for smooth motions without contacts"}};
        const mjOption& option = frame.m->opt;
        ImGui::BeginDisabled(frame.replay.active);

        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Integrator");
        ImGui::SetItemTooltip("How MuJoCo computes the velocities and the positions after each step");
        ImGui::SameLine(ImGui::GetFontSize() * 6.0f);
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::BeginCombo("##integrator", integrator_name(option.integrator)))
        {
            for (const Choice& choice : CHOICES)
            {
                const bool selected = option.integrator == choice.value;
                if (ImGui::Selectable(integrator_name(choice.value), selected) && !selected)
                {
                    SceneEdit edit;
                    edit.action = SceneEdit::Action::SET_INTEGRATOR;
                    edit.integrator = choice.integrator;
                    _request_edit(edit);
                }
                ImGui::SetItemTooltip("%s", choice.description);
                if (selected)
                    ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }

        // It changes when the edit ends: each change stops the simulation for an instant, and ends its recording
        double timestep = edited_timestep_.value_or(1000 * option.timestep);
        scalar_row("Timestep", &timestep, 0.01f, "%.4g ms");
        const bool changed = ImGui::IsItemDeactivatedAfterEdit();
        edited_timestep_ = ImGui::IsItemActive() ? std::optional<double>(timestep) : std::nullopt;
        ImGui::SetItemTooltip("The simulated time of each step. With a smaller one, the simulation is more accurate and more\n"
                              "stable, but it needs more steps for the same time.\n"
                              "Drag it, or double-click to type it. It ends the recording of the simulation, if there is one.");
        if (changed && timestep > 0 && timestep / 1000 != option.timestep)  // with 0, it stays as it was
        {
            SceneEdit edit;
            edit.action = SceneEdit::Action::SET_TIMESTEP;
            edit.timestep = timestep / 1000;
            _request_edit(edit);
        }
        ImGui::EndDisabled();

        if (frame.replay.active)
            ImGui::TextDisabled("Those of the recording");
        else if (timestep > 0)
            ImGui::TextDisabled("%.0f steps per second", 1000 / timestep);
    }
    ImGui::End();
}

/**
 * @brief _plugins_panel shows the settings of the plugins, to change them, below their drawings, values and buttons. It is only there while
 *        a plugin has some. The plugins only tell what they have: everything is drawn here.
 */
void MujocoGui::_plugins_panel()
{
    if (!show_plugins_)
        return;
    const std::vector<LoadedPlugin> plugins = _document().plugins;
    if (!has_settings(plugins))
        return;
    if (ImGui::Begin("Plugins", &show_plugins_))
    {
        float label_width = 4 * ImGui::GetFontSize();
        for (const LoadedPlugin& plugin : plugins)
        {
            for (const PluginSetting& setting : plugin.settings)
                label_width = std::max(label_width, ImGui::CalcTextSize(setting.name.c_str()).x);
            for (const PluginItem& item : plugin.items)
                if (item.type == PluginItem::TYPE::VALUE)
                    label_width = std::max(label_width, ImGui::CalcTextSize(item.name.c_str()).x);
        }
        label_width = std::min(label_width + ImGui::GetStyle().ItemSpacing.x, 0.5f * ImGui::GetContentRegionAvail().x);
        for (const LoadedPlugin& plugin : plugins)
        {
            if (plugin.settings.empty() && plugin.items.empty())
                continue;
            ImGui::PushID(plugin.name.c_str());
            ImGui::SeparatorText(plugin.name.c_str());
            _plugin_items(plugin, label_width);
            for (const PluginSetting& setting : plugin.settings)
                _setting_row(plugin.name, setting, label_width);
            ImGui::PopID();
        }
    }
    ImGui::End();
}

/**
 * @brief _plugin_items draws what a plugin has besides its settings. The buttons that are together share the rows.
 */
void MujocoGui::_plugin_items(const LoadedPlugin& plugin, const float& label_width)
{
    const ImGuiStyle& style = ImGui::GetStyle();
    bool after_button = false;
    ImGui::PushID("items");  // a setting can have the same name
    for (const PluginItem& item : plugin.items)
    {
        ImGui::PushID(item.name.c_str());
        if (item.type == PluginItem::TYPE::BUTTON)
        {
            const float width = ImGui::CalcTextSize(item.name.c_str()).x + 2 * style.FramePadding.x;
            const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
            if (after_button && ImGui::GetItemRectMax().x + style.ItemSpacing.x + width <= right)
                ImGui::SameLine();
            // Its name is not an ID of ImGui, which would hide what is after ##
            const bool pressed = ImGui::Button("##button", ImVec2(width, 0));
            const ImVec2 corner = ImGui::GetItemRectMin();
            ImGui::GetWindowDrawList()->AddText(corner + style.FramePadding, ImGui::GetColorU32(ImGuiCol_Text), item.name.c_str());
            if (pressed)
                _call([name = plugin.name, button = item.name](Simulator& sim) { sim.press_plugin_button(name, button); },
                      "The button \"" + item.name + "\" failed");
            if (!item.description.empty())
                ImGui::SetItemTooltip("%s", item.description.c_str());
        }
        else if (item.type == PluginItem::TYPE::DRAWING)
            _plugin_drawing(item);
        else
        {
            const float left = ImGui::GetCursorPosX();
            ImGui::TextUnformatted(item.name.c_str());
            if (!item.description.empty())
                ImGui::SetItemTooltip("%s", item.description.c_str());
            ImGui::SameLine(left + label_width);
            const PluginValue::TYPE type = item.value.type();
            if (type == PluginValue::TYPE::BOOLEAN)
                ImGui::TextUnformatted(item.value.as_bool() ? "Yes" : "No");
            else if (type == PluginValue::TYPE::NUMBER)
                ImGui::Text("%.6g", item.value.as_double());
            else if (type == PluginValue::TYPE::INTEGER)
                ImGui::Text("%d", item.value.as_int());
            else
                ImGui::TextWrapped("%s", item.value.as_text().c_str());
            if (!item.description.empty())
                ImGui::SetItemTooltip("%s", item.description.c_str());
        }
        after_button = item.type == PluginItem::TYPE::BUTTON;
        ImGui::PopID();
    }
    ImGui::PopID();
}

/**
 * @brief _plugin_drawing draws the shapes of a plugin, as large as the panel allows, up to a height.
 */
void MujocoGui::_plugin_drawing(const PluginItem& item)
{
    using SHAPE = PluginDrawing::SHAPE;
    const PluginDrawing& drawing = item.drawing;
    const float available = std::max(1.0f, ImGui::GetContentRegionAvail().x);
    const float scale = static_cast<float>(std::min(available / drawing.get_width(), 14.0 * ImGui::GetFontSize() / drawing.get_height()));
    const ImVec2 size(static_cast<float>(drawing.get_width()) * scale, static_cast<float>(drawing.get_height()) * scale);
    const ImVec2 origin = ImGui::GetCursorScreenPos() + ImVec2(std::floor(0.5f * (available - size.x)), 0);
    ImGui::Dummy(ImVec2(available, size.y));
    if (!ImGui::IsItemVisible())
        return;
    if (!item.description.empty())
        ImGui::SetItemTooltip("%s", item.description.c_str());

    const auto tone = [](const PluginDrawing::COLOR& name) {
        switch (name)
        {
        case PluginDrawing::COLOR::DIM:    return ImGui::GetColorU32(ImGuiCol_TextDisabled);
        case PluginDrawing::COLOR::ACCENT: return ImGui::GetColorU32(color(ACCENT));
        case PluginDrawing::COLOR::RED:    return TOOL_AXIS_COLORS[0];
        case PluginDrawing::COLOR::GREEN:  return TOOL_AXIS_COLORS[1];
        case PluginDrawing::COLOR::BLUE:   return TOOL_AXIS_COLORS[2];
        case PluginDrawing::COLOR::YELLOW: return ImGui::GetColorU32(color(SELECTION));
        default:                           return ImGui::GetColorU32(ImGuiCol_Text);
        }
    };
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->PushClipRect(origin, origin + size, true);
    const float thickness = 1.5f * content_scale_;
    for (const PluginDrawing::Shape& shape : drawing.get_shapes())
    {
        const ImU32 col = tone(shape.color);
        const ImVec2 p = origin + ImVec2(static_cast<float>(shape.x), static_cast<float>(shape.y)) * scale;
        const ImVec2 end = p + ImVec2(static_cast<float>(shape.width), static_cast<float>(shape.height)) * scale;
        const float length = static_cast<float>(shape.size) * scale;
        if (shape.type == SHAPE::LINE)
            draw->AddLine(p, end, col, thickness);
        else if (shape.type == SHAPE::CIRCLE && shape.filled)
            draw->AddCircleFilled(p, length, col);
        else if (shape.type == SHAPE::CIRCLE)
            draw->AddCircle(p, length, col, 0, thickness);
        else if (shape.type == SHAPE::RECTANGLE && shape.filled)
            draw->AddRectFilled(p, end, col, length);
        else if (shape.type == SHAPE::RECTANGLE)
            draw->AddRect(p, end, col, length, thickness);
        else if (length >= 1)
        {
            const ImVec2 text = ImGui::GetFont()->CalcTextSizeA(length, FLT_MAX, 0, shape.text.c_str());
            draw->AddText(ImGui::GetFont(), length, p - text * 0.5f, col, shape.text.c_str());
        }
    }
    draw->PopClipRect();
}

/**
 * @brief _setting_row draws a setting. What is dragged or written changes when it ends, since the plugin may need some time for it,
 *        e.g., to connect again to its robot.
 */
void MujocoGui::_setting_row(const std::string& plugin, const PluginSetting& setting, const float& label_width)
{
    using TYPE = PluginValue::TYPE;
    ImGui::PushID(setting.name.c_str());
    const bool is_edited = edited_setting_ && edited_setting_->plugin == plugin && edited_setting_->setting == setting.name
                           && edited_setting_->value.type() == setting.value.type();
    PluginValue value = is_edited ? edited_setting_->value : setting.value;
    const TYPE type = value.type();
    const bool is_number = type == TYPE::INTEGER || type == TYPE::NUMBER;
    const bool has_range = is_number && std::isfinite(setting.min) && std::isfinite(setting.max);

    std::string help = setting.description;
    auto add_help = [&](const std::string& text) { help += (help.empty() ? "" : "\n") + text; };
    if (has_range)
        add_help("From " + text_of(setting.min) + " to " + text_of(setting.max));
    if (is_number)
        add_help(has_range ? "Drag it, or Ctrl+click to type it" : "Drag it, or double-click to type it");
    if (setting.is_file && !setting.value.as_text().empty())
        add_help(setting.value.as_text());  // it is often too long for the panel

    const float left = ImGui::GetCursorPosX();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(setting.name.c_str());
    if (!help.empty())
        ImGui::SetItemTooltip("%s", help.c_str());
    ImGui::SameLine(left + label_width);
    const float button_width = ImGui::GetFrameHeight();
    ImGui::SetNextItemWidth(setting.is_file ? -(button_width + ImGui::GetStyle().ItemInnerSpacing.x) : -FLT_MIN);

    bool changed = false;
    if (type == TYPE::BOOLEAN)
    {
        bool flag = value.as_bool();
        changed = ImGui::Checkbox("##value", &flag);
        value = flag;
    }
    else if (!setting.choices.empty())
    {
        if (ImGui::BeginCombo("##value", value.as_text().c_str()))
        {
            for (const std::string& choice : setting.choices)
            {
                const bool selected = choice == setting.value.as_text();
                ImGui::PushID(choice.c_str());
                if (ImGui::Selectable(choice.empty() ? "(none)" : choice.c_str(), selected) && !selected)
                {
                    value = choice;
                    changed = true;
                }
                ImGui::PopID();
                if (selected)
                    ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }
    }
    else
    {
        if (type == TYPE::TEXT)
        {
            const std::string text = value.as_text();
            std::vector<char> buffer(text.size() + 1024, 0);
            std::copy(text.begin(), text.end(), buffer.begin());
            ImGui::InputText("##value", buffer.data(), buffer.size());
            value = std::string(buffer.data());
        }
        else
        {
            const ImGuiSliderFlags flags = ImGuiSliderFlags_AlwaysClamp;
            if (type == TYPE::INTEGER)
            {
                int number = value.as_int();
                const int low = static_cast<int>(std::max<double>(std::ceil(setting.min), INT_MIN / 2)),
                          high = static_cast<int>(std::min<double>(std::floor(setting.max), INT_MAX / 2));
                if (has_range)
                    ImGui::SliderInt("##value", &number, low, high, "%d", flags);
                else
                    ImGui::DragInt("##value", &number, 0.2f, low, high, "%d", flags);
                value = number;
            }
            else
            {
                double number = value.as_double();
                const double low = std::max(setting.min, -DBL_MAX / 2), high = std::min(setting.max, DBL_MAX / 2);
                if (has_range)
                {
                    // About a thousandth of its range, and all the digits that were written
                    const std::string digits = text_of(setting.value);
                    const std::size_t point = digits.find('.');
                    const int written = point == std::string::npos || digits.find('e') != std::string::npos
                                            ? 0 : static_cast<int>(digits.size() - point - 1);
                    const int needed = static_cast<int>(std::ceil(3 - std::log10(std::max(setting.max - setting.min, 1e-9))));
                    const std::string format = "%." + std::to_string(std::clamp(std::max(written, needed), 0, 12)) + "f";
                    ImGui::SliderScalar("##value", ImGuiDataType_Double, &number, &low, &high, format.c_str(), flags);
                }
                else
                    ImGui::DragScalar("##value", ImGuiDataType_Double, &number,
                                      static_cast<float>(std::max(1e-4, 0.005 * std::abs(setting.value.as_double()))), &low, &high, "%.6g",
                                      flags | ImGuiSliderFlags_NoRoundToFormat);
                value = number;
            }
        }
        changed = ImGui::IsItemDeactivatedAfterEdit();
        if (ImGui::IsItemActive())
            edited_setting_ = {plugin, setting.name, value};
        else if (is_edited)
            edited_setting_.reset();
    }
    if (!help.empty() && !ImGui::IsItemActive())
        ImGui::SetItemTooltip("%s", help.c_str());
    SceneEdit edit;
    edit.action = SceneEdit::Action::SET_PLUGIN_SETTING;
    edit.plugin = plugin;
    edit.setting = setting.name;
    edit.value = value;
    if (setting.is_file)
    {
        ImGui::SameLine(0, ImGui::GetStyle().ItemInnerSpacing.x);
        const bool choose = ImGui::Button("##choose", ImVec2(button_width, button_width));
        const float size = ImGui::GetFontSize();
        draw_file_icon(FileIcon::FOLDER, ImGui::GetItemRectMin() + ImVec2(1, 1) * (0.5f * (button_width - size)), size);
        ImGui::SetItemTooltip("Choose the file");
        if (choose)
        {
            setting_edit_ = edit;
            setting_extensions_ = setting.extensions;
            _open_file_dialog(FileRequest::Action::SETTING, std::filesystem::path(setting.value.as_text()).parent_path().string(), "");
        }
    }
    if (changed && value != setting.value)
        _request_edit(edit);
    ImGui::PopID();
}

/**
 * @brief _profiler_panel shows what takes the time of a simulation step, and the size of the problem that it
 *        solves (View menu). It measures while it is open.
 */
void MujocoGui::_profiler_panel(const Frame& frame)
{
    if (!show_profiler_)
    {
        clear_profiler();
        return;
    }
    _update_profiler(frame.state);
    if (ImGui::Begin("Profiler", &show_profiler_))
    {
        auto explain = [](const char* text) {
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", text);
        };
        if (profiler_points_.empty())
            {
            ImGui::PushTextWrapPos(0);
            ImGui::TextDisabled("Play or step the simulation to measure it.");
            ImGui::PopTextWrapPos();
        }
        else
        {
            // The numbers are the mean of the last second, to be readable
            StepTimes mean, all;  // of the last second, and of the chart
            for (const ProfilerPoint& p : profiler_points_)
            {
                if (p.time > profiler_points_.back().time - 1)
                    mean.add(p.times);
                all.add(p.times);
            }
            const double step = mean.mean(), slowest = all.slowest;
            const double timestep = 1e6*frame.m->opt.timestep;
            ImGui::Text("Step %.0f us, %.1f %% of %g ms", step, 100*step/timestep, timestep/1000);
            explain("Mean time to compute a step in the last second. To run in real time, it must be\n"
                    "less than the timestep (the simulated time of a step).");
            ImGui::Text("Avg %.1f us, std. dev. %.1f us", all.mean(), all.standard_deviation());
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("Average and standard deviation of the time to compute a step, of the %d steps\n"
                                  "of the chart (the last %g s). The line of the chart is this average.",
                                  all.steps, PROFILER_TIME);
            if (slowest > timestep)
                ImGui::TextColored(color(SELECTION), "Slowest %.0f us: over the timestep", slowest);
            else
                ImGui::Text("Slowest %.0f us", slowest);
            explain("The slowest step of the chart (the last 10 s). A step slower than the timestep\n"
                    "delays the simulation, which then catches up with real time.");
            _profiler_chart(7.0f*ImGui::GetFontSize(), all.mean());

            const ImGuiTableFlags flags = ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp;
            if (ImGui::BeginTable("##phases", 3, flags))
            {
                for (const StepPhase& phase : STEP_PHASES)
                {
                    const double us = phase.time(mean)/mean.steps;
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    const float side = 0.7f*ImGui::GetFontSize();
                    const ImVec2 p = ImGui::GetCursorScreenPos() + ImVec2(0, 0.5f*(ImGui::GetTextLineHeight() - side));
                    ImGui::GetWindowDrawList()->AddRectFilled(p, p + ImVec2(side, side), phase.color, 2);
                    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 1.6f*side);
                    ImGui::TextUnformatted(phase.name);
                    explain(phase.description);
                    ImGui::TableNextColumn();
                    ImGui::Text("%.0f us", us);
                    ImGui::TableNextColumn();
                    ImGui::Text("%.0f %%", 100*us/step);
                }
                ImGui::EndTable();
            }
        }

        ImGui::SeparatorText("Size");
        if (ImGui::BeginTable("##sizes", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
        {
            ImGui::TableSetupColumn("Name");
            ImGui::TableSetupColumn("Value");
            ImGui::TableSetupColumn("History", ImGuiTableColumnFlags_WidthStretch);
            const State& s = frame.state;
            struct Size
            {
                const char* name;
                int value;
                const char* description;
                int ProfilerPoint::* history;  // null: it does not change
            };
            const Size sizes[] = {
                {"Contacts", s.contacts, "Contact points between the geoms", &ProfilerPoint::contacts},
                {"Constraints", s.constraints, "Scalar constraints: several per contact, joint limits, friction, ...",
                 &ProfilerPoint::constraints},
                {"Solver iterations", s.solver_iterations, "Iterations of the solver in the last step",
                 &ProfilerPoint::solver_iterations},
                {"DoF", static_cast<int>(frame.m->nv), "Degrees of freedom of all the joints (nv)", nullptr},
                {"Bodies", static_cast<int>(frame.m->nbody), "Including the world", nullptr}};
            for (const Size& size : sizes)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(size.name);
                explain(size.description);
                ImGui::TableNextColumn();
                ImGui::Text("%d", size.value);
                ImGui::TableNextColumn();
                if (!size.history || profiler_points_.size() < 2)
                    continue;
                // Its history, from 0 to its largest value
                const ImVec2 origin = ImGui::GetCursorScreenPos();
                const ImVec2 area(ImGui::GetContentRegionAvail().x, ImGui::GetTextLineHeight());
                ImGui::Dummy(area);
                int largest = 1;
                for (const ProfilerPoint& p : profiler_points_)
                    largest = std::max(largest, p.*size.history);
                const double end = profiler_points_.back().time;
                std::vector<ImVec2> line;
                for (const ProfilerPoint& p : profiler_points_)
                    line.emplace_back(origin.x + area.x*static_cast<float>(1 - (end - p.time)/PROFILER_TIME),
                                      origin.y + 1 + (area.y - 2)*(1 - static_cast<float>(p.*size.history)/largest));
                ImDrawList* draw = ImGui::GetWindowDrawList();
                draw->PushClipRect(origin, origin + area, true);
                draw->AddPolyline(line.data(), static_cast<int>(line.size()), ImGui::GetColorU32(ImGuiCol_TextDisabled),
                                  std::max(1.0f, content_scale_));
                draw->PopClipRect();
            }
            ImGui::EndTable();
        }
    }
    ImGui::End();
}


//--------------------------------------------------------------------------------------------------
// Plots
//--------------------------------------------------------------------------------------------------

namespace
{
using PlotKind = MujocoGui::PlotSource::Kind;

/**
 * @brief plot_title returns the title of the plot of a joint or a sensor, with the unit of a joint.
 */
std::string plot_title(const mjModel* m, const PlotKind& kind, const int& object, const std::string& name)
{
    if (kind == PlotKind::SENSOR)
        return name;
    const bool hinge = m->jnt_type[object] == mjJNT_HINGE;
    switch (kind)
    {
    case PlotKind::JOINT_POSITION: return name + ": position " + (hinge ? "(rad)" : "(m)");
    case PlotKind::JOINT_VELOCITY: return name + ": velocity " + (hinge ? "(rad/s)" : "(m/s)");
    default:                       return name + ": actuator force " + (hinge ? "(N m)" : "(N)");
    }
}

/**
 * @brief plot_line_names returns the names of the lines of a plot, for the legend. A single line has none.
 */
std::vector<std::string> plot_line_names(const bool& is_joint, const bool& is_sensor, const std::size_t& lines)
{
    if (is_joint)
        return lines == 2 ? std::vector<std::string>{"measured", "command"} : std::vector<std::string>{""};
    if (lines == 1)
        return {""};
    if (is_sensor && lines == 3)
        return {"x", "y", "z"};
    if (is_sensor && lines == 4)
        return {"w", "x", "y", "z"};  // a quaternion
    std::vector<std::string> names;
    for (std::size_t i = 0; i < lines; i++)
        names.push_back(std::to_string(i));
    return names;
}

/**
 * @brief plot_limits returns the limits of a joint, or of the force of its actuator, if it has them.
 */
bool plot_limits(const mjModel* m, const MujocoGui::PlotSource& source, double limits[2])
{
    const int j = source.object;
    const int a = source.actuator;
    auto set = [&](const mjtNum* range, const double& scale) {
        limits[0] = std::min(range[0] * scale, range[1] * scale);
        limits[1] = std::max(range[0] * scale, range[1] * scale);
        return limits[1] > limits[0];
    };
    if (source.kind == PlotKind::JOINT_POSITION)
        return m->jnt_limited[j] && set(m->jnt_range + 2 * j, 1);
    if (source.kind != PlotKind::JOINT_FORCE)
        return false;
    if (m->jnt_actfrclimited[j])
        return set(m->jnt_actfrcrange + 2 * j, 1);
    if (a < 0)
        return false;
    const double gear = m->actuator_gear[6 * a];
    if (m->actuator_forcelimited[a])
        return set(m->actuator_forcerange + 2 * a, gear);
    // A motor, by the limits of its control
    if (m->actuator_ctrllimited[a] && m->actuator_plugin[a] < 0 && m->actuator_biastype[a] == mjBIAS_NONE && m->actuator_gaintype[a] == mjGAIN_FIXED)
        return set(m->actuator_ctrlrange + 2 * a, gear * m->actuator_gainprm[mjNGAIN * a]);
    return false;
}
}  // namespace

void MujocoGui::clear_plots()
{
    plots_.clear();
    plots_changed_ = false;
    plots_frozen_ = false;
}

std::vector<MujocoGui::PlotSource> MujocoGui::update_plots(const mjModel* m)
{
    std::vector<PlotSource> sources;
    std::erase_if(plots_, [&](Plot& plot) {
        if (plot.of_program)
            return false;
        PlotSource& source = plot.source;
        const bool is_sensor = source.kind == PlotKind::SENSOR;
        const mjtObj type = is_sensor ? mjOBJ_SENSOR : mjOBJ_JOINT;
        if (!plot.name.empty())
            source.object = mj_name2id(m, type, plot.name.c_str());
        else if (source.object >= (is_sensor ? m->nsensor : m->njnt) || mj_id2name(m, type, source.object))
            source.object = -1;  // without a name, only its place identifies it
        if (source.object < 0 || (!is_sensor && !has_single_dof(m, source.object)))
            return true;
        source.actuator = -1;
        for (int i = 0; i < m->nu && !is_sensor && source.actuator < 0; i++)
            if ((m->actuator_trntype[i] == mjTRN_JOINT || m->actuator_trntype[i] == mjTRN_JOINTINPARENT)
                && m->actuator_trnid[2 * i] == source.object)
                source.actuator = i;
        sources.push_back(source);
        return false;
    });
    plots_changed_ = false;
    return sources;
}

void MujocoGui::add_samples(const SignalBuffer::Samples& samples,
                            const std::function<std::string(const int&)>& program_name)
{
    for (std::size_t i = 0; i + 3 <= samples.size();)
    {
        const int id = static_cast<int>(samples[i]);
        const std::size_t n = static_cast<std::size_t>(samples[i + 2]);
        if (id == SignalBuffer::CLEAR)
        {
            for (Plot& plot : plots_)
                plot.history.clear();
        }
        else
        {
            auto plot = std::find_if(plots_.begin(), plots_.end(), [&](const Plot& p) { return p.source.id == id; });
            if (plot == plots_.end() && id < 0)  // a new signal of the program
            {
                plot = plots_.insert(plots_.end(), Plot());
                plot->of_program = true;
                plot->source.id = id;
                plot->name = program_name(id);
                show_plots_ = true;
            }
            if (plot != plots_.end())  // or it was just closed
                plot->history.add(samples[i + 1], samples.data() + i + 3, n);
        }
        i += 3 + n;
    }
}

void MujocoGui::add_plot(const mjModel* m, const PlotSource::Kind& kind, const int& object)
{
    show_plots_ = true;
    for (const Plot& plot : plots_)
        if (!plot.of_program && plot.source.kind == kind && plot.source.object == object)
            return;
    Plot plot;
    const char* name = mj_id2name(m, kind == PlotKind::SENSOR ? mjOBJ_SENSOR : mjOBJ_JOINT, object);
    plot.name = name ? name : "";
    plot.source.kind = kind;
    plot.source.object = object;
    plot.source.id = ++plots_added_;
    plots_.push_back(std::move(plot));
    plots_changed_ = true;
}

void MujocoGui::_joint_plot_menu(const mjModel* m, const int& joint)
{
    if (ImGui::MenuItem("Plot the position"))
        add_plot(m, PlotKind::JOINT_POSITION, joint);
    if (ImGui::MenuItem("Plot the velocity"))
        add_plot(m, PlotKind::JOINT_VELOCITY, joint);
    if (ImGui::MenuItem("Plot the actuator force"))
        add_plot(m, PlotKind::JOINT_FORCE, joint);
}

void MujocoGui::_add_plot_menu(const mjModel* m)
{
    if (ImGui::BeginMenu("Joint", m->njnt > 0))
    {
        const std::vector<Robot> robots = joints_by_robot(m);
        for (const Robot& robot : robots)
        {
            ImGui::PushID(robot.root);
            if (robots.size() == 1 || ImGui::BeginMenu(body_label(m, robot.root).c_str()))
            {
                for (const Limb& limb : robot.limbs)
                    for (const int& j : limb.joints)
                    {
                        ImGui::PushID(j);
                        if (ImGui::BeginMenu(object_label(m, mjOBJ_JOINT, j, "joint").c_str()))
                        {
                            _joint_plot_menu(m, j);
                            ImGui::EndMenu();
                        }
                        ImGui::PopID();
                    }
                if (robots.size() > 1)
                    ImGui::EndMenu();
            }
            ImGui::PopID();
        }
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Sensor", m->nsensor > 0))
    {
        for (int i = 0; i < m->nsensor; i++)
        {
            ImGui::PushID(i);
            if (ImGui::MenuItem(object_label(m, mjOBJ_SENSOR, i, "sensor").c_str()))
                add_plot(m, PlotKind::SENSOR, i);
            ImGui::PopID();
        }
        ImGui::EndMenu();
    }
    // Those of the program that were closed
    const bool has_closed = std::any_of(plots_.begin(), plots_.end(), [](const Plot& p) { return !p.shown; });
    if (ImGui::BeginMenu("Signal of the program", has_closed))
    {
        for (Plot& plot : plots_)
            if (!plot.shown && ImGui::MenuItem(plot.name.c_str()))
                plot.shown = true;
        ImGui::EndMenu();
    }
}

void MujocoGui::remove_plot(const std::string& name)
{
    std::erase_if(plots_, [&](const Plot& plot) { return !plot.of_program && plot.name == name; });
    for (Plot& plot : plots_)
        plot.shown = plot.shown && plot.name != name;
    plots_changed_ = true;
}

void MujocoGui::remove_plots()
{
    std::erase_if(plots_, [](const Plot& plot) { return !plot.of_program; });
    for (Plot& plot : plots_)
        plot.shown = false;
    plots_changed_ = true;
    plots_frozen_ = false;
}

void MujocoGui::set_plot_time(const int& seconds)
{
    plot_seconds_ = seconds;
}

void MujocoGui::set_plots_frozen(const bool& frozen)
{
    if (frozen == plots_frozen_)
        return;
    plots_frozen_ = frozen;
    for (Plot& plot : plots_)
        plot.frozen = frozen ? plot.history : SignalHistory();
}

std::function<void(const std::string&)> MujocoGui::plots_to_save() const
{
    auto signals = std::make_shared<std::vector<SignalColumns>>();
    for (const Plot& plot : plots_)
    {
        const SignalHistory& history = plots_frozen_ ? plot.frozen : plot.history;
        if (!plot.shown || history.size() == 0)
            continue;
        const bool is_sensor = !plot.of_program && plot.source.kind == PlotKind::SENSOR;
        const bool is_joint = !plot.of_program && !is_sensor;
        std::string name = !plot.name.empty() ? plot.name
                                              : (is_joint ? "joint" : "sensor") + std::to_string(plot.source.object);
        if (is_joint)
            name += plot.source.kind == PlotKind::JOINT_POSITION ? ".position"
                    : plot.source.kind == PlotKind::JOINT_VELOCITY ? ".velocity" : ".force";
        SignalColumns columns;
        for (const std::string& line : plot_line_names(is_joint, is_sensor, history.lines()))
            columns.names.push_back(line.empty() || line == "measured" ? name : name + "." + line);
        columns.history = history;
        signals->push_back(std::move(columns));
    }
    const double a = plot_time_[0], b = plot_time_[1];
    if (signals->empty())
        return nullptr;
    return [signals, a, b](const std::string& file) { write_signals(file, *signals, a, b); };
}

void MujocoGui::_plots_bar(const Frame& frame)
{
    const bool has_plots = std::any_of(plots_.begin(), plots_.end(), [](const Plot& p) { return p.shown; });
    if (ImGui::Button("Add"))
        ImGui::OpenPopup("##add");
    if (ImGui::BeginPopup("##add"))
    {
        _add_plot_menu(frame.m);
        ImGui::EndPopup();
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(!has_plots);
    if (ImGui::Button(plots_frozen_ ? "Resume" : "Freeze"))
        set_plots_frozen(!plots_frozen_);
    ImGui::SetItemTooltip("%s", plots_frozen_ ? "Show the last values again"
                                              : "Stop the plots to look at them, while the simulation goes on:\n"
                                                "drag to move, scroll to zoom, double-click to fit");
    ImGui::SameLine();
    ImGui::BeginDisabled(frame.capture_busy);
    if (ImGui::Button("Save CSV"))
        if (const auto save = plots_to_save())
            _request_capture(CaptureRequest::Action::SAVE_PLOTS, save);
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("Save the values of the times shown, in the folder captures");
    ImGui::SameLine();
    if (ImGui::Button("Remove all"))
        remove_plots();
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(plots_frozen_);
    ImGui::SetNextItemWidth(5 * ImGui::GetFontSize());
    if (ImGui::BeginCombo("##seconds", (std::to_string(plot_seconds_) + " s").c_str()))
    {
        for (const int seconds : {1, 2, 5, 10, 30, 60})
            if (ImGui::Selectable((std::to_string(seconds) + " s").c_str(), seconds == plot_seconds_))
                set_plot_time(seconds);
        ImGui::EndCombo();
    }
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("Time shown, in seconds of the simulation");
}

namespace
{
using MESSAGE = Simulator::MESSAGE;

ImVec4 message_color(const MESSAGE& type)
{
    return type == MESSAGE::FAILURE ? color(0xEE6A5F) : type == MESSAGE::WARNING ? color(SELECTION)
                                                                                 : ImGui::GetStyleColorVec4(ImGuiCol_Text);
}

// "1 warning", "2 warnings"
std::string count_of(const int& number, const char* name)
{
    return std::to_string(number) + " " + name + (number == 1 ? "" : "s");
}

std::string message_clock(const MessageLog::Entry& entry)
{
    const std::time_t time = std::chrono::system_clock::to_time_t(entry.clock);
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local, &time);
#else
    localtime_r(&time, &local);
#endif
    char text[16];
    std::strftime(text, sizeof(text), "%H:%M:%S", &local);
    return text;
}
}  // namespace

/**
 * @brief _unread_messages shows in the status bar how many warnings and errors were not in the Messages panel yet. A click opens
 *        it.
 */
void MujocoGui::_unread_messages()
{
    if (messages_version_ != messages_.version())
    {
        messages_version_ = messages_.version();
        entries_ = messages_.entries();
    }
    int warnings = 0, errors = 0;
    for (auto it = entries_.rbegin(); it != entries_.rend() && it->id > seen_message_; ++it)
    {
        warnings += it->type == MESSAGE::WARNING;
        errors += it->type == MESSAGE::FAILURE;
    }
    if (warnings + errors == 0)
        return;
    std::string text = errors > 0 ? count_of(errors, "error") : "";
    if (warnings > 0)
        text += (errors > 0 ? ", " : "") + count_of(warnings, "warning");
    status_separator();
    ImGui::TextColored(message_color(errors > 0 ? MESSAGE::FAILURE : MESSAGE::WARNING), "%s", text.c_str());
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Click to open the Messages panel");
    if (ImGui::IsItemClicked())
        show_messages_ = open_messages_ = true;
}

/**
 * @brief _messages_panel lists the messages of the program, the window and MuJoCo (Simulator::log_message()).
 */
void MujocoGui::_messages_panel()
{
    if (!show_messages_)
        return;
    ImGui::SetNextWindowSize(ImVec2(40, 14) * ImGui::GetFontSize(), ImGuiCond_FirstUseEver);  // if it is not docked
    if (std::exchange(open_messages_, false))
        ImGui::SetNextWindowFocus();
    if (ImGui::Begin("Messages", &show_messages_, ImGuiWindowFlags_NoFocusOnAppearing))
    {
        // What is listed. The number of messages of each type is on its button.
        std::array<int, 3> count{};
        for (const auto& entry : entries_)
            count[static_cast<std::size_t>(entry.type)]++;
        const char* const names[] = {"Info", "Warnings", "Errors"};
        // All in a line. If it does not fit, the names are only in the tooltips.
        const ImGuiStyle& style = ImGui::GetStyle();
        std::array<std::string, 3> labels;
        float width = ImGui::CalcTextSize("CopyClear").x + 4 * style.FramePadding.x + style.ItemSpacing.x;
        for (std::size_t i = 0; i < count.size(); i++)
        {
            labels[i] = std::string(names[i]) + " (" + std::to_string(count[i]) + ")";
            width += ImGui::GetFrameHeight() + style.ItemInnerSpacing.x + ImGui::CalcTextSize(labels[i].c_str()).x
                     + style.ItemSpacing.x;
        }
        const bool with_names = width <= ImGui::GetContentRegionAvail().x;
        for (std::size_t i = 0; i < count.size(); i++)
        {
            const std::string label = (with_names ? labels[i] : std::to_string(count[i])) + "###" + names[i];
            ImGui::PushStyleColor(ImGuiCol_Text, message_color(static_cast<MESSAGE>(i)));
            ImGui::Checkbox(label.c_str(), &show_message_types_[i]);
            ImGui::PopStyleColor();
            if (!with_names)
                ImGui::SetItemTooltip("%s", names[i]);
            ImGui::SameLine();
        }
        auto is_listed = [this](const MessageLog::Entry& entry) {
            return show_message_types_[static_cast<std::size_t>(entry.type)];
        };
        ImGui::BeginDisabled(entries_.empty());
        if (ImGui::Button("Copy"))
        {
            std::string text;
            for (const auto& entry : entries_)
            {
                if (!is_listed(entry))
                    continue;
                const char* const labels[] = {"", "WARNING: ", "ERROR: "};
                char time[32];
                std::snprintf(time, sizeof(time), "  t = %.3f s  ", entry.time);
                text += message_clock(entry) + time + labels[static_cast<int>(entry.type)] + entry.text;
                if (entry.count > 1)
                    text += " (" + std::to_string(entry.count) + " times)";
                text += (entry.details.empty() ? "" : "\n    " + entry.details) + "\n";
            }
            // GLFW only uses the clipboard in the main thread
            _call([text](Simulator&) { glfwSetClipboardString(nullptr, text.c_str()); });
        }
        ImGui::SetItemTooltip("Copy those that are listed, e.g., to report a problem");
        ImGui::SameLine();
        if (ImGui::Button("Clear"))
            _call([](Simulator& sim) { sim.clear_messages(); });
        ImGui::EndDisabled();

        // Without the clock if there is little place for the messages. It is then shown with the mouse over the time.
        const bool with_clock = ImGui::GetContentRegionAvail().x > 32 * ImGui::GetFontSize();
        if (ImGui::BeginTable("##messages", 3, ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg, ImGui::GetContentRegionAvail()))
        {
            ImGui::TableSetupColumn("Clock", ImGuiTableColumnFlags_WidthFixed
                                                 | (with_clock ? ImGuiTableColumnFlags_None : ImGuiTableColumnFlags_Disabled),
                                    ImGui::CalcTextSize("00:00:00").x);
            ImGui::TableSetupColumn("Time", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("0000.000 s").x);
            ImGui::TableSetupColumn("Message", ImGuiTableColumnFlags_WidthStretch);
            // The last ones are seen as they come, unless the user scrolled up
            const bool at_the_end = ImGui::GetScrollY() >= ImGui::GetScrollMaxY();
            for (const auto& entry : entries_)
            {
                if (!is_listed(entry))
                    continue;
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", message_clock(entry).c_str());
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%.3f s", entry.time);
                ImGui::SetItemTooltip("Simulated time, at %s", message_clock(entry).c_str());
                ImGui::TableNextColumn();
                ImGui::PushTextWrapPos(0);
                const std::string times = entry.count > 1 ? "  \u00D7" + std::to_string(entry.count) : "";
                ImGui::TextColored(message_color(entry.type), "%s%s", entry.text.c_str(), times.c_str());
                if (!entry.details.empty())
                    ImGui::TextDisabled("%s", entry.details.c_str());
                ImGui::PopTextWrapPos();
            }
            if (at_the_end)
                ImGui::SetScrollHereY(1);
            ImGui::EndTable();
        }
        if (!entries_.empty())
            seen_message_ = entries_.back().id;
    }
    ImGui::End();
}

/**
 * @brief _library_panel shows the objects of SceneBuilder::add_asset(), and the models of the folders of the user, with their
 *        images, to add them to the scene: their categories, the images, and what the selected one is.
 */
void MujocoGui::_library_panel(const Frame& frame)
{
    if (!show_library_)
    {
        library_in_front_ = false;
        return;
    }
    const float em = ImGui::GetFontSize();
    ImGui::SetNextWindowSize(ImVec2(50, 18) * em, ImGuiCond_FirstUseEver);  // if it is not docked
    if (!std::exchange(library_in_front_, true))
        ImGui::SetNextWindowFocus();
    if (ImGui::Begin("Library", &show_library_, ImGuiWindowFlags_NoFocusOnAppearing))
    {
        _update_library(frame.thumbnails);
        // What fits: a narrow panel only has the images, and chooses the category in a list
        const float width = ImGui::GetContentRegionAvail().x;
        const bool with_categories = width > 32 * em, with_details = width > 48 * em;
        if (with_categories)
        {
            if (ImGui::BeginChild("##categories", ImVec2(11 * em, 0)))
                _library_places(false);
            ImGui::EndChild();
            ImGui::SameLine();
        }
        const float details_width = with_details ? 14 * em + ImGui::GetStyle().ItemSpacing.x : 0;
        if (ImGui::BeginChild("##objects", ImVec2(ImGui::GetContentRegionAvail().x - details_width, 0)))
        {
            const float button = ImGui::CalcTextSize("Original").x + 2 * ImGui::GetStyle().FramePadding.x;
            const float space = 2 * button + ImGui::GetStyle().ItemSpacing.x;
            if (!with_categories)
            {
                const float width_left = ImGui::GetContentRegionAvail().x - space - 5 * em - ImGui::GetStyle().ItemSpacing.x;
                ImGui::SetNextItemWidth(width_left >= 6 * em ? std::min(11 * em, width_left) : -1);
                _library_places(true);
                if (width_left >= 6 * em)
                    ImGui::SameLine();
            }
            const float available = ImGui::GetContentRegionAvail().x;
            const bool beside = available >= space + 5 * em;
            ImGui::SetNextItemWidth(std::min(18 * em, beside ? available - space : available));
            ImGui::InputTextWithHint("##search", "Search", library_search_, sizeof(library_search_));
            if (beside)
                ImGui::SameLine();

            // Two adjoining buttons, with the background in use highlighted.
            ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
            for (const bool studio : {true, false})
            {
                if (!studio)
                    ImGui::SameLine(0, 0);
                const bool selected = library_studio_ == studio;
                if (selected)
                    ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_Header));
                if (ImGui::Button(studio ? "Studio" : "Original", ImVec2(button, 0)))
                    library_studio_ = studio;
                if (selected)
                    ImGui::PopStyleColor();
                ImGui::SetItemTooltip("%s", studio ? "Show thumbnails on a grey studio background"
                                                   : "Use the original picture or the preview floor and light");
            }
            ImGui::PopStyleVar();
            if (frame.thumbnails)
                frame.thumbnails->set_studio(library_studio_);
            if (ImGui::BeginChild("##grid"))
                _library_grid(frame, !with_details);
            ImGui::EndChild();
        }
        ImGui::EndChild();
        if (with_details)
        {
            ImGui::SameLine();
            if (ImGui::BeginChild("##details"))
                _library_details(frame);
            ImGui::EndChild();
        }
    }
    ImGui::End();
}

/**
 * @brief _library_places chooses what the panel shows: a category, or a folder of the user. It also adds and removes the folders.
 * @param in_a_list For a narrow panel, which has no column for them
 */
void MujocoGui::_library_places(const bool& in_a_list)
{
    const auto shown = std::find_if(library_sources_.begin(), library_sources_.end(),
                                    [this](const LibrarySource& s) { return s.folder == library_folder_; });
    if (in_a_list)
    {
        const bool open = ImGui::BeginCombo("##category", shown != library_sources_.end() ? shown->name.c_str()
                                                                                          : LIBRARY_CATEGORIES[library_category_]);
        if (!open)
        {
            if (shown != library_sources_.end())
                _library_folder_menu(shown->folder);
            return;
        }
    }
    const bool has_robots = std::any_of(library_.begin(), library_.end(), [](const LibraryItem& item) { return item.robot != nullptr; });
    for (int i = 0; i < IM_ARRAYSIZE(LIBRARY_CATEGORIES); i++)
        if ((i != ROBOTS_CATEGORY || has_robots) && ImGui::Selectable(LIBRARY_CATEGORIES[i], library_folder_.empty() && i == library_category_))
        {
            library_category_ = i;
            library_folder_.clear();
        }
    if (!library_sources_.empty())
        ImGui::Separator();
    for (const LibrarySource& source : library_sources_)
    {
        ImGui::PushID(source.folder.c_str());
        if (ImGui::Selectable(source.name.c_str(), source.folder == library_folder_))
            library_folder_ = source.folder;
        ImGui::SetItemTooltip("%s\nRight-click to read it again, or to remove it", source.folder.c_str());
        _library_folder_menu(source.folder);
        ImGui::PopID();
    }
    ImGui::Separator();
    if (ImGui::Selectable("Add folder..."))
        _open_file_dialog(FileRequest::Action::LIBRARY_FOLDER, "", "");
    ImGui::SetItemTooltip("Show the models of a folder, e.g., that of MuJoCo Menagerie");
    if (in_a_list)
        ImGui::EndCombo();
}

/**
 * @brief _library_folder_menu is the menu of the last item, which is a folder of the library.
 */
void MujocoGui::_library_folder_menu(const std::string& folder)
{
    if (!ImGui::BeginPopupContextItem("##library_folder", ImGuiPopupFlags_MouseButtonRight))
        return;
    if (ImGui::MenuItem("Read again"))
        _call([folder](Simulator& sim) { sim.add_library_folder(folder); }, "The folder was not read");
    if (ImGui::MenuItem("Remove from the library"))
        _call([folder](Simulator& sim) { sim.remove_library_folder(folder); }, "The folder was not removed");
    ImGui::EndPopup();
}

/**
 * @brief _update_library lists the objects the first time, and copies the new images to their textures.
 */
void MujocoGui::_update_library(ThumbnailRenderer* thumbnails)
{
    if (library_.empty())
    {
        for (const std::string& asset : SceneBuilder::get_asset_names())
        {
            const bool is_environment = asset.rfind(ENVIRONMENT_PREFIX, 0) == 0;
            LibraryItem item;
            item.object = asset;
            item.label = asset_label(is_environment ? asset.substr(ENVIRONMENT_PREFIX.size()) : asset);
            item.description = asset_description(asset);
            item.category = is_environment ? 3 : asset.rfind(FLOOR_PREFIX, 0) == 0 ? 2 : 1;
            library_.push_back(std::move(item));
        }
        std::stable_sort(library_.begin(), library_.end(),
                         [](const LibraryItem& a, const LibraryItem& b) { return a.category < b.category; });
    }
    _update_library_robots(thumbnails);
    _update_library_folders(thumbnails);
    if (!thumbnails)
    {
        wants_thumbnails_ = true;
        return;
    }
    for (ModelDetails& details : thumbnails->take_details())
        library_details_[details.file] = std::move(details);
    for (const Thumbnail& thumbnail : thumbnails->take_finished())
    {
        LibraryImage& image = library_images_[thumbnail.object];
        std::copy(thumbnail.low, thumbnail.low + 3, image.low);
        std::copy(thumbnail.high, thumbnail.high + 3, image.high);
        if (thumbnail.rgb.empty())
            continue;
        GLint previous_texture, previous_alignment;
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
        glGetIntegerv(GL_UNPACK_ALIGNMENT, &previous_alignment);
        if (!image.texture)
            glGenTextures(1, &image.texture);
        glBindTexture(GL_TEXTURE_2D, image.texture);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, Thumbnail::WIDTH, Thumbnail::HEIGHT, 0, GL_RGB, GL_UNSIGNED_BYTE,
                     thumbnail.rgb.data());
        glPixelStorei(GL_UNPACK_ALIGNMENT, previous_alignment);
        glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(previous_texture));
    }
}

/**
 * @brief _update_library_robots lists the robots of the program (Simulator::add_library_robot()), if they changed.
 */
void MujocoGui::_update_library_robots(ThumbnailRenderer* thumbnails)
{
    const int version = robots_.version();
    if (version == robots_version_ && robots_with_images_ == (thumbnails != nullptr))
        return;
    robots_version_ = version;
    robots_with_images_ = thumbnails != nullptr;
    std::erase_if(library_, [](const LibraryItem& item) { return item.robot != nullptr; });
    auto place = std::find_if(library_.begin(), library_.end(), [](const LibraryItem& item) { return !item.folder.empty(); });
    std::set<std::string> objects;
    for (const RobotLibrary::Robot& robot : robots_.robots())
    {
        LibraryItem item;
        item.object = "robot:" + std::to_string(robot.id);
        item.label = robot.name;
        item.description = robot.description;
        item.category = ROBOTS_CATEGORY;
        item.robot = robot.robot;
        objects.insert(item.object);
        if (thumbnails)
            thumbnails->set_robot(item.object, robot.robot);
        place = std::next(library_.insert(place, std::move(item)));
    }
    if (objects.empty() && library_category_ == ROBOTS_CATEGORY)
        library_category_ = 0;
    // The images of those that were removed
    std::erase_if(library_images_, [&](const auto& entry) {
        const bool is_removed = entry.first.rfind("robot:", 0) == 0 && !objects.count(entry.first);
        if (is_removed && entry.second.texture)
            glDeleteTextures(1, &entry.second.texture);
        return is_removed;
    });
}

/**
 * @brief _update_library_folders reads the folders that were added (Simulator::add_library_folder()), in other threads, and
 *        forgets those that were removed.
 */
void MujocoGui::_update_library_folders(ThumbnailRenderer* thumbnails)
{
    const std::vector<std::string> folders = file_history_.library_folders();
    std::set<std::string> read_again;
    {
        std::lock_guard<std::mutex> lock(requests_mutex_);
        read_again.swap(library_reads_);
    }
    auto forget_models = [&](const std::string& folder) {
        std::erase_if(library_, [&](const LibraryItem& item) { return item.folder == folder; });
    };
    for (auto source = library_sources_.begin(); source != library_sources_.end();)
    {
        const std::string folder = source->folder;
        const bool is_removed = std::find(folders.begin(), folders.end(), folder) == folders.end();
        if (!is_removed && !read_again.count(folder))
        {
            ++source;
            continue;
        }
        source = library_sources_.erase(source);
        forget_models(folder);
        if (is_removed)
        {
            if (library_folder_ == folder)
                library_folder_.clear();
            continue;
        }
        // The files may have changed
        const std::string prefix = (std::filesystem::path(folder) / "").string();
        auto is_inside = [&](const auto& entry) { return entry.first.rfind(prefix, 0) == 0; };
        for (const auto& entry : library_images_)
            if (is_inside(entry) && entry.second.texture)
                glDeleteTextures(1, &entry.second.texture);
        std::erase_if(library_images_, is_inside);
        std::erase_if(library_details_, is_inside);
        if (thumbnails)
            thumbnails->forget(folder);
    }

    // In the order of the list
    auto place = library_sources_.begin();
    for (const std::string& folder : folders)
    {
        if (place != library_sources_.end() && place->folder == folder)
        {
            ++place;
            continue;
        }
        LibrarySource& source = *library_sources_.emplace(place);
        source.folder = folder;
        source.name = std::filesystem::path(folder).filename().string();
        if (source.name.empty())
            source.name = folder;
        source.models = std::async(std::launch::async, [folder, &stop = source.stop]() { return find_library_models(folder, stop); });
        if (folder == library_new_folder_)
        {
            library_folder_ = folder;
            library_new_folder_.clear();
        }
    }

    for (LibrarySource& source : library_sources_)
    {
        if (!source.models.valid() || source.models.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            continue;
        try
        {
            for (LibraryModel& model : source.models.get())
            {
                LibraryItem item;
                item.object = model.files.front();
                const bool is_environment = is_environment_file(item.object);
                item.label = is_environment ? asset_label(without_environment_prefix(model.name)) : std::move(model.name);
                item.category = is_environment ? 3 : 0;
                item.description = std::filesystem::path(item.object).lexically_relative(source.folder).string();
                item.folder = source.folder;
                item.files = std::move(model.files);
                library_.push_back(std::move(item));
            }
        }
        catch (const std::exception& e)
        {
            source.error = e.what();
        }
    }
}

/**
 * @brief _library_grid draws the images of the category that match the search. A click selects one, and a double click adds it.
 * @param with_tooltips Say there what each one is, if the panel has no place for _library_details().
 */
void MujocoGui::_library_grid(const Frame& frame, const bool& with_tooltips)
{
    const float em = ImGui::GetFontSize();
    const ImGuiStyle& style = ImGui::GetStyle();
    const float line = ImGui::GetTextLineHeight(), padding = 0.25f * em;
    const ImVec2 space = ImGui::GetContentRegionAvail();
    // A whole row always fits. In a low panel, without the names, which are also in the tooltips
    const float name_height = space.y < 3.5f * em + line + 3 * padding ? 0 : line + padding;
    const float image_height = std::clamp(space.y - name_height - 2 * padding, 2.5f * em, 7.0f * em);
    const ImVec2 image_size(image_height * Thumbnail::WIDTH / Thumbnail::HEIGHT, image_height);
    const ImVec2 cell(image_size.x + 2 * padding, image_size.y + name_height + 2 * padding);
    const int columns = std::max(1, static_cast<int>((space.x + style.ItemSpacing.x) / (cell.x + style.ItemSpacing.x)));
    const std::string search = lower_case(library_search_);
    int shown = 0;
    for (const LibraryItem& item : library_)
    {
        if (!library_folder_.empty() ? item.folder != library_folder_ : library_category_ != 0 && item.category != library_category_)
            continue;
        if (!search.empty() && lower_case(item.label).find(search) == std::string::npos
            && lower_case(item.description).find(search) == std::string::npos)
            continue;
        if (shown++ % columns != 0)
            ImGui::SameLine();
        const ImVec2 corner = ImGui::GetCursorScreenPos();
        ImGui::PushID(item.folder.c_str());  // a folder can be inside another one
        if (ImGui::InvisibleButton(item.object.c_str(), cell))
        {
            library_selection_ = item.object;
            library_variant_ = item.object;
        }
        ImGui::PopID();
        _library_drag_source(frame, item);
        if (!ImGui::IsItemVisible())
            continue;
        const bool hovered = ImGui::IsItemHovered();
        if (hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
            _add_library_item(frame.cam, item);
        const float text_width = name_height > 0 ? ImGui::CalcTextSize(item.label.c_str()).x : 0;
        if ((with_tooltips || name_height == 0 || text_width > image_size.x) && ImGui::BeginItemTooltip())
        {
            ImGui::PushTextWrapPos(24 * em);
            ImGui::TextUnformatted(item.label.c_str());
            if (with_tooltips)
            {
                ImGui::TextDisabled("%s", item.description.c_str());
                ImGui::TextDisabled("Double-click to add it, or drag it to the 3D view");
            }
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
        if (frame.thumbnails)
            frame.thumbnails->request(item.object);  // the first time

        ImDrawList* draw = ImGui::GetWindowDrawList();
        const float rounding = style.FrameRounding;
        const bool selected = item.object == library_selection_;
        const ImGuiCol background = selected ? ImGuiCol_Header : hovered ? ImGuiCol_FrameBgHovered : ImGuiCol_FrameBg;
        draw->AddRectFilled(corner, corner + cell, ImGui::GetColorU32(background), rounding + padding);
        if (selected)
            draw->AddRect(corner, corner + cell, ImGui::GetColorU32(color(ACCENT)), rounding + padding, content_scale_);
        const ImVec2 image = corner + ImVec2(padding, padding);
        const auto rendered = library_images_.find(item.object);
        if (rendered != library_images_.end() && rendered->second.texture)
            draw->AddImageRounded(static_cast<ImTextureID>(rendered->second.texture), image, image + image_size, ImVec2(0, 0), ImVec2(1, 1),
                                  IM_COL32_WHITE, rounding);
        else
            draw->AddRectFilled(image, image + image_size, ImGui::GetColorU32(ImGuiCol_WindowBg), rounding);
        if (name_height == 0)
            continue;
        const float text_x = image.x + std::max(0.0f, 0.5f * (image_size.x - text_width));
        const ImVec2 text(text_x, image.y + image_size.y + padding);
        ImGui::RenderTextEllipsis(draw, text, ImVec2(image.x + image_size.x, text.y + line), image.x + image_size.x,
                                  item.label.c_str(), nullptr, nullptr);
    }
    if (shown > 0)
        return;
    const auto source = std::find_if(library_sources_.begin(), library_sources_.end(),
                                     [this](const LibrarySource& s) { return s.folder == library_folder_; });
    if (source != library_sources_.end() && source->models.valid())
        ImGui::TextDisabled("Reading the folder...");
    else if (source != library_sources_.end() && !source->error.empty())
        ImGui::TextDisabled("%s", source->error.c_str());
    else if (search.empty())
        ImGui::TextDisabled("There are no models (.xml) in this folder");
    else
        ImGui::TextDisabled("Nothing matches the search");
}

/**
 * @brief _library_drag_source starts to drag the last item, which shows an object, to the 3D view.
 */
void MujocoGui::_library_drag_source(const Frame& frame, const LibraryItem& item)
{
    if (!ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceNoPreviewTooltip))
        return;
    ImGui::SetDragDropPayload(LIBRARY_PAYLOAD, nullptr, 0);
    if (library_drag_.object.empty())
    {
        library_drag_.object = item.object;
        library_drag_.label = item.label;
        // The variant that is chosen in the details, if it is the selected one
        library_drag_.file = item.object == library_selection_ && !library_variant_.empty() ? library_variant_ : item.object;
        if (frame.thumbnails && !item.folder.empty())
            frame.thumbnails->request_details(library_drag_.file);
    }
    ImGui::EndDragDropSource();
    // On the 3D view, its box is shown instead
    if (!library_drag_.on_view && ImGui::BeginTooltip())
    {
        const float height = 4 * ImGui::GetFontSize();
        if (const auto image = library_images_.find(item.object); image != library_images_.end() && image->second.texture)
            ImGui::Image(static_cast<ImTextureID>(image->second.texture), ImVec2(height * Thumbnail::WIDTH / Thumbnail::HEIGHT, height));
        ImGui::TextUnformatted(item.label.c_str());
        ImGui::EndTooltip();
    }
}

/**
 * @brief _library_details says what the selected object is, and adds it.
 */
void MujocoGui::_library_details(const Frame& frame)
{
    const auto item = std::find_if(library_.begin(), library_.end(),
                                   [this](const LibraryItem& i) { return i.object == library_selection_; });
    if (item == library_.end())
    {
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("Select an object to see what it is, double-click it to add it, or drag it to the 3D view");
        ImGui::PopTextWrapPos();
        return;
    }
    // The button is always seen: the text can be longer than the panel
    if (ImGui::BeginChild("##text", ImVec2(0, -ImGui::GetFrameHeightWithSpacing())))
    {
        ImGui::PushTextWrapPos(0);
        ImGui::TextUnformatted(item->label.c_str());
        const bool is_model = !item->folder.empty() || item->robot;
        if (item->robot)
            ImGui::TextDisabled("Robot of this program");
        else if (!is_model)
        {
            ImGui::TextDisabled("%s", item->object.c_str());
            ImGui::SetItemTooltip("Its name for SceneBuilder::add_asset()");
        }
        else if (item->files.size() > 1)
        {
            // The model or a variant
            const std::string variant = std::filesystem::path(library_variant_).filename().string();
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::BeginCombo("##variant", variant.c_str()))
            {
                for (const std::string& file : item->files)
                    if (ImGui::Selectable(std::filesystem::path(file).filename().string().c_str(), file == library_variant_))
                        library_variant_ = file;
                ImGui::EndCombo();
            }
            ImGui::SetItemTooltip("The variants of this model\n%s", variant.c_str());
        }
        else
            ImGui::TextDisabled("%s", std::filesystem::path(item->object).filename().string().c_str());
        ImGui::Spacing();
        if (is_model)
        {
            if (frame.thumbnails)
                frame.thumbnails->request_details(library_variant_);  // the first time
            if (const auto found = library_details_.find(library_variant_); found == library_details_.end())
                ImGui::TextDisabled("Loading...");
            else if (const ModelDetails& details = found->second; !details.error.empty())
                ImGui::TextColored(color(SELECTION), "It cannot be added: %s", details.error.c_str());
            else
            {
                ImGui::Text("%d %s, %d DoF, %d %s", details.bodies, details.bodies == 1 ? "body" : "bodies", details.dof,
                            details.actuators, details.actuators == 1 ? "actuator" : "actuators");
                ImGui::TextDisabled("Size: %.3g x %.3g x %.3g m", details.high[0] - details.low[0],
                                    details.high[1] - details.low[1], details.high[2] - details.low[2]);
            }
            if (item->robot)
                ImGui::TextUnformatted(item->description.c_str());
            else
                ImGui::TextDisabled("%s", short_folder(std::filesystem::path(library_variant_).parent_path().string()).c_str());
        }
        else
            ImGui::TextUnformatted(item->description.c_str());
        const auto image = library_images_.find(item->object);
        if (item->category == 1 && image != library_images_.end() && image->second.high[2] > image->second.low[2])
        {
            const LibraryImage& box = image->second;
            ImGui::TextDisabled("Size: %.2f x %.2f x %.2f m", box.high[0] - box.low[0], box.high[1] - box.low[1],
                                box.high[2] - box.low[2]);
        }
        else if (item->category == 2)
            ImGui::TextDisabled("It replaces the floor of the scene");
        else if (item->category == 3)
            ImGui::TextDisabled("It replaces the floor and the lights of the scene");
        ImGui::PopTextWrapPos();
    }
    ImGui::EndChild();
    ImGui::PushStyleColor(ImGuiCol_Button, color(ACCENT, 0.55f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color(ACCENT, 0.75f));
    if (ImGui::Button("Add", ImVec2(7 * ImGui::GetFontSize(), 0)))
        _add_library_item(frame.cam, *item, library_variant_);
    ImGui::PopStyleColor(2);
}

void MujocoGui::_plots_panel(const Frame& frame)
{
    if (!plots_frozen_)
    {
        plot_time_[1] = std::max(frame.state.time, static_cast<double>(plot_seconds_));
        plot_time_[0] = plot_time_[1] - plot_seconds_;
    }
    if (!show_plots_)
        return;
    ImGui::SetNextWindowSize(ImVec2(40, 20) * ImGui::GetFontSize(), ImGuiCond_FirstUseEver);  // if it is not docked
    if (ImGui::Begin("Plots", &show_plots_, ImGuiWindowFlags_NoFocusOnAppearing))
    {
        _plots_bar(frame);
        const int shown = static_cast<int>(std::count_if(plots_.begin(), plots_.end(),
                                                         [](const Plot& p) { return p.shown; }));
        const ImVec2 area = ImGui::GetContentRegionAvail();
        const float font = ImGui::GetFontSize();
        const int columns = std::clamp(static_cast<int>(area.x / (22 * font)), 1, std::max(1, shown));
        const int rows = (shown + columns - 1) / columns;
        bool hovered = false;
        if (shown == 0)
        {
            ImGui::PushTextWrapPos(0);
            ImGui::TextDisabled("Add a joint or a sensor here, or with a right click in their panels. "
                                "The program adds its signals with plot().");
            ImGui::PopTextWrapPos();
        }
        else if (ImGui::BeginTable("##plots", columns, ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchSame, area))
        {
            const float title = ImGui::GetTextLineHeightWithSpacing();
            const float padding = 2 * ImGui::GetStyle().CellPadding.y + ImGui::GetStyle().ItemSpacing.y;
            const float height = std::max(5 * font, area.y / static_cast<float>(rows) - title - padding);
            int closed = 0;
            for (const Plot& plot : plots_)
            {
                if (!plot.shown)
                    continue;
                ImGui::TableNextColumn();
                ImGui::PushID(plot.source.id);
                if (_draw_plot(frame.m, plot, ImGui::GetContentRegionAvail().x, height, hovered))
                    closed = plot.source.id;
                ImGui::PopID();
            }
            ImGui::EndTable();
            if (closed < 0)
            {
                for (Plot& plot : plots_)  // one of the program: its samples keep coming
                    plot.shown = plot.shown && plot.source.id != closed;
            }
            else if (closed > 0)
            {
                std::erase_if(plots_, [&](const Plot& plot) { return plot.source.id == closed; });
                plots_changed_ = true;
            }
        }
        plot_hover_ = hovered ? plot_next_hover_ : -DBL_MAX;
    }
    ImGui::End();
}

bool MujocoGui::_draw_plot(const mjModel* m, const Plot& plot, const float& width, const float& height, bool& hovered)
{
    const bool is_sensor = !plot.of_program && plot.source.kind == PlotKind::SENSOR;
    const bool is_joint = !plot.of_program && !is_sensor;

    std::string title = plot.name;
    if (!plot.of_program)
        title = plot_title(m, plot.source.kind, plot.source.object,
                           is_sensor ? object_label(m, mjOBJ_SENSOR, plot.source.object, "sensor")
                                     : object_label(m, mjOBJ_JOINT, plot.source.object, "joint"));
    const float left = ImGui::GetCursorPosX();
    ImGui::TextUnformatted(title.c_str());
    ImGui::SameLine();
    ImGui::SetCursorPosX(left + width - 1.2f * ImGui::GetFontSize());
    const bool closed = ImGui::SmallButton("\u00D7");
    ImGui::SetItemTooltip("Close this plot");

    // The points of each line, and their range
    const SignalHistory& history = plots_frozen_ ? plot.frozen : plot.history;
    const std::vector<std::string> names = plot_line_names(is_joint, is_sensor, history.lines());
    std::vector<std::vector<double>> times(history.lines()), values(history.lines());
    double low = DBL_MAX, high = -DBL_MAX;
    int drawn = 0;
    for (std::size_t line = 0; line < history.lines(); line++)
    {
        history.points(line, plot_time_[0], plot_time_[1],
                       static_cast<int>(width * ImGui::GetIO().DisplayFramebufferScale.x), times[line], values[line]);
        for (const double& v : values[line])
        {
            low = std::min(low, v);
            high = std::max(high, v);
        }
        if (!values[line].empty())
            drawn++;
    }
    double limits[2];
    const bool has_limits = is_joint && plot_limits(m, plot.source, limits);
    if (drawn == 0)
    {
        low = -1;
        high = 1;
    }
    else
    {
        // The limits are shown when the signal gets close to them
        if (has_limits && high > limits[0] + 0.75 * (limits[1] - limits[0]))
            high = std::max(high, limits[1]);
        if (has_limits && low < limits[1] - 0.75 * (limits[1] - limits[0]))
            low = std::min(low, limits[0]);
        // The noise of a constant signal is not enlarged
        const double least = std::max(1e-6, 1e-3 * std::max(std::abs(low), std::abs(high)));
        const double margin = 0.08 * (high - low) + std::max(0.0, 0.5 * (least - (high - low)));
        low -= margin;
        high += margin;
        if (drawn > 1)  // the legend is over the lines, not on them
        {
            const float line = ImGui::GetTextLineHeight();
            const float legend = std::min(0.4f, 1.6f * line / std::max(line, height - 1.5f * line));
            high += (high - low) * legend / (1 - legend);
        }
    }

    ImPlotFlags flags = ImPlotFlags_NoTitle | ImPlotFlags_NoMouseText | ImPlotFlags_NoMenus;
    if (drawn < 2)
        flags |= ImPlotFlags_NoLegend;
    if (!plots_frozen_)
        flags |= ImPlotFlags_NoBoxSelect;
    if (!ImPlot::BeginPlot("##plot", ImVec2(width, height), flags))
        return closed;
    ImPlot::SetupAxis(ImAxis_X1, nullptr, plots_frozen_ ? ImPlotAxisFlags_None : ImPlotAxisFlags_Lock);
    ImPlot::SetupAxisFormat(ImAxis_X1, "%g s");
    ImPlot::SetupAxisLinks(ImAxis_X1, &plot_time_[0], &plot_time_[1]);
    ImPlot::SetupAxisZoomConstraints(ImAxis_X1, 1e-3, 1e6);
    if (!plots_frozen_)
        ImPlot::SetupAxisLimits(ImAxis_Y1, low, high, ImPlotCond_Always);
    ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_Horizontal | ImPlotLegendFlags_NoMenus
                                                         | ImPlotLegendFlags_Reverse);  // as they are drawn

    if (has_limits)
    {
        ImPlotSpec spec;
        spec.LineColor = color(0xE0645C, 0.8f);
        spec.LineWeight = content_scale_;
        spec.Flags = static_cast<int>(ImPlotInfLinesFlags_Horizontal) | static_cast<int>(ImPlotItemFlags_NoFit)
                     | static_cast<int>(ImPlotItemFlags_NoLegend);
        ImPlot::PlotInfLines("##limits", limits, 2, spec);
    }
    // The first line (what is measured) over the others
    for (std::size_t i = history.lines(); i-- > 0;)
    {
        if (values[i].empty())
            continue;
        ImPlotSpec spec;
        spec.LineColor = ImPlot::GetColormapColor(static_cast<int>(i));
        spec.LineWeight = 1.5f * content_scale_;
        ImPlot::PlotLine(names[i].empty() ? "##line" : names[i].c_str(), times[i].data(), values[i].data(),
                         static_cast<int>(times[i].size()), spec);
    }

    // The values at the time under the mouse, which is marked in all the plots
    if (plot_hover_ >= plot_time_[0] && plot_hover_ <= plot_time_[1])
    {
        ImPlotSpec spec;
        spec.LineColor = color(0xD5D8DC, 0.5f);
        spec.LineWeight = content_scale_;
        spec.Flags = static_cast<int>(ImPlotItemFlags_NoFit) | static_cast<int>(ImPlotItemFlags_NoLegend);
        ImPlot::PlotInfLines("##mouse", &plot_hover_, 1, spec);
    }
    if (ImPlot::IsPlotHovered())
    {
        hovered = true;
        plot_next_hover_ = ImPlot::GetPlotMousePos().x;
        if (history.size() > 0)
        {
            const std::size_t i = history.nearest(plot_next_hover_);
            plot_next_hover_ = history.time(i);
            ImGui::BeginTooltip();
            ImGui::Text("t = %.3f s", history.time(i));
            for (std::size_t line = 0; line < history.lines(); line++)
                if (std::isfinite(history.value(i, line)))
                    ImGui::TextColored(ImPlot::GetColormapColor(static_cast<int>(line)), "%s%s%.5g", names[line].c_str(),
                                       names[line].empty() ? "" : "  ", history.value(i, line));
            ImGui::EndTooltip();
        }
    }
    ImPlot::EndPlot();
    return closed;
}

namespace
{
// mujoco_stage_assistant has the poses, the closed eyes, and two wider drawings: the one that celebrates, whose body begins after
// WIDE_LEFT pixels, and the one that sleeps
struct CappyImage
{
    static constexpr int WIDTH = 120, HEIGHT = 200, POSES = 8, WIDE = 192, WIDE_LEFT = 32;
    static constexpr int ALL = (POSES + 1) * WIDTH + 2 * WIDE;
};

/// Whether its eyes are closed at an instant: sometimes twice in a row
bool cappy_blinks(const double& time)
{
    constexpr double PERIOD = 4.3, BLINK = 0.15;  // seconds
    const double blink = std::fmod(time, PERIOD);
    const bool twice = std::fmod(time, 3 * PERIOD) < PERIOD;
    return blink < BLINK || (twice && blink > 2 * BLINK && blink < 3 * BLINK);
}
}  // namespace

/**
 * @brief _draw_logo draws the logo of the library. Its pixels are added to the texture of the fonts the
 *        first time, so that ImGui's backend manages it.
 */
void MujocoGui::_draw_logo(const float& size)
{
    const float part[4] = {0, 0, LOGO_SIZE, LOGO_SIZE};
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    const float corner_values[2] = {corner.x, corner.y};
    const float sizes[2] = {size, size};
    _draw_embedded(logo_, mujoco_stage_logo, LOGO_SIZE, LOGO_SIZE, part, corner_values, sizes);
    ImGui::Dummy(ImVec2(size, size));
}

void MujocoGui::_draw_embedded(int& id, const unsigned char* pixels, const int& width, const int& height, const float part[4],
                               const float corner[2], const float size[2])
{
    ImFontAtlas* atlas = ImGui::GetIO().Fonts;
    ImFontAtlasRect rect;
    if (id < 0)
    {
        id = atlas->AddCustomRect(width, height, &rect);
        if (id < 0)
            return;
        for (int row = 0; row < height; row++)
            std::memcpy(atlas->TexData->GetPixelsAt(rect.x, rect.y + row), pixels + 4 * width * row, 4 * width);
    }
    if (!atlas->GetCustomRect(id, &rect))  // it moves when the texture grows
        return;
    auto uv = [&](const float& x, const float& y) {
        return ImVec2(rect.uv0.x + (rect.uv1.x - rect.uv0.x) * x / width, rect.uv0.y + (rect.uv1.y - rect.uv0.y) * y / height);
    };
    const ImVec2 start(corner[0], corner[1]);
    ImGui::GetWindowDrawList()->AddImage(atlas->TexRef, start, start + ImVec2(size[0], size[1]), uv(part[0], part[1]),
                                         uv(part[2], part[3]));
}


/**
 * @brief _draw_cappy draws one of the poses of the capybara of the assistant, which blinks, in the current window.
 */
void MujocoGui::_draw_cappy(const Simulator::CAPPY& cappy, const float corner[2], const float size[2])
{
    // CELEBRATING is not among the poses
    const int pose = std::clamp(static_cast<int>(cappy) - (cappy > Simulator::CAPPY::CELEBRATING ? 1 : 0), 0, CappyImage::POSES - 1);
    auto draw = [&](const int& column) {
        const float first = static_cast<float>(column * CappyImage::WIDTH);
        const float part[4] = {first + 0.5f, 0, first + CappyImage::WIDTH - 0.5f, CappyImage::HEIGHT};
        _draw_embedded(assistant_image_, mujoco_stage_assistant, CappyImage::ALL, CappyImage::HEIGHT, part, corner, size);
    };
    draw(pose);
    if (cappy_blinks(ImGui::GetTime()))
        draw(CappyImage::POSES);
}


//--------------------------------------------------------------------------------------------------
// The assistant
//--------------------------------------------------------------------------------------------------

void MujocoGui::next_tip()
{
    if (show_assistant_)
        assistant_.click();
}

std::vector<std::string> MujocoGui::take_seen_tips()
{
    std::lock_guard<std::mutex> lock(requests_mutex_);
    return std::exchange(seen_tips_, {});
}

/// A text that opens a web page in the browser
static void web_link(const char* text, const char* address)
{
    if (ImGui::TextLink(text) && !open_url(address))
        std::cerr << "mujoco_stage: no program was found to open " << address << std::endl;
}

/**
 * @brief _update_assistant tells the assistant what the user is doing, and the new errors.
 */
void MujocoGui::_update_assistant(const Frame& frame)
{
    const long last_message = entries_.empty() ? assistant_message_ : entries_.back().id;  // see _unread_messages()
    if (!show_assistant_)
    {
        assistant_message_ = last_message;
        last_near_assistant_ = ImGui::GetTime();  // it is awake when it is shown
        assistant_.close();
        return;
    }
    const mjModel* m = frame.m;
    const int b = selected_body_;
    const Document document = _document();
    Assistant::Situation situation;
    situation.now = ImGui::GetTime();
    situation.busy = ImGui::IsAnyMouseDown() || ImGui::GetIO().WantTextInput || !library_drag_.object.empty()
                     || ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup) || frame.recording || frame.capture_busy;
    situation.reading = std::exchange(assistant_read_, false);
    if (situation.reading)
        last_near_assistant_ = situation.now;
    situation.idle = situation.now - last_input_;
    situation.away = situation.now - last_near_assistant_;
    situation.running = frame.statistics.running;
    situation.replaying = frame.replay.active;
    situation.simulation_time = frame.state.time;
    situation.real_time_factor = frame.statistics.stepped_by_program ? 1 : frame.statistics.real_time_factor;
    situation.bodies = m->nbody - 1;
    situation.added = static_cast<int>(added_.size());
    situation.sensors = m->nsensor;
    situation.moves_camera = view_rotated_ && view_moved_;
    situation.plots = show_plots_;
    situation.selected = b > 0;
    situation.selected_moves = b > 0 && m->body_weldid[b] != 0;
    situation.selected_fixed = b > 0 && _was_added(m, mjOBJ_BODY, b) && is_object(m, b) && !has_children(m, b) && m->body_parentid[b] == 0
                               && m->body_weldid[b] == 0 && m->body_mocapid[b] < 0;
    situation.modified = document.editor && document.modified;
    situation.realistic_available = frame.view_mode != Simulator::VIEW_MODE::REALISTIC
                                    && Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT);
    if (editor_panels_ || show_library_)
    {
        const std::vector<std::string> folders = file_history_.library_folders();
        if (assistant_folders_ != folders)
        {
            has_menagerie_ = has_collection(folders, "mujoco_menagerie", "franka_emika_panda/panda.xml");
            has_more_assets_ = has_collection(folders, "mujoco_stage_assets", "environments/plant/environment_plant.xml");
            assistant_folders_ = folders;
        }
        situation.without_menagerie = !has_menagerie_;
        situation.without_more_assets = !has_more_assets_;
    }
    const std::set<std::string> seen = assistant_.seen();
    assistant_.update(situation);
    for (const MessageLog::Entry& entry : entries_)
    {
        if (entry.id <= assistant_message_)
            continue;
        if (entry.cappy)
            assistant_.say(entry.text, *entry.cappy, entry.type != MESSAGE::INFO);
        else if (entry.type != MESSAGE::INFO)
            assistant_.explain(entry.text + "\n" + entry.details);
    }
    assistant_message_ = last_message;
    if (assistant_.seen().size() == seen.size())
        return;
    std::lock_guard<std::mutex> lock(requests_mutex_);
    for (const std::string& tip : assistant_.seen())
        if (!seen.count(tip))
            seen_tips_.push_back(tip);
}

/**
 * @brief _assistant draws the assistant in the bottom-left corner of the 3D view, and what it says beside it, or a small cloud
 *        if it is shrunk. It never takes the keyboard, and a click on it opens what is in the cloud, or asks for another tip.
 */
void MujocoGui::_assistant(const Frame&, const float view_rect[4])
{
    constexpr int IMAGE_WIDTH = CappyImage::WIDTH, IMAGE_HEIGHT = CappyImage::HEIGHT, POSES = CappyImage::POSES, WIDE = CappyImage::WIDE,
                  WIDE_LEFT = CappyImage::WIDE_LEFT;
    const float margin = 12 * content_scale_;
    const ImVec2 size = ImVec2(60, 100) * content_scale_;
    const ImVec2 view(view_rect[2] - view_rect[0], view_rect[3] - view_rect[1]);
    if (!show_assistant_ || view.x < 5 * size.x || view.y < 2 * size.y)
        return;

    const Assistant::Tip tip = assistant_.tip();
    const bool shrunk = assistant_.is_shrunk();
    const bool asleep = assistant_.is_asleep();
    const bool celebrating = !asleep && !tip.text.empty() && tip.cappy == Assistant::CAPPY::CELEBRATING;
    const char* const cloud_tooltip = tip.is_warning ? "Cappy has a warning: click to read it"
                                                    : "Cappy has a message: click to read it";
    const double time = ImGui::GetTime();
    const float room = 10 * content_scale_;  // for its jump
    ImVec2 corner(view_rect[0] + margin, view_rect[3] - margin - size.y);
    // In a view that is not very high, it is at the right of the toolbar
    const ImGuiWindow* tools = ImGui::FindWindowByName("##viewport_toolbar");
    if (tools && tools->WasActive && tools->Pos.y + tools->Size.y > corner.y - room)
        corner.x = std::max(corner.x, tools->Pos.x + tools->Size.x + 0.5f * margin);
    ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing
                             | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
    if (!library_drag_.object.empty())
        flags |= ImGuiWindowFlags_NoMouseInputs;  // what is dragged falls behind it

    const ImVec2 around = ImVec2(60, 60) * content_scale_;
    if (ImGui::IsMousePosValid() && ImRect(corner - around, corner + size + around).Contains(ImGui::GetIO().MousePos))
        last_near_assistant_ = time;

    if (celebrating)  // the confetti begins before its body
        corner.x = std::max(corner.x, view_rect[0] + WIDE_LEFT * size.x / IMAGE_WIDTH);
    ImGui::SetNextWindowPos(corner - ImVec2(0, room));
    ImGui::SetNextWindowSize(size + ImVec2(0, room));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    if (ImGui::Begin("##assistant", nullptr, flags | ImGuiWindowFlags_NoBackground))
    {
        ImGui::SetCursorPosY(room);
        if (ImGui::InvisibleButton("##cappy", size))
            assistant_.click();
        if (ImGui::IsItemHovered() && (tip.text.empty() || shrunk))
            ImGui::SetTooltip("%s", shrunk ? cloud_tooltip : "Cappy: click for a tip");
        // It breathes, blinks (sometimes twice), and jumps when it begins to speak, or changes its clothes
        const float breath = 0.012f * static_cast<float>(std::sin(time * (asleep ? 1.0 : 1.8)));
        double changed = 0;
        const Assistant::CAPPY quiet = Assistant::quiet_cappy(time, changed);
        const double spoken = !tip.text.empty() ? time - assistant_.tip_time() : asleep || changed == 0 ? 1 : time - changed;
        const float jump = spoken < 0.45 ? 0.9f * room * static_cast<float>(std::sin(IM_PI * spoken / 0.45)) : 0.0f;
        const float pixel = size.x / IMAGE_WIDTH;
        const float height = size.y * (0.985f + breath);
        const float top = corner.y + size.y - height - jump;
        const Assistant::CAPPY cappy = tip.text.empty() ? quiet : tip.cappy;
        auto draw = [&](const int& first, const int& width, const float& x) {  // columns of the image
            const float part[4] = {first + 0.5f, 0, first + width - 0.5f, IMAGE_HEIGHT};
            const float place[2] = {x, top}, drawn[2] = {width * pixel, height};
            _draw_embedded(assistant_image_, mujoco_stage_assistant, CappyImage::ALL, IMAGE_HEIGHT, part, place, drawn);
        };
        // The wide ones do not fit in this window, which only takes the clicks on its body
        constexpr int WIDE_START = (POSES + 1) * IMAGE_WIDTH;
        ImGui::PushClipRect(ImVec2(view_rect[0], view_rect[1]), ImVec2(view_rect[2], view_rect[3]), false);
        if (asleep)
            draw(WIDE_START + WIDE, WIDE, corner.x);
        else if (celebrating)
        {
            draw(WIDE_START, WIDE, corner.x - WIDE_LEFT * pixel);
            if (cappy_blinks(time))
                draw(POSES * IMAGE_WIDTH, IMAGE_WIDTH, corner.x);
        }
        else
        {
            const float place[2] = {corner.x, top}, drawn[2] = {size.x, height};
            _draw_cappy(cappy, place, drawn);
        }
        ImGui::PopClipRect();
    }
    ImGui::End();
    ImGui::PopStyleVar(2);
    if (tip.text.empty())
        return;

    // What it says is beside the drawing
    const float side = corner.x + size.x + (celebrating || asleep ? (WIDE - IMAGE_WIDTH - WIDE_LEFT) * size.x / IMAGE_WIDTH : 0);
    const ImU32 paper = IM_COL32(255, 244, 214, 255);
    const float font = ImGui::GetFontSize();
    if (shrunk)
    {
        // A cloud beside its head, which grows when it appears
        const ImVec2 cloud = ImVec2(46, 34) * content_scale_;
        const ImVec2 place(side - 16 * content_scale_, corner.y - 4 * content_scale_);
        ImGui::SetNextWindowPos(place);
        ImGui::SetNextWindowSize(cloud);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        if (ImGui::Begin("##assistant_cloud", nullptr, flags | ImGuiWindowFlags_NoBackground))
        {
            if (ImGui::InvisibleButton("##cloud", cloud))
                assistant_.click();
            const bool hovered = ImGui::IsItemHovered();
            if (hovered)
                ImGui::SetTooltip("%s", cloud_tooltip);
            const float grown = std::min(1.0f, static_cast<float>((time - assistant_.shrunk_time()) / 0.2));
            const ImVec2 center = place + ImVec2(26, 15) * content_scale_;
            const ImU32 fill = hovered ? IM_COL32_WHITE : paper;
            ImDrawList* draw = ImGui::GetWindowDrawList();
            // x, y and radius of its circles. The last two go to its head
            constexpr float CIRCLES[][3] = {{0, 0, 11}, {-10, 2, 8}, {10, 2, 8}, {-5, -5, 8}, {6, -5, 8}, {-16, 12, 3.2f}, {-21, 16, 2}};
            for (const auto& circle : CIRCLES)
                draw->AddCircleFilled(center + ImVec2(circle[0], circle[1]) * (grown * content_scale_), circle[2] * grown * content_scale_, fill);
            if (grown == 1)
            {
                const char* text = tip.is_warning ? "!" : "1";
                draw->AddText(center - ImGui::CalcTextSize(text) * 0.5f - ImVec2(0, content_scale_), IM_COL32(150, 30, 36, 255), text);
            }
        }
        ImGui::End();
        ImGui::PopStyleVar(2);
        return;
    }

    // The balloon, whose tail points to its mouth
    const float tail = 10 * content_scale_;
    const ImVec2 mouth(side, corner.y + 0.36f * size.y);
    const float close = 1.4f * font;
    const float width = std::min(21 * font, view_rect[2] - margin - mouth.x - tail - 2 * margin - close);
    ImGui::SetNextWindowPos(ImVec2(mouth.x + tail, mouth.y + 2.2f * tail), ImGuiCond_Always, ImVec2(0, 1));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(margin, 0.8f * margin));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8 * content_scale_);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, paper);
    ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32(50, 34, 24, 255));
    ImGui::PushStyleColor(ImGuiCol_TextLink, IM_COL32(150, 30, 36, 255));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, IM_COL32(120, 80, 50, 60));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, IM_COL32(120, 80, 50, 100));
    if (ImGui::Begin("##assistant_tip", nullptr, flags | ImGuiWindowFlags_AlwaysAutoResize))
    {
        assistant_read_ = ImGui::IsWindowHovered();
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->PushClipRectFullScreen();
        draw->AddTriangleFilled(ImVec2(mouth.x + 0.2f * tail, mouth.y), ImVec2(mouth.x + tail + 1, mouth.y - 0.6f * tail),
                                ImVec2(mouth.x + tail + 1, mouth.y + 0.6f * tail), paper);
        draw->PopClipRect();
        const ImVec2 start = ImGui::GetCursorScreenPos();
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
        ImGui::TextUnformatted(tip.text.c_str());
        ImGui::PopTextWrapPos();
        const float text_width = ImGui::GetItemRectSize().x;
        if (!tip.link.empty())
        {
            web_link(tip.link_text.c_str(), tip.link.c_str());
            ImGui::SetItemTooltip("%s", tip.link.c_str());
        }
        if (ImGui::TextLink("Another tip"))
            assistant_.next();
        ImGui::SameLine(0, 1.2f * font);
        if (ImGui::TextLink("Hide Cappy"))
            _call([](Simulator& sim) { sim.set_panel_visible(Simulator::PANEL::ASSISTANT, false); });
        ImGui::SetItemTooltip("View > Cappy, the assistant shows it again");
        const float right = std::max(text_width, ImGui::GetItemRectMax().x - start.x);
        ImGui::SetCursorScreenPos(ImVec2(start.x + right + close - font, start.y));
        if (ImGui::InvisibleButton("##close", ImVec2(font, font)))
            assistant_.close();
        const ImVec2 low = ImGui::GetItemRectMin(), high = ImGui::GetItemRectMax();
        if (ImGui::IsItemHovered())
            draw->AddRectFilled(low, high, ImGui::GetColorU32(ImGuiCol_ButtonHovered), 3 * content_scale_);
        const ImVec2 inside(0.3f * font, 0.3f * font);
        const ImU32 ink = ImGui::GetColorU32(ImGuiCol_Text);
        draw->AddLine(low + inside, high - inside, ink, 1.5f * content_scale_);
        draw->AddLine(ImVec2(low.x + inside.x, high.y - inside.y), ImVec2(high.x - inside.x, low.y + inside.y), ink, 1.5f * content_scale_);
    }
    ImGui::End();
    ImGui::PopStyleColor(5);
    ImGui::PopStyleVar(3);
}

/**
 * @brief _about_window shows the version, the license and the libraries (Help menu). A click on an
 *        address opens it in the browser.
 */
void MujocoGui::_about_window()
{
    if (!show_about_)
        return;
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::Begin("About mujoco_stage", &show_about_,
                     ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoCollapse
                     | ImGuiWindowFlags_NoSavedSettings))
    {
        auto link = [](const char* address) { web_link(address, address); };
        _draw_logo(96 * content_scale_);
        ImGui::SameLine(0, 14 * content_scale_);
        ImGui::BeginGroup();
        ImGui::TextColored(color(ACCENT), "mujoco_stage %s", MUJOCO_STAGE_VERSION);
        ImGui::TextUnformatted("A C++ toolkit for MuJoCo to build scenes, and simulate and visualize robots.");
        link("https://github.com/juanjqo/mujoco_stage");
        ImGui::Spacing();
        ImGui::TextUnformatted("Copyright (C) 2025-2026 Juan Jose Quiroz Omana\n"
                               "License: LGPL-3.0-or-later. It comes with ABSOLUTELY NO WARRANTY.");
        ImGui::TextUnformatted("The capybaras were designed by Camila Andrea Quiroz Omana, and are licensed under");
        ImGui::SameLine();
        web_link("CC BY 4.0", "https://creativecommons.org/licenses/by/4.0/");
        ImGui::EndGroup();

        ImGui::SeparatorText("Libraries");
        if (ImGui::BeginTable("##libraries", 2, ImGuiTableFlags_SizingFixedFit))
        {
            auto library = [&link](const char* name, const char* address) {
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(name);
                ImGui::TableNextColumn();
                link(address);
            };
            library((std::string("MuJoCo ") + mj_versionString()).c_str(), "https://mujoco.org");
            library("DQ Robotics", "https://dqrobotics.github.io");
            library("sas_cpp", "https://github.com/MarinhoLab/sas_cpp");
            library("Dear ImGui " IMGUI_VERSION, "https://github.com/ocornut/imgui");
            library("ImGuizmo", "https://github.com/CedricGuillemet/ImGuizmo");
            library("ImOGuizmo", "https://github.com/fknfilewalker/imoguizmo");
            library("ImPlot " IMPLOT_VERSION, "https://github.com/epezent/implot");
            ImGui::EndTable();
        }
    }
    ImGui::End();
}


namespace
{
// What the help window explains of a submenu of the Add menu
struct HelpTopic
{
    struct Item
    {
        AddIcon icon;
        const char *label, *text;
    };
    const char* title;  // as in the menu
    mjtObj type;        // the color of its icons
    const char* what;
    std::vector<std::string> steps;
    std::vector<Item> items;
    const char* disabled;  // when its items are disabled, or nullptr if they never are
    const char* more;      // or nullptr
};

const HelpTopic& help_topic(const Simulator::HELP& topic)
{
    using HELP = Simulator::HELP;
    static const std::map<HELP, HelpTopic> topics = {
        {HELP::OBJECT,
         {"Object (with physics)", mjOBJ_GEOM,
          "A new body in the world, separate from the others. It has mass, so it falls, and it collides with what it touches.",
          {"Choose a shape. Nothing has to be selected: it is added where the 3D view looks.",
           "Move it with the gizmo (W), and turn it (R).",
           "In the Properties panel, change its name, size, color, mass and friction. Its Type can be free, fixed (it does not move) or "
           "kinematic (it pushes the others, but nothing moves it)."},
          {{AddIcon::BOX, "Box", "A block, e.g., a crate or the top of a table."},
           {AddIcon::SPHERE, "Sphere", "A ball. It rolls in any direction."},
           {AddIcon::CYLINDER, "Cylinder", "With two flat ends, e.g., a can or a wheel."},
           {AddIcon::CAPSULE, "Capsule", "A cylinder with round ends, e.g., the link of an arm."}},
          nullptr,
          "To add another shape to a body that is already there, see Geometry of a body."}},
        {HELP::JOINT,
         {"Joint", mjOBJ_JOINT,
          "It lets a body move with respect to the one that carries it, as an elbow does between the arm and the forearm. Without a joint, a body that is "
          "on another one is fixed to it.",
          {"In the Scene panel, drop the body that will move on the one that carries it. Without this step, it is joined to the world, e.g., as a pendulum or a door.",
           "Select the body that will move, and choose a joint.",
           "Its axis is at first the z axis of the body. Move it with the gizmo (W), turn it (R), or change it in the Properties panel, which also has its limits."},
          {{AddIcon::HINGE, "Hinge", "It turns about an axis, e.g., a door, a wheel or an elbow."},
           {AddIcon::SLIDE, "Slide", "It moves along an axis, e.g., a drawer or a lift."},
           {AddIcon::BALL, "Ball", "It turns in any direction about a point, e.g., a shoulder. The actuators of the Add menu cannot move it."}},
          "No body is selected, or the selected one is kinematic, or it is free and has several shapes: those are not joined to anything.",
          "A joint swings freely until it has an actuator: see Actuator."}},
        {HELP::ACTUATOR,
         {"Actuator", mjOBJ_ACTUATOR,
          "The motor of a joint. It moves the joint with the commands that it receives, e.g., from your program.",
          {"Select a hinge or a slide joint, or the body that it moves.",
           "Choose an actuator. Position is the simplest one to start with.",
           "Its name and its gains are in the properties of the joint."},
          {{AddIcon::MOTOR, "Motor", "Its command is a torque (hinge) or a force (slide), for your own controller. Without a command, it does not hold the joint."},
           {AddIcon::POSITION, "Position", "Its command is where the joint has to go. It takes the joint there and holds it, as a servomotor."},
           {AddIcon::VELOCITY, "Velocity", "Its command is how fast the joint has to move, e.g., for a wheel."}},
          "No joint is selected, and the selected body has no hinge nor slide joint.",
          "To add a joint first, see Joint."}},
        {HELP::GEOMETRY,
         {"Geometry of a body", mjOBJ_GEOM,
          "Another shape for a body that is already there. A body can have several, and they move together as a single piece: a hammer is a cylinder "
          "and a box.",
          {"Select the body, in the 3D view or in the Scene panel.",
           "Choose a shape. It is added at the end of the body along its z axis, with the same density.",
           "It is then selected: move it on the body with the gizmo (W), turn it (R), and change its size in the Properties panel. Del removes it."},
          {{AddIcon::BOX, "Box", "A block."},
           {AddIcon::SPHERE, "Sphere", "A ball."},
           {AddIcon::CYLINDER, "Cylinder", "With two flat ends."},
           {AddIcon::CAPSULE, "Capsule", "A cylinder with round ends."},
           {AddIcon::ELLIPSOID, "Ellipsoid", "A ball with a different radius along each axis, e.g., an egg."}},
          "No body is selected: a geometry is always part of one.",
          "To add something that moves on its own, see Object (with physics). To add only a mark, without mass nor collisions, see Site."}},
        {HELP::CONNECTION,
         {"Connection", mjOBJ_JOINT,
          "It keeps a point of a body at a point of another one, as a pin through both. It closes a chain of links, e.g., a four-bar linkage: "
          "the joints alone cannot, since each body is carried by only one other.",
          {"Place the two links with their ends together.",
           "Select one of them.",
           "Choose the other one in the menu. Press play to see it move."},
          {{AddIcon::CONNECTION, "The names of the menu", "The bodies that move with respect to the selected one. They are joined where they are the closest now, and can "
                                                          "still turn about that point."},
           {AddIcon::SITE, "Its two sites", "One on each body, at the point that they share. Their properties say how far they are from each other, and delete the connection."}},
          "No body is selected, so the menu is empty.",
          nullptr}},
        {HELP::SITE,
         {"Site (no physics)", mjOBJ_SITE,
          "A mark on a body, or in the world. It has no mass and no collisions, so the simulation is the same with it. It is used, e.g., for the tip "
          "of a tool: a program reads its pose with get_site_pose().",
          {"Select the body that carries it. Without one, it is added to the world, where the 3D view looks.",
           "Choose how it looks. On a body, it is added at its origin.",
           "Place it with the gizmo (W, R) or in the Properties panel."},
          {{AddIcon::SPHERE, "Sphere", "For a point."},
           {AddIcon::CAPSULE, "Capsule", "For a region around a segment, e.g., a link."},
           {AddIcon::CYLINDER, "Cylinder", "For a line or an axis."},
           {AddIcon::ELLIPSOID, "Ellipsoid", "For a region with a different radius along each axis."},
           {AddIcon::BOX, "Box", "For a region with flat sides."},
           {AddIcon::PLANE, "Plane", "A thin box, for a limit such as a wall."}},
          nullptr,
          "To add a shape that collides, see Geometry of a body."}},
        {HELP::SENSOR,
         {"Sensor", mjOBJ_SENSOR,
          "It measures something of a body while the simulation runs. A program reads it by its name, and the Sensors panel shows its values.",
          {"Select the body that carries it. Without one, it is added to the world.",
           "Choose a sensor, and place it with the gizmo (W, R).",
           "Right-click it in the Scene panel to plot what it measures."},
          {{AddIcon::IMU, "IMU", "The orientation, the angular velocity and the linear acceleration of the body."},
           {AddIcon::FORCE_TORQUE, "Force/torque", "The force and the torque that the parent of the body exerts on it, e.g., at the wrist of a robot."},
           {AddIcon::TOUCH, "Touch", "The normal force of the contacts of the body inside a box. Put the box over the part that touches."},
           {AddIcon::RANGEFINDER, "Rangefinder", "The distance to the first object along its z axis, as a laser."},
           {AddIcon::CAMERA, "Camera", "The images that are seen from the body."}},
          "Only Force/torque, when no body is selected: the world has no parent.",
          nullptr}},
        {HELP::LIGHT,
         {"Light", mjOBJ_LIGHT,
          "It lights the scene. It does not change the simulation, only how it is seen.",
          {"Select the body that carries it, e.g., the head of a robot. Without one, it is added to the world.",
           "Choose a light. In the world, it shines down on what the 3D view looks at. On a body, along its x axis.",
           "In the Properties panel, change its direction, its color and its shadows, or turn it off."},
          {{AddIcon::SPOT, "Spot", "A cone of light from a point, as a lamp."},
           {AddIcon::SUN, "Sun", "It comes from far away, in the same direction everywhere."}},
          nullptr,
          "MuJoCo draws at most 8 lights, with the one of the 3D view (the headlight)."}},
        {HELP::TEXT,
         {"Text (only drawn)", mjOBJ_UNKNOWN,
          "It explains the scene, as in a video. It is only drawn on the screen: it does not change the simulation.",
          {"For a callout, select the object first.",
           "Choose one in the menu, and write its text in the Properties panel.",
           "Drag the text with the mouse to its place. A click on it selects it again."},
          {{AddIcon::CALLOUT, "Callout", "A text with a line to the selected body or site, which has a frame around it. They follow it while it moves."},
           {AddIcon::TEXT, "Text on the screen", "A text that stays in its place, e.g., a title."}},
          "Only Callout, when no body or site is selected, or if it has no name.",
          "They are saved with the scene. A program adds them with add_callout() and add_screen_text()."}}};
    return topics.at(topic);
}
}  // namespace

void MujocoGui::show_help(const Simulator::HELP& topic)
{
    help_ = topic;
    help_in_front_ = topic != Simulator::HELP::NONE;
}

/**
 * @brief _help_window explains a submenu of the Add menu: what it adds, each of its items, and whether they can be used now.
 */
void MujocoGui::_help_window(const mjModel* m)
{
    using HELP = Simulator::HELP;
    if (help_ == HELP::NONE)
        return;
    const HelpTopic& topic = help_topic(help_);
    const float em = ImGui::GetFontSize();
    const ImGuiStyle& style = ImGui::GetStyle();
    const ImVec2 space = ImGui::GetMainViewport()->WorkSize;
    const float width = std::min(36 * em, 0.9f * space.x - 2 * style.WindowPadding.x - style.ScrollbarSize);
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSizeConstraints(ImVec2(0, 0), ImVec2(FLT_MAX, 0.9f * space.y));  // in a small window, it scrolls
    if (help_in_front_)
        ImGui::SetNextWindowFocus();
    help_in_front_ = false;
    bool open = true;
    if (ImGui::Begin(("Help: " + std::string(topic.title) + "###help").c_str(), &open,
                     ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoCollapse
                     | ImGuiWindowFlags_NoSavedSettings))
    {
        const float start = ImGui::GetCursorPosX();
        ImGui::PushTextWrapPos(start + width);

        // With what is selected now
        const int body = _body_to_add(m);
        const std::string place = body > 0 ? body_label(m, body) : "the world";
        std::string problem, ready;
        switch (help_)
        {
        case HELP::JOINT:
            problem = joint_problem(m, body, _is_fixed_by_joint(m, body));
            ready = ", to move " + place + (_is_fixed_by_joint(m, body) ? FIXED_BY_JOINT : "");
            break;
        case HELP::ACTUATOR:
            problem = actuator_problem(m, _joint_to_add(m));
            ready = problem.empty() ? ", to move " + object_label(m, mjOBJ_JOINT, _joint_to_add(m), "joint") : "";
            break;
        case HELP::GEOMETRY:
            problem = geometry_problem(m, body);
            ready = " to " + place;
            break;
        case HELP::CONNECTION:
            problem = connection_problem(m, body);
            ready = ", to join " + place + " to another body";
            break;
        case HELP::OBJECT:
            ready = " to the world";
            break;
        case HELP::TEXT:
            ready = body > 0 ? ". A callout points at " + place : ", but not a callout: no object is selected";
            break;
        default:
            ready = " to " + place;
        }

        // Cappy explains it: with its notebook, or with a sign if there is a problem
        const ImVec2 cappy = ImVec2(72, 120) * content_scale_;
        const ImVec2 cappy_corner = ImGui::GetCursorScreenPos();
        const float cappy_place[2] = {cappy_corner.x, cappy_corner.y}, cappy_size[2] = {cappy.x, cappy.y};
        _draw_cappy(problem.empty() ? Simulator::CAPPY::NOTES : Simulator::CAPPY::WARNING, cappy_place, cappy_size);
        ImGui::Dummy(cappy);
        ImGui::SameLine(0, em);
        ImGui::BeginGroup();
        ImGui::TextUnformatted(topic.what);
        ImGui::SeparatorText("Now");
        if (problem.empty())
            ImGui::TextColored(color(ACCENT), "It can be added now%s.", ready.c_str());
        else
        {
            ImGui::PushStyleColor(ImGuiCol_Text, color(SELECTION));
            ImGui::TextUnformatted(("It is disabled. " + problem + ".").c_str());
            ImGui::PopStyleColor();
        }
        ImGui::EndGroup();

        ImGui::SeparatorText("How to add it");
        for (std::size_t i = 0; i < topic.steps.size(); i++)
        {
            ImGui::Text("%zu.", i + 1);
            ImGui::SameLine(start + 1.5f * em);
            ImGui::TextUnformatted(topic.steps[i].c_str());
        }

        ImGui::SeparatorText("What is in the menu");
        float label_width = 0;
        for (const HelpTopic::Item& item : topic.items)
            label_width = std::max(label_width, ImGui::CalcTextSize(item.label).x);
        for (const HelpTopic::Item& item : topic.items)
        {
            draw_add_icon(ImGui::GetWindowDrawList(), item.icon, item.icon == AddIcon::SITE     ? mjOBJ_SITE
                                                                 : item.icon == AddIcon::CAMERA ? mjOBJ_CAMERA
                                                                                                : topic.type, ImGui::GetCursorScreenPos(), em);
            ImGui::SetCursorPosX(start + 1.5f * em);
            ImGui::TextColored(color(ACCENT), "%s", item.label);
            ImGui::SameLine(start + 2.5f * em + label_width);
            ImGui::TextUnformatted(item.text);
        }

        if (topic.disabled)
        {
            ImGui::SeparatorText("When it is disabled");
            ImGui::TextUnformatted(topic.disabled);
        }
        if (topic.more)
        {
            ImGui::Spacing();
            ImGui::TextDisabled("%s", topic.more);
        }
        ImGui::PopTextWrapPos();
        ImGui::Dummy(ImVec2(width, 0));
    }
    ImGui::End();
    if (!open)
        help_ = HELP::NONE;
}


//--------------------------------------------------------------------------------------------------
// Camera windows
//--------------------------------------------------------------------------------------------------

namespace
{
/**
 * @brief camera_resolution gives the size of the images of a camera, also before the first one.
 */
void camera_resolution(const mjModel* m, const std::string& name, int& width, int& height)
{
    CameraRenderer::resolution(m, mj_name2id(m, mjOBJ_CAMERA, name.c_str()), width, height);
}

/**
 * @brief camera_controls_height returns the height of the controls of a camera window.
 */
float camera_controls_height()
{
    return ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().ItemSpacing.y;
}

/**
 * @brief camera_window_bars returns the height of a camera window without the image: the title and the controls, if they are below it.
 */
float camera_window_bars(const bool& controls)
{
    return ImGui::GetFrameHeight() + (controls ? camera_controls_height() : 0);
}
}  // namespace

void MujocoGui::show_camera_window(const std::string& camera, const bool& show)
{
    camera_windows_[camera].open = show;
}

void MujocoGui::show_camera_depth(const std::string& camera, const bool& depth, const bool& controls)
{
    camera_windows_[camera].depth = depth;
    camera_windows_[camera].controls = controls;
}

void MujocoGui::set_camera_window_resolution(const std::string& camera, const int& width, const int& height)
{
    if (width > 0 && height > 0)
        camera_sizes_[camera] = {width, height};
    else
        camera_sizes_.erase(camera);
}

/**
 * @brief _camera_window_size gives the size of the images of a camera window, also before the first one. The program chooses that of
 *        the cameras that it uses.
 */
void MujocoGui::_camera_window_size(const Frame& frame, const std::string& name, int& width, int& height) const
{
    camera_resolution(frame.m, name, width, height);
    const auto size = camera_sizes_.find(name);
    if (size == camera_sizes_.end() || (frame.cameras && frame.cameras->is_started(name)))
        return;
    width = size->second[0];
    height = size->second[1];
}

void MujocoGui::close_camera_windows()
{
    for (auto& [name, window] : camera_windows_)
        window.open = false;
    for (ViewCell& cell : view_cells_)
        _show_camera(cell, "");
    camera_sizes_.clear();
    // The renderer of the next model has no cameras: a window with the same name must ask for its images again
    std::lock_guard<std::mutex> lock(camera_requests_mutex_);
    camera_requests_.clear();
    camera_requests_changed_ = false;
}

void MujocoGui::request_camera_windows()
{
    std::lock_guard<std::mutex> lock(camera_requests_mutex_);
    camera_requests_changed_ = true;
}

bool MujocoGui::take_camera_windows(std::map<std::string, CameraRenderer::Window>& windows)
{
    std::lock_guard<std::mutex> lock(camera_requests_mutex_);
    if (!camera_requests_changed_)
        return false;
    camera_requests_changed_ = false;
    windows = camera_requests_;
    return true;
}

/**
 * @brief _update_camera_texture copies the latest image of a camera, if it is new, to the texture of its window.
 *        The depth is shown in gray, from the nearest point (white) to the farthest one (black).
 */
void MujocoGui::_update_camera_texture(CameraWindow& window, const CameraRenderer& cameras, const std::string& name)
{
    Simulator::CameraImage image;
    // The same image again if the window changes between colors and depth (e.g., of a slow camera)
    const std::uint64_t shown = window.texture_has_depth == window.depth ? window.count : 0;
    if (!cameras.get_window_image(name, shown, image) || (window.depth && image.depth.empty()))
        return;
    window.count = image.count;
    window.texture_has_depth = window.depth;
    if (window.depth)
    {
        // The range of the grays, without the farthest 2 % of the points
        std::vector<float> samples;
        for (std::size_t i = 0; i < image.depth.size(); i += 7)
            samples.push_back(image.depth[i]);
        const auto last = samples.begin() + static_cast<std::ptrdiff_t>(0.98 * (samples.size() - 1));
        std::nth_element(samples.begin(), last, samples.end());
        const float far_value = *last;
        const float near_value = *std::min_element(samples.begin(), last + 1);
        // It changes slowly, so that the image does not flicker
        const float rate = window.distances.empty() ? 1.0f : 0.1f;
        window.nearest += rate * (near_value - window.nearest);
        window.farthest += rate * (far_value - window.farthest);
        // In proportion to the inverse of the distance: otherwise, with the floor up to the horizon, everything
        // near would be white
        const float black = 1.0f / std::max(1e-6f, window.farthest);
        const float range = std::max(1e-6f, 1.0f / std::max(1e-6f, window.nearest) - black);
        for (std::size_t i = 0; i < image.depth.size(); i++)
        {
            const float gray = std::clamp((1.0f / std::max(1e-6f, image.depth[i]) - black) / range, 0.0f, 1.0f);
            std::fill_n(image.rgb.begin() + 3 * i, 3, static_cast<std::uint8_t>(255 * gray));
        }
        window.distances = std::move(image.depth);
    }
    else
        window.distances.clear();

    GLint previous_texture, previous_alignment;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &previous_alignment);
    if (!window.texture)
        glGenTextures(1, &window.texture);
    glBindTexture(GL_TEXTURE_2D, window.texture);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    if (window.width != image.width || window.height != image.height)
    {
        window.width = image.width;
        window.height = image.height;
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, image.width, image.height, 0, GL_RGB, GL_UNSIGNED_BYTE,
                     image.rgb.data());
    }
    else
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, image.width, image.height, GL_RGB, GL_UNSIGNED_BYTE, image.rgb.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, previous_alignment);
    glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(previous_texture));
}

/**
 * @brief _camera_windows draws the windows of the cameras. They start in the bottom-right corner of the 3D view,
 *        one beside the other (and in other rows, if they do not fit), and stay there until the user moves,
 *        resizes or docks them.
 */
void MujocoGui::_camera_windows(const Frame& frame, const float view_rect[4])
{
    const float margin = 12 * content_scale_;
    float corner[2] = {view_rect[2] - margin, view_rect[3] - margin};
    const float default_width = std::clamp(0.4f * (view_rect[2] - view_rect[0]), 160 * content_scale_,
                                           320 * content_scale_);
    float top = corner[1];  // of the highest window
    std::map<std::string, CameraRenderer::Window> open;
    auto ask = [&](const std::string& name, const CameraWindow& window) {
        CameraRenderer::Window& images = open[name];
        images.with_depth = images.with_depth || window.depth;
        if (const auto size = camera_sizes_.find(name); size != camera_sizes_.end())
        {
            images.width = size->second[0];
            images.height = size->second[1];
        }
    };
    for (const ViewCell& cell : view_cells_)
        if (mj_name2id(frame.m, mjOBJ_CAMERA, cell.camera.c_str()) >= 0)
            ask(cell.camera, cell.view);
    for (auto it = camera_windows_.begin(); it != camera_windows_.end();)
    {
        const std::string& name = it->first;
        CameraWindow& window = it->second;
        if (mj_name2id(frame.m, mjOBJ_CAMERA, name.c_str()) < 0)
            window.open = false;  // removed from the scene
        if (window.open)
        {
            if (camera_windows_moved_)
                window.placed_by_user = false;
            // The window keeps the proportions of the image, under the title and over the row of buttons. A
            // window that the user moved leaves its place free: the others do not move.
            int width, height;
            _camera_window_size(frame, name, width, height);
            const float default_size[2] = {default_width, default_width * height / width + camera_window_bars(window.controls)};
            if (corner[0] - default_width < view_rect[0] && top < corner[1])
            {
                // No room beside the last one: another row, over it
                corner[0] = view_rect[2] - margin;
                corner[1] = top - margin;
            }
            _camera_window(frame, name, window, corner, default_size);
            top = std::min(top, corner[1] - default_size[1]);
            corner[0] -= default_size[0] + margin;
        }
        if (window.open)
        {
            ask(name, window);
            ++it;
            continue;
        }
        if (window.texture)
            glDeleteTextures(1, &window.texture);
        it = camera_windows_.erase(it);
    }
    camera_windows_moved_ = false;

    std::lock_guard<std::mutex> lock(camera_requests_mutex_);
    if (open != camera_requests_)
    {
        camera_requests_ = std::move(open);
        camera_requests_changed_ = true;
    }
}

void MujocoGui::_camera_window(const Frame& frame, const std::string& name, CameraWindow& window,
                               const float corner[2], const float default_size[2])
{
    if (frame.cameras)
        _update_camera_texture(window, *frame.cameras, name);

    int width, height;
    _camera_window_size(frame, name, width, height);
    struct Shape { float aspect_ratio, bars, max_width; } shape{static_cast<float>(width) / height,
                                                                camera_window_bars(window.controls), 0};
    const ImVec2 space = ImGui::GetMainViewport()->WorkSize;  // the whole image is always visible
    const float min_width = 160 * content_scale_;
    shape.max_width = std::max(min_width, std::min(space.x, (space.y - shape.bars) * shape.aspect_ratio));
    ImGui::SetNextWindowSizeConstraints(
        ImVec2(min_width, 0), ImVec2(FLT_MAX, FLT_MAX),
        [](ImGuiSizeCallbackData* data) {
            const Shape& s = *static_cast<const Shape*>(data->UserData);
            const ImVec2 change(std::abs(data->DesiredSize.x - data->CurrentSize.x),
                                std::abs(data->DesiredSize.y - data->CurrentSize.y));
            if (change.y > change.x)  // dragged by the top or the bottom
                data->DesiredSize.x = (data->DesiredSize.y - s.bars) * s.aspect_ratio;
            data->DesiredSize.x = std::min(data->DesiredSize.x, s.max_width);
            data->DesiredSize.y = data->DesiredSize.x / s.aspect_ratio + s.bars;
        }, &shape);
    if (!window.placed_by_user)
    {
        ImGui::SetNextWindowDockID(0, ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(default_size[0], default_size[1]));
        ImGui::SetNextWindowPos(ImVec2(corner[0], corner[1]), ImGuiCond_Always, ImVec2(1, 1));
    }

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    const bool visible = ImGui::Begin((name + "###camera " + name).c_str(), &window.open,
                                      ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar
                                      | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoSavedSettings
                                      | ImGuiWindowFlags_NoFocusOnAppearing);
    ImGui::PopStyleVar();
    // The user docks, moves or resizes it (by a corner or a border)
    const ImGuiContext& g = *ImGui::GetCurrentContext();
    ImGuiWindow* imgui_window = ImGui::GetCurrentWindow();
    if (ImGui::IsWindowDocked() || (g.MovingWindow && g.MovingWindow->RootWindow == imgui_window->RootWindow))
        window.placed_by_user = true;
    for (int i = 0; i < 4; i++)
        if (g.ActiveId && (g.ActiveId == ImGui::GetWindowResizeCornerID(imgui_window, i)
                           || g.ActiveId == ImGui::GetWindowResizeBorderID(imgui_window, static_cast<ImGuiDir>(i))))
            window.placed_by_user = true;
    if (visible)
        _camera_image(frame, name, window);
    ImGui::End();
}

/**
 * @brief _camera_image draws what a camera sees in the rest of the current ImGui window, as large as it fits, and its controls below it.
 * @param header Draws something over the image, which is hidden with the controls. It returns true while its list is open.
 */
void MujocoGui::_camera_image(const Frame& frame, const std::string& name, CameraWindow& window, const std::function<bool()>& header)
{
    int width, height;
    _camera_window_size(frame, name, width, height);
    const float aspect_ratio = static_cast<float>(width) / height;
    const ImGuiContext& g = *ImGui::GetCurrentContext();
    const ImVec2 start = ImGui::GetCursorScreenPos();
    const ImVec2 space = ImGui::GetContentRegionAvail();
    const float bar = camera_controls_height();
    const float row = window.controls ? bar : 0, top = window.controls && header ? bar : 0;
    // Also while one of them is pressed, when ImGui::IsWindowHovered() is false
    const bool show_controls = window.controls || window.controls_in_use || ImGui::IsWindowHovered()
                               || (g.ActiveId && g.ActiveIdWindow == ImGui::GetCurrentWindow());
    const ImVec2 bar_corner(start.x, start.y + space.y - bar);
    // The largest image that fits, centered (a docked window can have any proportions)
    const float image_width = std::max(1.0f, std::min(space.x, (space.y - row - top) * aspect_ratio));
    const ImVec2 size(image_width, image_width / aspect_ratio);
    const ImVec2 position(start.x + 0.5f * (space.x - size.x),
                          start.y + top + std::max(0.0f, 0.5f * (space.y - row - top - size.y)));
    ImGui::SetCursorScreenPos(position);
    if (window.texture)
    {
        ImGui::Image(static_cast<ImTextureID>(window.texture), size);
        if (!window.distances.empty() && ImGui::IsItemHovered() && !(show_controls && (ImGui::GetMousePos().y > bar_corner.y
                                                                                         || (header && ImGui::GetMousePos().y < start.y + bar))))
        {
            const ImVec2 mouse = ImGui::GetMousePos();
            const int column = std::clamp(static_cast<int>((mouse.x - position.x) / size.x * window.width), 0,
                                          window.width - 1);
            const int line = std::clamp(static_cast<int>((mouse.y - position.y) / size.y * window.height), 0,
                                        window.height - 1);
            ImGui::SetTooltip("%.3f m", window.distances[window.width * line + column]);
        }
    }
    else
    {
        ImGui::GetWindowDrawList()->AddRectFilled(position, position + size, IM_COL32(0, 0, 0, 255));
        ImGui::Dummy(size);
    }

    window.controls_in_use = false;
    if (show_controls)
    {
        for (const ImVec2& corner : {bar_corner, start})
            if (!window.controls && (header || corner.y == bar_corner.y))
                ImGui::GetWindowDrawList()->AddRectFilled(corner, corner + ImVec2(space.x, bar), ImGui::GetColorU32(color(BACKGROUND, 0.8f)));
        if (header)
        {
            ImGui::SetCursorScreenPos(start + ImGui::GetStyle().ItemSpacing);
            window.controls_in_use = header();
        }
        ImGui::SetCursorScreenPos(bar_corner + ImGui::GetStyle().ItemSpacing);
        _camera_controls(frame, name, window);
    }
}

/**
 * @brief cameras_of returns how many cameras a layout shows, besides the 3D view.
 */
std::size_t MujocoGui::cameras_of(const Simulator::LAYOUT& layout)
{
    using LAYOUT = Simulator::LAYOUT;
    return layout == LAYOUT::SINGLE ? 0 : layout == LAYOUT::ONE_AND_TWO ? 2 : layout == LAYOUT::FOUR ? 3 : 1;
}

void MujocoGui::set_view_layout(const mjModel* m, const Simulator::LAYOUT& layout, const std::vector<std::string>& cameras)
{
    if (layout != layout_)
    {
        view_shares_[0] = layout == Simulator::LAYOUT::ONE_AND_TWO ? 0.6f : 0.5f;
        view_shares_[1] = 0.5f;
    }
    layout_ = layout;
    while (view_cells_.size() > cameras_of(layout))
    {
        _show_camera(view_cells_.back(), "");
        view_cells_.pop_back();
    }
    view_cells_.resize(cameras_of(layout));
    for (std::size_t i = 0; i < std::min(cameras.size(), view_cells_.size()); i++)
        if (!cameras[i].empty())
            _show_camera(view_cells_[i], cameras[i]);
    _fill_cells(m);
}

std::vector<std::string> MujocoGui::view_layout_cameras(const mjModel* m) const
{
    std::vector<std::string> names;
    for (const ViewCell& cell : view_cells_)
        names.push_back(mj_name2id(m, mjOBJ_CAMERA, cell.camera.c_str()) >= 0 ? cell.camera : "");
    return names;
}

/**
 * @brief _show_camera changes the camera of a view (an empty name: none), which forgets the image that it had.
 */
void MujocoGui::_show_camera(ViewCell& cell, const std::string& camera)
{
    if (camera == cell.camera)
        return;
    cell.camera = camera;
    cell.frames_without_camera = 0;
    cell.wanted = false;
    if (cell.view.texture)
        unused_textures_.push_back(cell.view.texture);
    CameraWindow view;
    view.depth = cell.view.depth;
    view.controls = cell.view.controls;
    cell.view = std::move(view);
}

/**
 * @brief _fill_cells gives the empty views the next cameras of the model that are not in another one.
 */
void MujocoGui::_fill_cells(const mjModel* m)
{
    constexpr int patience = 30;  // frames
    std::set<std::string> shown;
    std::vector<ViewCell*> empty;
    for (ViewCell& cell : view_cells_)
        if (!cell.camera.empty() && mj_name2id(m, mjOBJ_CAMERA, cell.camera.c_str()) >= 0)
        {
            cell.frames_without_camera = 0;
            shown.insert(cell.camera);
        }
        else if (cell.camera.empty() || ++cell.frames_without_camera > patience)
            empty.push_back(&cell);
    if (empty.empty())
        return;
    std::stable_partition(empty.begin(), empty.end(), [](const ViewCell* cell) { return cell->wanted; });
    auto next = empty.begin();
    for (int i = 0; i < m->ncam && next != empty.end(); i++)
        if (const char* name = mj_id2name(m, mjOBJ_CAMERA, i); name && !shown.count(name))
            _show_camera(**next++, name);
}

/**
 * @brief _view_cells draws the views of the cameras of set_view_layout(), and the lines between them, and leaves the first place for the
 *        3D view.
 * @param view_rect The place of all of them. It returns that of the 3D view.
 */
void MujocoGui::_view_cells(const Frame& frame, float view_rect[4])
{
    using LAYOUT = Simulator::LAYOUT;
    if (!unused_textures_.empty())
        glDeleteTextures(static_cast<GLsizei>(unused_textures_.size()), unused_textures_.data());
    unused_textures_.clear();
    _fill_cells(frame.m);
    if (layout_ == LAYOUT::SINGLE)
        return;

    const float all[4] = {view_rect[0], view_rect[1], view_rect[2], view_rect[3]};
    const float gap = std::max(4.0f, std::floor(5 * content_scale_));
    const bool divided[2] = {layout_ != LAYOUT::STACKED, layout_ != LAYOUT::SIDE_BY_SIDE};  // in columns, in rows
    float line[2] = {all[2], all[3]};  // the end of the first column and of the first row
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoDocking
                                   | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav
                                   | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoBringToFrontOnFocus;
    for (int axis = 0; axis < 2; axis++)
    {
        if (!divided[axis])
            continue;
        // Every view has some room, also in a small window
        const float space = std::max(2.0f, all[axis + 2] - all[axis] - gap);
        // Its bars and its controls fit
        const float least = std::min((axis == 0 ? 250 : 200) * content_scale_, 0.5f * space);
        auto place = [&]() { return std::floor(all[axis] + std::clamp(view_shares_[axis] * space, least, space - least)); };
        line[axis] = place();
        ImVec2 corner(all[0], all[1]), size(all[2] - all[0], all[3] - all[1]);
        corner[axis] = line[axis];
        size[axis] = gap;
        if (axis == 1 && layout_ == LAYOUT::ONE_AND_TWO)  // only between the two cameras
        {
            corner.x = line[0] + gap;
            size.x = std::max(1.0f, all[2] - corner.x);
        }
        ImGui::SetNextWindowPos(corner);
        ImGui::SetNextWindowSize(size);
        ImGui::PushStyleColor(ImGuiCol_WindowBg, color(BACKGROUND));
        if (ImGui::Begin(axis == 0 ? "##columns" : "##rows", nullptr, flags))
        {
            ImGui::InvisibleButton("##line", size);
            if (ImGui::IsItemHovered() || ImGui::IsItemActive())
            {
                ImGui::SetMouseCursor(axis == 0 ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS);
                ImGui::GetWindowDrawList()->AddRectFilled(corner, corner + size, ImGui::GetColorU32(ImGui::IsItemActive() ? ImGuiCol_SeparatorActive
                                                                                                                         : ImGuiCol_SeparatorHovered));
            }
            if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0))
                view_shares_[axis] = std::clamp(ImGui::GetIO().MousePos[axis] - 0.5f * gap - all[axis], least, space - least) / space;
            line[axis] = place();
        }
        ImGui::End();
        ImGui::PopStyleColor();
    }

    const float first[2] = {line[0], line[1]};                                                // where the first ones end
    const float second[2] = {std::min(line[0] + gap, all[2]), std::min(line[1] + gap, all[3])};  // where the others start
    std::vector<std::array<float, 4>> places;
    if (layout_ == LAYOUT::SIDE_BY_SIDE)
        places = {{second[0], all[1], all[2], all[3]}};
    else if (layout_ == LAYOUT::STACKED)
        places = {{all[0], second[1], all[2], all[3]}};
    else
    {
        places = {{second[0], all[1], all[2], first[1]}, {second[0], second[1], all[2], all[3]}};
        if (layout_ == LAYOUT::FOUR)
            places.insert(places.begin() + 1, {all[0], second[1], first[0], all[3]});
    }
    for (std::size_t i = 0; i < places.size(); i++)
    {
        ImGui::SetNextWindowPos(ImVec2(places[i][0], places[i][1]));
        ImGui::SetNextWindowSize(ImVec2(std::max(1.0f, places[i][2] - places[i][0]), std::max(1.0f, places[i][3] - places[i][1])));
        if (ImGui::Begin(("##view " + std::to_string(i)).c_str(), nullptr, flags))
        {
            // The lists and the tooltips have the usual margins
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8, 8) * content_scale_);
            _view_cell(frame, view_cells_[i]);
            ImGui::PopStyleVar();
        }
        ImGui::End();
    }
    ImGui::PopStyleVar(4);
    if (divided[0])
        view_rect[2] = first[0];
    if (divided[1] && layout_ != LAYOUT::ONE_AND_TWO)
        view_rect[3] = first[1];
}

/**
 * @brief _view_cell draws one of the views of the cameras, in the current ImGui window: what its camera sees and a list to choose another one,
 *        or a button to add a camera.
 */
void MujocoGui::_view_cell(const Frame& frame, ViewCell& cell)
{
    const mjModel* m = frame.m;
    const bool has_camera = mj_name2id(m, mjOBJ_CAMERA, cell.camera.c_str()) >= 0;
    std::string chosen = cell.camera;
    auto header = [&]() {
        const char* text = has_camera ? cell.camera.c_str() : "Choose a camera";
        ImGui::SetNextItemWidth(std::min(ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x,
                                         ImGui::CalcTextSize(text).x + ImGui::GetFrameHeight() + 4 * ImGui::GetStyle().FramePadding.x));
        ImGui::BeginDisabled(m->ncam == 0);
        const bool open = ImGui::BeginCombo("##camera", text, ImGuiComboFlags_HeightLarge);
        if (open)
        {
            for (int i = 0; i < m->ncam; i++)
                if (const char* name = mj_id2name(m, mjOBJ_CAMERA, i))
                    if (ImGui::Selectable(name, has_camera && cell.camera == name))
                        chosen = name;
            ImGui::EndCombo();
        }
        else
            ImGui::SetItemTooltip("The camera of this view");
        ImGui::EndDisabled();
        return open;
    };
    if (has_camera)
    {
        if (frame.cameras)
            _update_camera_texture(cell.view, *frame.cameras, cell.camera);
        _camera_image(frame, cell.camera, cell.view, header);
    }
    else
    {
        const ImVec2 start = ImGui::GetCursorScreenPos(), space = ImGui::GetContentRegionAvail();
        ImGui::SetCursorScreenPos(start + ImGui::GetStyle().ItemSpacing);
        header();
        const bool from_camera = frame.cam.type == mjCAMERA_FIXED;
        const char* label = "Add a camera with the 3D view";
        const float width = ImGui::CalcTextSize(label).x + 2 * ImGui::GetStyle().FramePadding.x;
        ImGui::SetCursorScreenPos(ImVec2(start.x + std::max(ImGui::GetStyle().ItemSpacing.x, 0.5f * (space.x - width)),
                                         start.y + std::max(camera_controls_height(), 0.5f * (space.y - ImGui::GetFrameHeight()))));
        ImGui::BeginDisabled(from_camera);
        if (ImGui::Button(label, ImVec2(std::min(width, space.x - 2 * ImGui::GetStyle().ItemSpacing.x), 0)))
        {
            for (ViewCell& other : view_cells_)
                other.wanted = &other == &cell;
            _add_camera_of_view(frame);
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", from_camera ? "You are looking from a camera of the scene: choose it in the list"
                                                : "A camera in the world that sees exactly what the 3D view shows now");
    }
    if (chosen != cell.camera)
        _show_camera(cell, chosen);
}

/**
 * @brief _camera_controls draws the controls of a camera window: what it shows, the renderer, the resolution, and whether they are hidden.
 */
void MujocoGui::_camera_controls(const Frame& frame, const std::string& name, CameraWindow& window)
{
    using RENDERER = Simulator::RENDERER;
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float end = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x - gap;
    const float eye = end - ICON_BUTTON_WIDTH * ImGui::GetFrameHeight();
    // The program gets the same images: they are not changed with a click
    const bool started = frame.cameras && frame.cameras->is_started(name);
    if (ImGui::RadioButton("RGB", !window.depth))
        window.depth = false;
    ImGui::SameLine();
    if (ImGui::RadioButton("Depth", window.depth))
        window.depth = true;

    const auto own = frame.camera_renderers.find(name);
    const bool realistic = own != frame.camera_renderers.end() ? own->second == RENDERER::FILAMENT : frame.filament;
    const bool available = Simulator::is_renderer_available(RENDERER::FILAMENT);
    ImGui::SameLine();
    if (icon_button("##realistic", Icon::VIEW_REALISTIC,
                    !available ? "Realistic: it needs a library built with MUJOCO_STAGE_BUILD_FILAMENT (and Vulkan, on Linux)"
                    : started  ? "Realistic: the program chooses it, since it uses these images"
                    : window.depth ? "Realistic: only for the colors"
                                   : "Realistic: the images of this camera, with a physically based renderer (Filament)",
                    available && !started && !window.depth, realistic))
        _call([name, renderer = realistic ? RENDERER::CLASSIC : RENDERER::FILAMENT](Simulator& sim) {
            sim.set_camera_renderer(name, renderer);
        }, "The renderer was not changed");

    // The resolutions with the proportions of the camera
    int camera_width, camera_height, width, height;
    camera_resolution(frame.m, name, camera_width, camera_height);
    _camera_window_size(frame, name, width, height);
    auto text_of = [](const int& w, const int& h) { return std::to_string(w) + " x " + std::to_string(h); };
    const std::string current = text_of(width, height);
    const float arrow = ImGui::GetFrameHeight(), text_width = ImGui::CalcTextSize(current.c_str()).x + 2 * ImGui::GetStyle().FramePadding.x;
    ImGui::SameLine();
    const bool with_text = ImGui::GetCursorScreenPos().x + text_width + arrow + gap < eye;  // not in a small window
    ImGui::SetNextItemWidth(text_width + arrow);
    ImGui::BeginDisabled(started);
    if (ImGui::BeginCombo("##resolution", current.c_str(), with_text ? ImGuiComboFlags_HeightLarge
                                                                      : ImGuiComboFlags_HeightLarge | ImGuiComboFlags_NoPreview))
    {
        window.controls_in_use = true;
        if (ImGui::Selectable((text_of(camera_width, camera_height) + "  (camera)").c_str(), width == camera_width && height == camera_height))
            set_camera_window_resolution(name, 0, 0);
        for (const int h : {120, 240, 360, 480, 720, 1080, 1440, 2160})
        {
            const int w = static_cast<int>(std::lround(static_cast<double>(h) * camera_width / camera_height));
            if (h != camera_height && w > 0 && w <= 4096
                && ImGui::Selectable(text_of(w, h).c_str(), width == w && height == h))
                set_camera_window_resolution(name, w, h);
        }
        ImGui::EndCombo();
    }
    else if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s\n%s", ("Resolution: " + current).c_str(),
                          started ? "The program chooses it, since it uses these images" : "Of this window. The camera of the model does not change");
    ImGui::EndDisabled();

    if (!window.distances.empty())
    {
        char text[64];
        std::snprintf(text, sizeof(text), "%.2f - %.2f m", window.nearest, window.farthest);
        ImGui::SameLine();
        if (ImGui::GetCursorScreenPos().x + ImGui::CalcTextSize(text).x + gap < eye)
        {
            ImGui::TextDisabled("%s", text);
            ImGui::SetItemTooltip("The distances in white and in black. Place the mouse over the image to see the\n"
                                  "distance of a point, along the axis of the camera.");
        }
    }
    ImGui::SameLine();
    ImGui::SetCursorScreenPos(ImVec2(std::max(eye, ImGui::GetCursorScreenPos().x), ImGui::GetCursorScreenPos().y));
    if (icon_button("##controls", window.controls ? Icon::EYE : Icon::EYE_CLOSED,
                    window.controls ? "Hide the controls: the image has more room.\nThey are seen while the mouse is over the window"
                                    : "Keep the controls below the image"))
        window.controls = !window.controls;
}

}  // namespace mujoco_stage

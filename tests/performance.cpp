/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "Performance.h"
#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericHumanoidRobot.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>
#include <mujoco_stage/robots/GenericQuadrupedRobot.h>
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{
using mujoco_stage::Model;
using mujoco_stage::RobotDescription;
using mujoco_stage::Simulator;
using performance::Timing;
namespace robots = mujoco_stage::robots;
namespace fs = std::filesystem;

template<class Prepare, class Native, class Stage>
Timing measure(int count, Prepare prepare, Native native, Stage stage)
{
    auto time = [count](auto& call) {
        using Clock = std::chrono::steady_clock;
        const auto start = Clock::now();
        for (int i = 0; i < count; i++)
            call();
        return std::chrono::duration<double, std::nano>(Clock::now() - start).count() / count;
    };
    std::array<double, 7> a{}, b{};
    // Discard the warm-up and alternate which implementation runs first.
    prepare();
    time(native);
    time(stage);
    for (std::size_t i = 0; i < a.size(); i++)
    {
        prepare();
        if (i % 2 == 0)
        {
            a[i] = time(native);
            b[i] = time(stage);
        }
        else
        {
            b[i] = time(stage);
            a[i] = time(native);
        }
    }
    std::sort(a.begin(), a.end());
    std::sort(b.begin(), b.end());
    return {a[a.size() / 2], b[b.size() / 2]};
}

// The generic robots and the distance fixture have self-contained XML.
struct Scene
{
    Simulator sim{Simulator::DISPLAY::HEADLESS};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d{nullptr, mj_deleteData};

    explicit Scene(const Model& model)
    {
        sim.load_model(model);
        char error[512] = {};
        std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(mj_parseXMLString(model.xml.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
        if (!spec)
            throw std::runtime_error(error);
        m.reset(mj_compile(spec.get(), nullptr));
        if (!m)
            throw std::runtime_error(mjs_getError(spec.get()));
        d.reset(mj_makeData(m.get()));
        if (!d)
            throw std::runtime_error("Cannot allocate MuJoCo data.");
    }
};

Timing steps(const RobotDescription& robot, int count)
{
    Scene s(robot.model);
    const int key = mj_name2id(s.m.get(), mjOBJ_KEY, robot.home_keyframe.c_str());
    if (key < 0)
        throw std::runtime_error("Missing home keyframe.");
    const auto timing = measure(count, [&]() {
        s.sim.reset_simulation(robot.home_keyframe);
        mj_resetDataKeyframe(s.m.get(), s.d.get(), key);
        mj_forward(s.m.get(), s.d.get());
    }, [&]() { mj_step(s.m.get(), s.d.get()); }, [&]() { s.sim.trigger_next_simulation_step(); });

    const auto q = s.sim.get_joint_positions(robot.joint_names);
    for (int i = 0; i < q.size(); i++)
    {
        const int id = mj_name2id(s.m.get(), mjOBJ_JOINT, robot.joint_names[i].c_str());
        if (id < 0 || !(std::abs(q[i] - s.d->qpos[s.m->jnt_qposadr[id]]) < 1e-9))
            throw std::runtime_error("The two simulations disagree at " + robot.joint_names[i]);
    }
    return timing;
}

Timing distances(bool branch)
{
    Model model;
    model.name = "distance.xml";
    model.xml = R"(<mujoco><worldbody>
        <body name="a"><geom size=".1"/><body pos="1 0 0"><geom size=".1"/></body></body>
        <body name="b" pos="5 0 0"><geom size=".1"/><body pos="-2 0 0"><geom size=".1"/></body></body>
    </worldbody></mujoco>)";
    Scene s(model);
    mj_forward(s.m.get(), s.d.get());
    using Scope = Simulator::BODY_SCOPE;
    const int geoms = branch ? 2 : 1;
    double native = 0, stage = 0;
    const auto timing = measure(100000, []() {}, [&]() {
        mjtNum points[6];
        native = 1e6;
        for (int a = 0; a < geoms; a++)
            for (int b = 2; b < 2 + geoms; b++)
                native = std::min(native, mj_geomDistance(s.m.get(), s.d.get(), a, b, native, points));
    }, [&]() {
        stage = branch ? s.sim.get_distance("a", "b").distance : s.sim.get_distance("a", "b", Scope::BODY, Scope::BODY).distance;
    });
    if (!(std::abs(native - stage) < 1e-9))
        throw std::runtime_error("The two distances disagree.");
    return timing;
}

using Version = std::array<int, 3>;

Version version(const std::string& text)
{
    std::istringstream in(text);
    Version v{};
    char a, b;
    if (in >> v[0] >> a >> v[1] >> b >> v[2] && a == '.' && b == '.' && in.eof())
        return v;
    return {};
}

void report(const std::map<std::string, Timing>& results)
{
    const std::string current = Simulator::get_version();
    const fs::path folder = fs::path("performance") / (std::string(PERFORMANCE_CONFIG) + "-" + mj_versionString());
    fs::create_directories(folder);
    std::string previous;
    for (const auto& file : fs::directory_iterator(folder))
    {
        const auto name = file.path().stem().string();
        if (file.path().extension() == ".txt" && version(previous) < version(name) && version(name) < version(current))
            previous = name;
    }
    std::map<std::string, Timing> baseline;
    if (!previous.empty())
    {
        std::ifstream in(folder / (previous + ".txt"));
        Timing t{};
        std::string name;
        while (in >> name >> t.native >> t.stage)
            if (t.native > 0 && t.stage > 0)
                baseline[name] = t;
    }

    std::ofstream out(folder / (current + ".txt"));
    out.exceptions(std::ios::badbit | std::ios::failbit);
    std::cout << "mujoco_stage " << current << ", MuJoCo " << mj_versionString() << ", " << PERFORMANCE_CONFIG << '\n'
              << "Median ns/call, 7 runs, HEADLESS. Previous version: " << (baseline.empty() ? "none recorded" : previous) << '\n'
              << "Case                     MuJoCo       Stage       Added   Overhead    Previous    Change\n";
    for (const auto& [name, t] : results)
    {
        out << name << ' ' << t.native << ' ' << t.stage << '\n';
        std::cout << std::fixed << std::setprecision(1) << std::left << std::setw(20) << name << std::right
                  << std::setw(11) << t.native << std::setw(12) << t.stage << std::setw(12) << t.stage - t.native
                  << std::setw(10) << 100 * (t.stage / t.native - 1) << '%';
        const auto old = baseline.find(name);
        if (old != baseline.end())
            std::cout << std::setw(12) << old->second.stage << std::setw(9) << 100 * (t.stage / old->second.stage - 1) << '%';
        else
            std::cout << "           -         -";
        std::cout << '\n';
        if (t.high_overhead())
            std::cout << "WARNING: " << name << " adds over 30% and 250 ns to MuJoCo.\n";
        if (old != baseline.end() && t.regression(old->second))
            std::cout << "WARNING: " << name << " is over 20% and 25 ns slower than " << previous << " after scaling by MuJoCo time.\n";
    }
    out.close();
}
}  // namespace

int main()
{
    try
    {
        report({{"step.manipulator", steps(robots::GenericManipulatorRobot::description(), 10000)},
                {"step.quadruped", steps(robots::GenericQuadrupedRobot::description(), 5000)},
                {"step.humanoid", steps(robots::GenericHumanoidRobot::description(), 1000)},
                {"distance.branch", distances(true)}, {"distance.body", distances(false)}});
    }
    catch (const std::exception& e)
    {
        std::cerr << "Cannot measure performance: " << e.what() << '\n';
        return 1;
    }
}

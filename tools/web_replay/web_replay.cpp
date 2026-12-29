/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

/**
Converts a recording of Simulator::start_state_recording() for the live pages of docs/live, which replay it in the browser:

    web_replay <recording.mjrec> <folder> [samples per second]

It writes the model in <folder>/<name>.xml, and the movement in <folder>/<name>.bin. A recording has all the state at each timestep.
This file has only the positions of the joints, with 16 bits each, so it is much smaller:

  - 4 bytes: the size of the header, in little endian, as the rest
  - the header, in JSON: the samples per second, their number, the names of the joints and of the free bodies, and the minimum and the
    step of each coordinate. It is filled with spaces up to a multiple of 4 bytes
  - for each coordinate (a joint, or the position and the quaternion of a body), its samples: the first one, and then the differences,
    which are mostly small numbers, so that the server compresses them well
*/

#include <mujoco_stage/Simulator.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using mujoco_stage::Simulator;

static std::string names_in_json(const std::vector<std::string>& names)
{
    std::ostringstream json;
    json << "[";
    for (std::size_t n = 0; n < names.size(); n++)
        json << (n > 0 ? "," : "") << std::quoted(names[n]);
    json << "]";
    return json.str();
}

static void convert(const std::string& recording, const std::filesystem::path& folder, const double& rate)
{
    Simulator sim(Simulator::DISPLAY::HEADLESS);
    sim.load_state_recording(recording);
    std::filesystem::create_directories(folder);
    const std::string name = std::filesystem::path(recording).stem().string();
    sim.save_model((folder / (name + ".xml")).string());

    // The coordinates: the joints, and then 7 for each free body
    const std::vector<std::string> joints = sim.get_joint_names(true), bodies = sim.get_floating_base_names();
    const int samples = static_cast<int>(std::floor(sim.get_replay_duration()*rate)) + 1;
    std::vector<std::vector<double>> coordinates(joints.size() + 7*bodies.size());
    for (int k = 0; k < samples; k++)
    {
        sim.set_replay_time(k/rate);
        std::size_t c = 0;
        const Eigen::VectorXd q = sim.get_joint_positions(joints);
        for (int n = 0; n < q.size(); n++)
            coordinates[c++].push_back(q(n));
        for (const std::string& body : bodies)
        {
            const DQ_robotics::DQ x = sim.get_base_pose(body);
            const Eigen::Vector3d p = x.translation().vec3();
            Eigen::Vector4d r = x.rotation().vec4();
            for (int n = 0; n < 3; n++)
                coordinates[c++].push_back(p(n));
            // r and -r are the same rotation: the one that is closer to the previous sample
            double same = 0;
            for (int n = 0; n < 4 && k > 0; n++)
                same += r(n)*coordinates[c + static_cast<std::size_t>(n)].back();
            if (same < 0)
                r = -r;
            for (int n = 0; n < 4; n++)
                coordinates[c++].push_back(r(n));
        }
    }

    std::ostringstream header, minimums, steps;
    minimums << std::setprecision(9);
    steps << std::setprecision(9);
    std::vector<std::uint16_t> data;
    for (std::size_t c = 0; c < coordinates.size(); c++)
    {
        const auto [low, high] = std::minmax_element(coordinates[c].begin(), coordinates[c].end());
        const double minimum = *low, step = (*high - *low)/65535;
        minimums << (c > 0 ? "," : "") << minimum;
        steps << (c > 0 ? "," : "") << step;
        std::uint16_t previous = 0;
        for (const double& value : coordinates[c])
        {
            const auto rounded = static_cast<std::uint16_t>(step > 0 ? std::lround((value - minimum)/step) : 0);
            data.push_back(static_cast<std::uint16_t>(rounded - previous));  // modulo 2^16
            previous = rounded;
        }
    }
    header << "{\"rate\":" << rate << ",\"samples\":" << samples << ",\"joints\":" << names_in_json(joints) << ",\"bodies\":"
           << names_in_json(bodies) << ",\"minimum\":[" << minimums.str() << "],\"step\":[" << steps.str() << "]}";
    std::string json = header.str();
    json.resize((json.size() + 3)/4*4, ' ');

    const std::filesystem::path file = folder / (name + ".bin");
    std::ofstream out(file, std::ios::binary);
    auto write = [&](const std::uint32_t& value, const int& bytes) {
        for (int n = 0; n < bytes; n++)
            out.put(static_cast<char>(value >> 8*n & 0xff));
    };
    write(static_cast<std::uint32_t>(json.size()), 4);
    out << json;
    for (const std::uint16_t& value : data)
        write(value, 2);
    if (!out.flush())
        throw std::runtime_error("It cannot write " + file.string());
    std::cout << file.string() << ": " << samples << " samples of " << coordinates.size() << " coordinates" << std::endl;
}

int main(int argc, char** argv)
{
    if (argc < 3 || argc > 4)
    {
        std::cerr << "Usage: web_replay <recording.mjrec> <folder> [samples per second]" << std::endl;
        return 1;
    }
    try
    {
        const double rate = argc > 3 ? std::stod(argv[3]) : 250;
        if (!(rate > 0))
            throw std::runtime_error("The samples per second must be positive");
        convert(argv[1], argv[2], rate);
    }
    catch (const std::exception& e)
    {
        std::cerr << "web_replay: " << e.what() << std::endl;
        return 1;
    }
    return 0;
}

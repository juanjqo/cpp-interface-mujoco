

# mujoco_stage

[![CI](https://github.com/juanjqo/mujoco_stage/actions/workflows/ci.yml/badge.svg)](https://github.com/juanjqo/mujoco_stage/actions/workflows/ci.yml)[![Docs](https://img.shields.io/badge/docs-GitHub_Pages-green)](https://juanjqo.github.io/mujoco_stage/)![Version](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2Fjuanjqo%2Fmujoco_stage%2Fmain%2FCMakeLists.txt&search=%5Cn%5Cs%2BVERSION%20%28%5B0-9.%5D%2B%29&replace=%241&label=version&color=blue)![Static Badge](https://img.shields.io/badge/status-experimental-critical)![Static Badge](https://img.shields.io/badge/Written_in-C%2B%2B20-blue)![Built with](https://img.shields.io/badge/Built_with-555555)[![DQ Robotics](https://img.shields.io/badge/DQ_Robotics-blue)](https://github.com/dqrobotics/cpp)[![MuJoCo](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2Fjuanjqo%2Fmujoco_stage%2Fmain%2Fdependencies.cmake&search=MUJOCO_VERSION%20%22%28%5B0-9.%5D%2B%29&replace=%241&label=MuJoCo&color=orange)](https://github.com/google-deepmind/mujoco)[![sas_cpp](https://img.shields.io/badge/sas__core-blue)](https://github.com/MarinhoLab/sas_cpp)[![Dear ImGui](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2Fjuanjqo%2Fmujoco_stage%2Fmain%2Fdependencies.cmake&search=IMGUI_VERSION%20%22%28%5B0-9.%5D%2B%29&replace=%241&label=Dear%20ImGui&color=blueviolet)](https://github.com/ocornut/imgui)[![ImPlot](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2Fjuanjqo%2Fmujoco_stage%2Fmain%2Fdependencies.cmake&search=IMPLOT_VERSION%20%22%28%5B0-9.%5D%2B%29&replace=%241&label=ImPlot&color=blueviolet)](https://github.com/epezent/implot)[![ImGuizmo](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2Fjuanjqo%2Fmujoco_stage%2Fmain%2Fdependencies.cmake&search=IMGUIZMO_COMMIT%20%22%28%5B0-9a-f%5D%7B7%7D%29&replace=%241&label=ImGuizmo&color=blueviolet)](https://github.com/CedricGuillemet/ImGuizmo)[![ImOGuizmo](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2Fjuanjqo%2Fmujoco_stage%2Fmain%2Fdependencies.cmake&search=IMOGUIZMO_COMMIT%20%22%28%5B0-9a-f%5D%7B7%7D%29&replace=%241&label=ImOGuizmo&color=blueviolet)](https://github.com/fknfilewalker/imoguizmo)[![Eigen](https://img.shields.io/badge/Eigen-3-blue)](https://eigen.tuxfamily.org)[![GLFW](https://img.shields.io/badge/GLFW-3-blue)](https://www.glfw.org)


¡Feliz Navidad!

![¡Feliz Navidad!](docs/images/christmas.gif)

![The demo example in the viewer, with the GUI: a humanoid, two manipulators, two quadrupeds and a mobile manipulator in a warehouse, drawn with Filament, with their trails, a floating window with the camera of the hand of the mobile manipulator, and plots of the errors of the controllers](docs/images/demo.gif)

A C++ toolkit for [MuJoCo](https://mujoco.org) to build scenes, simulate and control robots in real time, and visualize,
record and replay simulations, with a GUI based on [Dear ImGui](https://github.com/ocornut/imgui). Poses are represented
as unit dual quaternions, using [DQ Robotics](https://dqrobotics.github.io).

Programs that use the library can be written in C++17.

**Web page: [juanjqo.github.io/mujoco_stage](https://juanjqo.github.io/mujoco_stage/)**, with the [installation](https://juanjqo.github.io/mujoco_stage/installation.html), a
[first program](https://juanjqo.github.io/mujoco_stage/first_program.html), the [guides](https://juanjqo.github.io/mujoco_stage/guides.html), the [examples](https://juanjqo.github.io/mujoco_stage/gallery.html)
and the [API reference](https://juanjqo.github.io/mujoco_stage/api/).

**Try it in your browser**, without installing anything: the [solar system](https://juanjqo.github.io/mujoco_stage/live/solar_system.html),
[dodging tennis balls](https://juanjqo.github.io/mujoco_stage/live/dodge_ball.html) and the [tennis racket theorem](https://juanjqo.github.io/mujoco_stage/live/tennis_racket.html).

> [!NOTE]
> This project was called `cpp-interface-mujoco`. Version 2.0 also changes the names in the code: see
> [how to update your programs](docs/migration.md). The last version with the previous names is `v1.16.0`.

## Features

- **Simulation** in real time, in its own thread, or step by step, with a window or without it (headless), from an MJCF
  model in a file or in memory
- **Sensors and cameras**: IMUs, force/torque and touch sensors, rangefinders, and images with depth
- **Scene builder**: floors, terrains, lights, objects, meshes and robots placed in code, also while the simulation runs
- **[Assets](docs/scene_builder.md#assets)**: tables, chairs, shelves, cardboard boxes, floors, glassware, a laboratory, a warehouse and more, ready to use
  in the code and in the editor
- **[Your own folders of models](docs/gui.md#library)**: click **Add folder...** in the Library panel of the editor, and add its models with
  a double click. For example, a copy of [mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie), or of
  [mujoco_stage_assets](https://github.com/juanjqo/mujoco_stage_assets), which has more objects and environments
- **[Realistic images](docs/gui.md#realistic-images)** with [Filament](https://github.com/google/filament)
- **Record and replay**: keep a simulation in a file, and see it again from any instant and point of view, or export it to CSV
- **GUI and editor**: inspect and move the robots, plot signals, record videos, and edit models with `mujoco_stage_editor`
- **Drawing and measuring**: frames, trajectories, centers of mass, contacts, distances and support polygons
- **Robots library**: generic arms, quadrupeds, humanoids and mobile bases, with their DQ Robotics kinematics,
  and the [UMIRobot](docs/robots.md#umirobot) (GPL). Models of other real robots are in [mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots)

The [editor](docs/gui.md#editor), with two robots of [mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) in the industrial
plant of [mujoco_stage_assets](https://github.com/juanjqo/mujoco_stage_assets):

![The editor, with its panels: in an industrial plant with white tanks and pumps, a yellow quadruped, which is selected, has its arm next to the red wheel of a valve. Behind it, a traffic cone and a black quadruped. Below, the Library panel shows the robots of mujoco_menagerie](docs/images/editor.jpg)

[Realistic images](docs/gui.md#realistic-images), also while the simulation runs (the [laboratory](examples/laboratory.cpp)
example):

![A laboratory with white walls and a big window: on a workbench of oak, in the sun, a glossy amber monkey, a small robot arm of aluminium, and a beaker and a flask with a blue liquid. Behind it, more monkeys on a shelf, of marble, copper, walnut, chrome and leather, and one of gold on a pedestal of bricks](docs/images/laboratory.jpg)

[Simulate, record and replay](docs/simulation.md#record-and-replay-a-simulation) any simulation:

![The replay of a recording, with its time and its speed: a humanoid bends backwards while tennis balls pass over it, leaving rings in the air, one hits its leg, and it falls on its back. The camera goes around it in slow motion, and then everything goes backwards](docs/images/dodge_ball.gif)

## Quick start

These are the steps on Ubuntu. For the other systems, Docker, a Debian package or an installation without sudo, see
**[Installation](https://juanjqo.github.io/mujoco_stage/installation.html)** in the web page.

Dependencies

```shell
sudo apt install build-essential cmake git libeigen3-dev libglfw3-dev libgl1-mesa-dev libegl-dev
sudo add-apt-repository ppa:dqrobotics-dev/development
sudo apt update && sudo apt install libdqrobotics
```

Clone and install 

```shell
git clone https://github.com/juanjqo/mujoco_stage.git
cd mujoco_stage
./install.sh   # downloads MuJoCo: the first build takes a few minutes
```

Then run an [example](docs/examples.md):

```shell
cd build/examples && ./demo
```

## Usage

```cmake
find_package(mujoco_stage REQUIRED)
target_link_libraries(${YOUR_LIBRARY} PRIVATE mujoco_stage::mujoco_stage)
# for the generic robot models (GenericManipulatorRobot below); it also links the library
target_link_libraries(${YOUR_LIBRARY} PRIVATE mujoco_stage::generic_robots)
```

The physics runs in real time in its own thread, and the window draws itself. Your program is only the control loop, which can be written in two ways.

**With `run()`**, the shortest one. It calls your function at a frequency, until the window is closed:

```cpp
#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>

using DQ_robotics::DQ;
using Eigen::VectorXd;
using mujoco_stage::RobotDescription;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;

int main()
{
    const RobotDescription robot = GenericManipulatorRobot::description();

    Simulator sim;
    sim.load_model(robot.model);  // or, for your own model file: sim.load_model("my_robot.xml")

    const std::vector<std::string>& joints = robot.joint_names;
    sim.reset_simulation(robot.home_keyframe);  // initial configuration from a keyframe
    const VectorXd q_home = sim.get_joint_positions(joints);

    sim.run(500, [&]()  // your control loop: 500 Hz
    {
        VectorXd q = sim.get_joint_positions(joints);
        VectorXd q_ref = q_home + VectorXd::Constant(joints.size(), 0.2*sin(sim.get_simulation_time()));
        sim.set_joint_target_positions(joints, q_ref);  // drives the position actuators

        DQ x = sim.get_site_pose(robot.end_effector_sites.at(0));  // site pose as a unit dual quaternion
    });
}
```

**With your own loop**, e.g., to end it with another condition. This program does the same:

```cpp
#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>

using DQ_robotics::DQ;
using Eigen::VectorXd;
using mujoco_stage::RobotDescription;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;

int main()
{
    const RobotDescription robot = GenericManipulatorRobot::description();

    Simulator sim;
    sim.load_model(robot.model);  // or, for your own model file: sim.load_model("my_robot.xml")

    const std::vector<std::string>& joints = robot.joint_names;
    sim.reset_simulation(robot.home_keyframe);  // initial configuration from a keyframe
    const VectorXd q_home = sim.get_joint_positions(joints);

    sim.start_simulation();

    sim.set_control_period(0.002);  // your control loop: 500 Hz
    while (!sim.should_close_window())  // also processes the window events
    {
        VectorXd q = sim.get_joint_positions(joints);
        VectorXd q_ref = q_home + VectorXd::Constant(joints.size(), 0.2*sin(sim.get_simulation_time()));
        sim.set_joint_target_positions(joints, q_ref);  // drives the position actuators

        DQ x = sim.get_site_pose(robot.end_effector_sites.at(0));  // site pose as a unit dual quaternion
        sim.wait_for_next_cycle();  // waits for what is left of the 2 ms
    }
    sim.stop_simulation();
}
```

To advance the simulation one step at a time, see [Real time and stepped simulation](docs/simulation.md#real-time-and-stepped-simulation).

## Guides

| Guide | What it explains |
|---|---|
| [Installation](https://juanjqo.github.io/mujoco_stage/installation.html) | Prerequisites, installation with and without sudo, options of the build, Docker, Debian package |
| [Examples](docs/examples.md) | What each example shows |
| [Simulation and robot state](docs/simulation.md) | Real time and stepped simulation, headless mode, joint commands and dynamics, sites, floating bases, models in memory |
| [Sensors and cameras](docs/sensors_and_cameras.md) | Reading sensors and images, and adding them to a scene |
| [Scene builder](docs/scene_builder.md) | Building a scene in code, and editing it while it runs |
| [Robots library](docs/robots.md) | The generic robots, their kinematics, and embedding your own models |
| [GUI and editor](docs/gui.md) | The panels, moving and adding objects, `mujoco_stage_editor`, plots, screenshots and videos |
| [Frames, trajectories and measurements](docs/visualization.md) | Reference frames, trails, center of mass, contacts, distances, support polygon |
| [Plugins](docs/plugins.md) | Adding your own parts to a simulator, e.g., the connection to a robot driver |
| [API summary](docs/api.md) | All the methods in a table |
| [Updating to version 2.0](docs/migration.md) | The previous names of the code, and the new ones |
| [Development](docs/development.md) | Running the tests, and building the web page |

They are also in the [web page](https://juanjqo.github.io/mujoco_stage/), with the
[documentation of all the classes and methods](https://juanjqo.github.io/mujoco_stage/api/).

> [!WARNING]
> <img src="https://github.com/juanjqo/capybara_toolkit/assets/23158313/2e0dbd2d-9b12-4930-9ffe-511d8270de03" alt="A capybara" width="250">
>
> This project is experimental and under active development. Do not use it for production or important demos.

## Credits

The capybaras of the logo, of the assistant of the editor, of this page and of the web page were designed by Camila Andrea Quiroz Omana,
and are licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): if you use them, say who designed them. For example:

> Capybaras by Camila Andrea Quiroz Omana, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)

## License

Copyright (C) 2025-2026 Juan Jose Quiroz Omana. Licensed under the [LGPL-3.0-or-later](LICENSE), which supplements
the [GPL-3.0](COPYING). The model of the UMIRobot, which is in a library of its own, is under the
[GPL-3.0-or-later](robots/models/umirobot/LICENSE), and so is `mujoco_stage_editor` when it is distributed with it.
The capybaras have [their own license](docs/_static/capybaras/LICENSE.txt), CC BY 4.0 (see [Credits](#credits)).

This project uses [MuJoCo](https://github.com/google-deepmind/mujoco),
[DQ Robotics](https://github.com/dqrobotics/cpp) and other libraries: see
[Third-party software and licenses](docs/third_party.md).



# cpp-interface-mujoco

[![CI](https://github.com/juanjqo/cpp-interface-mujoco/actions/workflows/ci.yml/badge.svg)](https://github.com/juanjqo/cpp-interface-mujoco/actions/workflows/ci.yml)[![Docs](https://img.shields.io/badge/docs-GitHub_Pages-green)](https://juanjqo.github.io/cpp-interface-mujoco/)![Version](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2Fjuanjqo%2Fcpp-interface-mujoco%2Fmain%2FCMakeLists.txt&search=%5Cn%5Cs%2BVERSION%20%28%5B0-9.%5D%2B%29&replace=%241&label=version&color=blue)![Static Badge](https://img.shields.io/badge/status-experimental-critical)![Static Badge](https://img.shields.io/badge/Written_in-C%2B%2B20-blue)![Static Badge](https://img.shields.io/badge/MuJoCo-3.16-orange)


![The demo example in the viewer, with the GUI: a humanoid, two manipulators, two quadrupeds and a mobile manipulator, with their trails, a floating window with the camera of the hand of the mobile manipulator, and plots of the errors of the controllers](docs/images/demo.gif)

An unofficial [DQ Robotics](https://dqrobotics.github.io) interface for C++20 to interact with [MuJoCo](https://mujoco.org).
The programs that use it can be in C++17.

<p align="center"><img src="docs/images/logo.svg" alt="Logo: a capybara" width="160"></p>

## Features

- Load an MJCF (XML) model from a file or from memory, and draw it in a GLFW window (mouse orbit/pan/zoom, FPS,
  simulation-time and real-time-factor overlay). A viewer thread draws the window: no render calls are needed
- Real-time simulation: `start_simulation()` runs the physics in its own thread, in real time, like a real robot. The
  program reads the state and sends commands at its own rate, and never waits for a simulation step. Or step the
  simulation yourself with `trigger_next_simulation_step()`
- Joint space: read positions, velocities and actuator forces; teleport joints; command position, velocity or
  torque actuators
- Dynamics of the joints: read the mass matrix, and the Coriolis, centrifugal and gravity forces
- Task space: get and set the pose of any site, and get the pose of any body, as a unit dual quaternion
- Floating-base robots (humanoids, quadrupeds): get and set the pose and twist of the base, reset to a keyframe, and
  make the camera follow the robot
- Sensors: IMUs, force/torque sensors, touch sensors, rangefinders, and any MuJoCo sensor, read as DQ Robotics types
  (orientations, wrenches), also while the simulation runs; add them to scenes in code
- Cameras: render cameras offscreen at their own rates, with RGB and depth, in WINDOW and HEADLESS mode (EGL), as
  images with the layout of a ROS `sensor_msgs/Image`; add them to scenes in code, on robots or in the world
- Grasping: weld an object to a robot, and release it, while the simulation runs
- Reference frames: draw named frames at runtime from dual quaternion poses, without editing the XML model
- Center of mass: read it, and draw it with its projection onto the ground
- Contacts: read what touches a body, where, and with which force
- Distances: read the shortest one between two bodies, or two robots, before they touch
- Support polygon of legged robots: read it, with the static stability margin, and draw it
- Trajectories: draw paths, and the trails that bodies, sites and reference frames leave as they move
- Visualization toggles: wireframe, joint axes, contact forces, center of mass, site frames
- GUI (optional): docked panels around the 3D view, in the style of the editors of 3D tools: the tree of bodies, the
  pose of the selected body, joints within their limits, sensors, visualization options, a profiler of the simulation
  steps, and play/pause/step/reset controls. Select bodies by clicking them, and push, drag or rotate them with the
  mouse (Ctrl + drag, MuJoCo's perturbation), or place them with a gizmo, and turn the camera with a navigation gizmo
  that shows the axes of the world. Floating windows show what the cameras of the model see, and
  bodies and sites can leave trails. Built with [Dear ImGui](https://github.com/ocornut/imgui)
- Editor of models, `mujoco_editor`: open an MJCF file, add sites, sensors, cameras, lights and objects in the window, copy
  them, place them and save it. A program can also save its scene, with `save_model()`
- Plots of the joints, the sensors and the signals of your program (e.g., the error of a controller), while the
  simulation runs
- Screenshots and videos (MP4 or GIF) of the window, from the program or from the GUI
- Simulation reset, to the initial configuration or to a keyframe of the model
- Headless mode (no window) for automated tests, CI and batch experiments
- Generic robots library: generic robot models embedded in the library, loaded by including a header (no model files
  needed). Models of real robots (e.g., the Unitree B1 and Z1) are in
  [cpp-interface-mujoco-robots](https://github.com/juanjqo/cpp-interface-mujoco-robots), a package built on this one
- Scene builder: build a scene in code (floor, planes, uneven terrains, lights, boxes, spheres, cylinders, capsules,
  meshes, sites and robots, also from MJCF files, posed with dual quaternions), put objects on robots or on other objects,
  set their friction, and edit the scene while it runs: add or remove objects and robots without resetting the simulation
- CMake package: `find_package(dqrobotics-interface-mujoco)`, the targets `dqrobotics_extensions::interface-mujoco`
  and `dqrobotics_extensions::interface-mujoco-generic-robots`, and `dq_mujoco_embed_model()` to embed models

## Install

> [!NOTE]
> Non-sudo privileges? Create a custom prefix folder (e.g. `~/opt`) to hold `lib/` and `include/` without needing root.
> See [this guide](https://ros2-tutorial.readthedocs.io/en/latest/cmake/cmake_packages_without_sudo.html) for
> background.

### Prerequisites

| Dependency | How it is obtained |
|---|---|
| [MuJoCo](https://github.com/google-deepmind/mujoco) 3.16.0 | Downloaded and built automatically by CMake (`FetchContent`), and installed together with this library |
| [sas_cpp](https://github.com/MarinhoLab/sas_cpp) (`marinholab_sas_core`) | Its `ThreadManager` runs the physics, viewer and camera threads. The installed package is used if found (`libmarinholab-sas-core` from the SmartArmStack apt repository); otherwise it is downloaded and built automatically, and installed together with this library |
| [DQ Robotics C++](https://github.com/dqrobotics/cpp) | Install manually (see below) |
| Eigen3, GLFW, OpenGL | System packages |
| EGL (optional, Linux) | System package. It renders the cameras in HEADLESS mode (no display needed); without it, cameras need WINDOW mode |
| [ffmpeg](https://ffmpeg.org) (optional) | System package (`sudo apt install ffmpeg` or `brew install ffmpeg`). It is only needed to [record videos](#screenshots-and-videos), not to build the library |
| [Dear ImGui](https://github.com/ocornut/imgui) 1.93.0 (docking branch), [ImGuizmo](https://github.com/CedricGuillemet/ImGuizmo), [ImOGuizmo](https://github.com/fknfilewalker/imoguizmo) and [ImPlot](https://github.com/epezent/implot) 1.1 | For the GUI (`DQ_MUJOCO_BUILD_GUI`, ON by default). Downloaded automatically by CMake and built into the library, with their symbols hidden: they are not installed, and projects that use this library need nothing else (they can use their own ImGui) |

Ubuntu:

```shell
sudo apt install build-essential cmake git libeigen3-dev libglfw3-dev libgl1-mesa-dev libegl-dev
sudo add-apt-repository ppa:dqrobotics-dev/development
sudo apt update && sudo apt install libdqrobotics
```

macOS:

```shell
brew install cmake eigen glfw
```

Then build and install [DQ Robotics C++](https://github.com/dqrobotics/cpp) from source.

If you're installing any of the above without sudo, install them to the same custom prefix `~/opt`, and see the
non-sudo instructions below.

### Clone the repository

```shell
mkdir -p ~/git && cd ~/git
git clone https://github.com/juanjqo/cpp-interface-mujoco.git
cd ~/git/cpp-interface-mujoco
```

### Sudo users

```shell
# 1. Configure: choose Release, and (optionally) where to install it.
#    Omit -DCMAKE_INSTALL_PREFIX to use the system default (/usr/local on Linux).
#    To build only the library, add -DDQ_MUJOCO_BUILD_EXAMPLES=OFF -DDQ_MUJOCO_BUILD_TESTS=OFF
#    To skip the robots library (embedded robot models), add -DDQ_MUJOCO_BUILD_ROBOTS=OFF
#    To build without the GUI of the viewer (Dear ImGui), add -DDQ_MUJOCO_BUILD_GUI=OFF
#    To skip the editor (mujoco_editor), add -DDQ_MUJOCO_BUILD_EDITOR=OFF
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=/usr/local

# 2. Build the library, examples and tests.
cmake --build build -j$(nproc)

# 3. (Optional) Run the tests.
ctest --test-dir build --output-on-failure

# 4. Install the headers, the library, MuJoCo, and the exported CMake package, then refresh the linker cache.
sudo cmake --install build
sudo ldconfig
```

### Non-sudo users

```shell
# 1. Configure: choose Release, and install to your own prefix instead of a system path.
#    To build only the library, add -DDQ_MUJOCO_BUILD_EXAMPLES=OFF -DDQ_MUJOCO_BUILD_TESTS=OFF
#    To skip the robots library (embedded robot models), add -DDQ_MUJOCO_BUILD_ROBOTS=OFF
#    To build without the GUI of the viewer (Dear ImGui), add -DDQ_MUJOCO_BUILD_GUI=OFF
#    To skip the editor (mujoco_editor), add -DDQ_MUJOCO_BUILD_EDITOR=OFF
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=$HOME/opt

# 2. Build the library, examples and tests.
cmake --build build -j$(nproc)

# 3. (Optional) Run the tests.
ctest --test-dir build --output-on-failure

# 4. Install the headers, the library, MuJoCo, and the exported CMake package. No sudo needed.
cmake --install build
```

> [!TIP]
> If you skipped exporting `CMAKE_PREFIX_PATH` (along with `LD_LIBRARY_PATH`, `LIBRARY_PATH`, and `CPATH`) in
> `~/.bashrc` (see [this guide](https://ros2-tutorial.readthedocs.io/en/latest/cmake/cmake_packages_without_sudo.html)),
> any project that later does `find_package(dqrobotics-interface-mujoco)` needs to be told where to look, since
> `$HOME/opt` isn't a default search path:
>
> ```shell
> cmake -S . -B build -DCMAKE_PREFIX_PATH=$HOME/opt
> ```

On Linux, the icon of the simulator in the dock comes from two files that the installation puts in `share/`. Desktops
do not look for them in `$HOME/opt`, nor in the build folder. To see the icon there, copy them to your user folder:

```shell
install -Dm644 resources/cpp-interface-mujoco.desktop -t ~/.local/share/applications
install -Dm644 docs/images/logo.svg ~/.local/share/icons/hicolor/scalable/apps/cpp-interface-mujoco.svg
```

The first configure downloads and compiles MuJoCo, so it takes a few minutes. After updating the library (e.g.,
`git pull`), build and install it again.

### Docker

The compose files of [`docker/`](docker) build an image with the library installed (Ubuntu 24.04), and run the
[`demo`](examples/demo.cpp) example.

Ubuntu, without a GPU (the window is drawn in software):

```shell
cd ~/git/cpp-interface-mujoco/docker
docker compose up --build
```

Ubuntu, with an NVIDIA GPU and the
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html):

```shell
cd ~/git/cpp-interface-mujoco/docker
docker compose -f compose.gpu.yaml up --build
```

If the X server refuses the connection, run `xhost +local:root` first.

macOS (Apple silicon), with Docker Desktop:

```shell
cd ~/git/cpp-interface-mujoco/docker
docker compose -f compose.macos.yaml up --build
```

and open the window in the browser, at <http://localhost:6080/vnc.html?autoconnect=true&resize=scale>. It is drawn in
software, because Docker has no access to the GPU of the Mac.

Without a GPU, the window is faster if you turn off Shadow and Reflection in the Visualization panel.

To run another example, give its name, e.g., `docker compose run --rm demo ./gui` (with the same `-f` file).

The screenshots and videos taken from the GUI are saved in `docker/captures` of this repository.

### Debian package

`debian/` builds the library as the Debian package `libdqrobotics-interface-mujoco` (the library, its headers, the CMake
package and MuJoCo's `libmujoco.so`), the way the [SmartArmStack](https://github.com/SmartArmStack/smart_arm_stack_ROS2)
apt repository builds its C++ libraries. With the prerequisites above, `libmarinholab-sas-core` and `devscripts`
installed:

```shell
bash tools/bump-changelog.sh   # stamps the rolling version YY.MM.NN (tools/version.sh)
dpkg-buildpackage -us -uc -b   # the .deb is written to the parent directory
sudo apt install ../libdqrobotics-interface-mujoco_*.deb
```

The build downloads MuJoCo, like the CMake build, so it needs network access.

## Examples

```shell
cd ~/git/cpp-interface-mujoco/build/examples
./joint_control
./site_poses
./reference_frames
./floating_base
./twist_open_loop
./scene_builder
./demo
```

| Example | What it shows |
|---|---|
| [`joint_control`](examples/joint_control.cpp) | Real-time simulation with a 500 Hz control loop: sinusoidal joint references tracked by position actuators; prints joint positions, velocities, torques and the real-time factor |
| [`site_poses`](examples/site_poses.cpp) | Moves a free-standing `target` frame with `set_site_pose` and reads the `end_effector` frame with `get_site_pose` |
| [`reference_frames`](examples/reference_frames.cpp) | Draws desired, measured and fixed reference frames, the desired path, and the trail of the end effector |
| [`floating_base`](examples/floating_base.cpp) | A quadruped starts from its `home` keyframe, rocks its trunk with the leg actuators and gets pushed with `set_base_twist`; the camera follows it |
| [`sensors`](examples/sensors.cpp) | Reads sensors in real time: the IMU of a quadruped, touch sensors on its feet and a rangefinder under its trunk while it bobs up and down, and a force/torque sensor on the wrist of an arm |
| [`cameras`](examples/cameras.cpp) | Renders two cameras while the simulation runs: one on the trunk of a quadruped (RGB and depth, 30 Hz) and one fixed in the world (FAST quality, 10 Hz); writes their latest images to PPM files once per second. Also in HEADLESS mode (`./cameras headless`) |
| [`scene_builder`](examples/scene_builder.cpp) | Builds a scene in code (a table, two quadrupeds, an arm and a kinematic block moved with `set_body_pose`) and edits it while it runs in real time: a ball is dropped every 2 s and the oldest is removed; the arm's kinematics, moved to where it was placed, are drawn on its end effector |
| [`gui`](examples/gui.cpp) | The GUI of the viewer with a scene built in code (an arm, a quadruped, a rangefinder, a camera and free objects): select bodies to see their poses, watch the joints and sensors, change the visualization options, and pause, step and reset the simulation from the menu bar |
| [`mobile_manipulator`](examples/mobile_manipulator.cpp) | An arm on a differential-drive base: the hand follows a path much larger than the reach of the arm. A single controller, with the whole-body model of DQ Robotics (`DQ_WholeBody`) and the constraint of the wheels, moves the wheels and the joints of the arm |
| [`demo`](examples/demo.cpp) | Several robots in one scene, each with its controller: a humanoid driven by torques bends its knees and moves its hands, with its support polygon and center of mass; two arms follow a circle and a figure of eight with kinematic control; two quadrupeds trot around them; a mobile manipulator drives at their side while its hand follows a figure of eight. With reference frames, desired paths, trails and [plots](#plots) |
| [`twist_open_loop`](examples/twist_open_loop.cpp) | Stepped simulation paced by a sas `Clock`: commands a floating box with constant twists (no feedback) in `WORLD_FRAME` and `BODY_FRAME`, before every step: rise, orbit the world z axis, spin in place, drive in a circle, descend |

All the examples show the [GUI](#gui) (`set_gui_enabled()`), if the library was built with it. The first three
examples use `GenericManipulatorRobot`, a generic 6-DoF arm, `floating_base` uses
`GenericQuadrupedRobot`, `scene_builder` and `gui` use both, `mobile_manipulator` uses `GenericManipulatorRobot` on a
`GenericDifferentialRobot`, and `demo` uses all of them and `GenericHumanoidRobot`. They are from the
[robots library](#robots-library), so they need no model files.
`twist_open_loop` uses [`examples/models/floating_box.xml`](examples/models/floating_box.xml), a box with gravity
compensation, which is copied next to the executables at build time.

## Tests

```shell
cd ~/git/cpp-interface-mujoco
ctest --test-dir build --output-on-failure
```

Most tests run in headless mode. The ones that check the window need a display; on a headless machine, run
`xvfb-run -a -s "-screen 0 1280x1024x24" ctest --test-dir build --output-on-failure`, as the
[CI workflow](.github/workflows/ci.yml) does. If Valgrind is installed, an extra test checks the destructor for reads
of uninitialized memory. The videos are only tested if ffmpeg is installed.

## Usage

```cmake
find_package(marinholab_sas_core REQUIRED)
find_package(dqrobotics-interface-mujoco REQUIRED)
target_link_libraries(${YOUR_LIBRARY} PRIVATE dqrobotics_extensions::interface-mujoco)
# for the generic robot models (GenericManipulatorRobot below); it also links the interface
target_link_libraries(${YOUR_LIBRARY} PRIVATE 
dqrobotics_extensions::interface-mujoco-generic-robots
marinholab::sas::core
)
```

```cpp
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h>
#include <dqrobotics_extensions/interfaces/mujoco/robots/GenericManipulatorRobot.h>
#include <marinholab/sas/core/sas_clock.hpp>

using namespace DQ_robotics;             // DQ, i_, j_, k_, E_, ...
using namespace DQ_robotics_extensions;  // DQ_MujocoInterface
using namespace Eigen;

int main()
{
    const DQ_MujocoRobotDescription robot = GenericManipulatorRobot::description();

    DQ_MujocoInterface mi;
    mi.set_gui_enabled(mi.is_gui_available());
    mi.load_model(robot.model);  // or, for your own model file: mi.load_model("my_robot.xml")

    const std::vector<std::string>& joints = robot.joint_names;
    mi.reset_simulation(robot.home_keyframe);  // initial configuration from a keyframe
    const VectorXd q_home = mi.get_joint_positions(joints);

    mi.start_simulation();  // the physics runs in real time in its own thread; the window draws itself

    marinholab::sas::core::Clock clock(0.002);  // your control loop: 500 Hz
    clock.init();
    while (!mi.should_close_window())  // also processes the window events
    {
        VectorXd q = mi.get_joint_positions(joints);
        VectorXd q_ref = q_home + VectorXd::Constant(joints.size(), 0.2*sin(mi.get_simulation_time()));
        mi.set_joint_target_positions(joints, q_ref);  // drives the position actuators

        DQ x = mi.get_site_pose(robot.end_effector_sites.at(0));  // site pose as a unit dual quaternion
        clock.update_and_sleep();
    }
    mi.stop_simulation();
}
```

(`#include <marinholab/sas/core/sas_clock.hpp>` and link `marinholab::sas::core` for the `Clock`; any other way of
pacing the loop works too.)

### Real time and stepped simulation

There are two ways to run the simulation. In both, a viewer thread draws the window at 60 Hz, so there is nothing to
render; just call `should_close_window()` regularly from the main thread (e.g., as the loop condition), since GLFW
only processes the window events (mouse, resize, close) there.

| | Real time: `start_simulation()` ... `stop_simulation()` | Stepped: `trigger_next_simulation_step()` |
|---|---|---|
| Who advances the time | A physics thread, which keeps the simulation time equal to the wall-clock time | Your program, one timestep per call |
| Your loop | Runs at its own rate (e.g., 500 Hz with a sas `Clock`), like the control loop of a real robot | Must pace itself if it should run in real time; otherwise the simulation runs as fast as possible |
| Getters (`get_*`) | Read the state published after the last step: they never wait for a step (about 1 µs) | Read the current state |
| Commands (`set_joint_target_*`) | Applied before the next step | Applied at the next `trigger_next_simulation_step()` |
| Teleports (`set_joint_positions`, `set_base_pose`, `reset_simulation`, ...) | Take effect at once (they wait for the step in progress) | Take effect at once |
| Use it for | Demos, teleoperation, controllers that will run on a real robot | Deterministic experiments, CI, per-step control |

If the computer cannot keep up, the real-time simulation runs as fast as it can; `get_real_time_factor()` and the
window overlay show the simulated time per wall-clock time. `trigger_next_simulation_step()` throws while the
simulation runs in real time, and `load_model()` stops it.

In stepped mode, nothing slows the loop down: without pacing, the simulation runs as fast as the computer allows. To
step it in real time, pace the loop (e.g., with a sas `Clock`, as in [`twist_open_loop`](examples/twist_open_loop.cpp)),
or use `start_simulation()`.

### Window and headless mode

```cpp
DQ_MujocoInterface windowed;  // opens a 1280x920 window titled with the model name and the version
DQ_MujocoInterface custom(DQ_MujocoInterface::RENDERING::WINDOW, "My simulation", 1920, 1080);
DQ_MujocoInterface headless(DQ_MujocoInterface::RENDERING::HEADLESS);  // no window, no display needed
```

In headless mode, no window is opened and `should_close_window()` always returns `false`, so the same simulation loop
works in both modes. Real-time and stepped simulation work in both.

### GUI

```cpp
DQ_MujocoInterface mi;
mi.set_gui_enabled(true);  // before or after load_model()
mi.load_model(scene.build());
```

The GUI surrounds the 3D view with docked panels: **Scene** (the tree of the model, with a search box: each joint is
between the body that it moves and the parent of that body, and the sites, cameras, lights and sensors are on their
bodies; **Show** chooses what is listed, also the geometries; select a body there or by clicking it in the 3D view, and
it is highlighted with its children; Escape clears the selection), **Properties** (the pose of the selected body:
position and rotation; its mass; follow it with the camera; or the data of the selected joint, site, camera, light or
sensor, e.g., the pose of a site in the world and in its body), **Joints** (positions
within their limits, and velocities), **Sensors**, and **Visualization** (shadows, reflections, wireframe, joint axes,
contact forces, frames, labels, groups, ...). The **Profiler** shows what takes the time of a simulation step
(collisions, constraints, solver and the rest), the slowest step of the last 10 s, and the number of contacts,
constraints and solver iterations. It measures the physics, not the program. **Plots** draws joints, sensors and signals
of the program (see [Plots](#plots)). The panels can be moved, docked elsewhere
and closed (View menu). **View > Camera windows** shows the images of a camera in a floating window (see
[Cameras](#cameras)). The menu bar has the simulation controls (also reset to a keyframe), the camera (free, following
a body, or a camera of the model) and the version and license of the library (Help > About cpp-interface-mujoco), and
the status bar shows the simulation time, the real-time factor, the time to compute a step and the timestep, and the
frame rate (place the mouse over each one to see what it is). On its right are the name of the
model, and the version and the author of the library (a click opens About), as far as they fit.

**Ctrl + drag** in the 3D view interacts with the selected body, as in MuJoCo's simulate (MuJoCo's perturbation):
left drag rotates it, right drag moves it (with Shift: in the horizontal plane). While the simulation steps, a spring
force pulls the body towards the mouse, so the robot and its controller respond (e.g., push a quadruped to test its
balance, or lift an object into a gripper); while it does not run, free and kinematic bodies are moved to the mouse at
once. The force is only applied while dragging.

The **gizmo**, as in Omniverse, moves (W) and rotates (E) the selected body with handles, in the world or body axes
(toolbar in the top-left corner of the 3D view; Q hides it). It moves free bodies (objects, floating bases),
kinematic bodies, and fixed bodies attached to the world, such as the base of a fixed robot, which moves the whole
robot, and sites, cameras and lights; bodies moved by their joints have none. A dragged body is held at the gizmo, also while the
simulation runs (free bodies are released with zero velocity). Fixed bodies, sites, cameras and lights keep their new pose, also in `edit_scene()`;
`reset_simulation()` puts free and kinematic bodies back, unless they were moved before the simulation started (at time
0): then they start where they were placed. The **navigation gizmo**, in the top-right corner, shows the
axes of the world (X, Y, Z), as in Blender: click an axis to look along it, or drag the gizmo to turn the camera.

The **Add** menu (or a right click on a body or a joint of the Scene panel) adds a **site** to the selected body: a
sphere, a capsule, a cylinder, an ellipsoid, a box or a plane (a thin box) that the body carries, without mass or
collisions, so the robot moves as before. It is useful, e.g., to mark a link with the primitives of a constraint. Place
it with the gizmo, or with exact values in the Properties panel, relative to the world or to its body, and change its
name, size and color there. To move it to another body, drop it on that body (or on the joint that moves it) in the
Scene panel: it stays where it is in the world. The program reads its pose with `get_site_pose()`.

The menu also adds **objects with physics**: a box, a sphere, a cylinder or a capsule. In the Properties panel, change their
name, shape, size, color, mass and friction, whether they collide, and their type: free, fixed or kinematic (it moves and
pushes the others, but nothing moves it). The mass stays the same when the size changes.

**Duplicate** (Ctrl+D, or a right click in the Scene panel) copies the selected site, camera or light, or a body of the world with
everything on it: an object, or a whole robot with its joints, actuators and sensors, in the posture that it has now. The
copy is placed beside the original one, and the names of what it has end in a number: `box_2`, `joint1_2`, ...

**Add > Sensor** adds an IMU, a force/torque sensor, a touch sensor, a rangefinder or a camera, as the
[scene builder](#sensors) does, and they are placed and moved to another body in the same way. The Properties panel shows
what a sensor measures (right click: plot it). A camera added in the world sees what the 3D view shows; **Align with the
view** does the same later, and its field of view can be changed. The program reads them by their names, e.g., with
`get_wrench()` or `start_camera()`.

**Add > Light** adds a spot light (a cone, as a lamp) or a directional one (as the sun). In the world, it shines down on what
the 3D view looks at; on a body, along its x axis and without shadows, since the body would cover it. Place it as the
others, with its direction instead of a rotation, or with **Align with the view**. The Properties panel also turns it on and
off, and changes its type, its color, the angle of its cone and whether it casts shadows. A light of the model without a name
needs one to be changed: the panel gives it. MuJoCo draws at most 8 lights, with the headlight.

What was added in the window can be deleted (Del) and changed, but not what the program or the model has, since the program
can be using it. Each of these changes recompiles the scene as
`edit_scene()` does, so with large meshes the simulation stops for some tenths of a second. They are lost when the
program ends, unless they are saved in a file (see [Editor](#editor)).

**Undo** (Ctrl+Z) and **Redo** (Ctrl+Shift+Z or Ctrl+Y), in the Edit menu, are for the changes of the scene made in the
window: what was added, duplicated, deleted, renamed or moved to another body, and the new poses and properties. The simulation goes on, and
what was deleted comes back as it was. They do not undo the motion of the simulation, nor the joints and the free bodies
that were moved by hand after it started. When the program changes the scene (`edit_scene()`), the previous changes can
no longer be undone.

The **Trails** of the Properties panel draw the line that the selected body, or one of its sites (e.g., an end effector),
leaves as it moves, with the color, the width and the length that you choose. They are only of the GUI: the program does
not see them, and they are removed with their body. **Visualization > Trajectories** lists all the lines, also the
[trajectories](#trajectories) of the program, to hide them or to start the trails again.

For exact values, the **Pose** fields of the Properties panel set the position (m) and the rotation of those bodies,
as in Blender, CoppeliaSim and Omniverse: drag a value, or double-click it to type one. The rotation is shown as Euler
XYZ angles in degrees (about the world X, then Y, then Z axes: roll, pitch and yaw, as Blender's and Omniverse's
default) or as a quaternion. The **Joints** panel has a slider per hinge and slide joint, within its limits: it moves
the joint as `set_joint_positions()` does, holds it there while dragged, and then its actuator (and the program) move
it again.

Play/pause, step and reset (also with Space, Right and Backspace) act as `start_simulation()`/`stop_simulation()`,
`trigger_next_simulation_step()` and `reset_simulation()`: they run in the main thread, in `should_close_window()`.
In a program that steps the simulation itself with `trigger_next_simulation_step()`, the program is the clock: play and
step are disabled in the GUI (playing would make the program's next step throw), and the status bar shows "Stepped by
the program". Reset, selection, the gizmos and Ctrl + drag still work. They are enabled again if the program calls
`start_simulation()`.

The GUI is off by default, and has no effect in headless mode. `DQ_MujocoInterface::is_gui_available()` is `false`
if the library was built with `-DDQ_MUJOCO_BUILD_GUI=OFF`; `set_gui_enabled(true)` then throws. The API is the same
in both builds.

### Editor

`mujoco_editor` is the same window as a program, to edit models. It is installed with the library:

```shell
mujoco_editor model.xml   # or without a file, to start with a new scene
```

The simulation is paused, so the model is edited as it starts. Add what you need (see [GUI](#gui)), place it with the
gizmo or in the Properties panel, and save it with **File > Save** (Ctrl+S). The first time, it asks for the name of a new
file, so that the original is not replaced by accident. Play the simulation to try the model, and reset it to go on.

In the editor, the sites, cameras and lights of the model can also be changed, moved to another body and deleted, and the bodies of
the world (e.g., an object or a whole robot) renamed and deleted. The shape, the mass, etc. can be changed only in objects with
one geometry, without joints other than a free one. The **File** menu can also open another model or make a
new scene, and the window asks before it loses changes that are not saved.

Your own programs with the GUI have **File > Save** too, e.g., to place a site by hand while the robot moves, and keep it.
`mi.save_model("scene.xml")` does the same from the code, and `mi.set_editor_enabled(true)` makes the window an editor.

- The meshes and textures are copied next to the saved file, in the folder `assets`, except those that are already in
  its folder. The folder can be moved to another computer.
- What is saved is the model as it starts, not its state: the positions of the joints are not saved, nor are the poses
  that the program gave to bodies and sites.
- It is written again by MuJoCo: the simulation is the same, but the comments, the format and the `<include>` files of
  the original are not kept.

### Plots

The **Plots** panel of the GUI draws signals against the simulation time. Add the values of your program with `plot()`,
e.g., in the control loop. Each name has its own plot, which appears with its first value:

```cpp
mi.plot("error", vec8(x - xd).norm());   // a number
mi.plot("q_dot", q_dot);                 // a vector: a line per element
```

To plot the position, the velocity or the actuator force of a joint, right-click it in the **Joints** panel, and to plot
a sensor, in the **Sensors** panel (or use the **Add** button). They are sampled at every simulation step. The position and
the velocity are drawn with their command, if the actuator has one, and the red lines are the limits.

Place the mouse over a plot to read the values. **Freeze** stops the plots, not the simulation, to move and zoom them with
the mouse. **Save CSV** saves the values of the times shown in the folder `captures` of the working directory.

The plots keep the last 60 s. `reset_simulation()` empties them, and `load_model()` removes them. Without the GUI,
`plot()` does nothing, so the same program works in headless mode.

### Screenshots and videos

```cpp
using CAPTURE_AREA = DQ_MujocoInterface::CAPTURE_AREA;

mi.save_screenshot("robot.png");                                 // the whole window
mi.save_screenshot("robot.png", CAPTURE_AREA::VIEW_3D);          // without the panels and the gizmos

mi.start_recording("robot.mp4");                                 // 30 frames per second
mi.start_recording("robot.gif", 20, CAPTURE_AREA::VIEW_3D);      // or a GIF, at most 960 pixels wide
// ... the control loop ...
mi.stop_recording();
```

In the GUI, the buttons next to reset save a screenshot (F12) and start and stop a video (F10). The **Capture** menu can
also record a GIF, and leave out the panels. The files are saved in the folder `captures` of the working directory, with
the name of the model and the time.

Videos need [ffmpeg](https://ffmpeg.org), which compresses them in another process, so the simulation does not wait for
it. A video plays at the speed of the window, also while the simulation is paused. If the computer cannot keep up,
the video has fewer images, but its speed is right. A GIF has only 256 colors, taken from its first image: record an MP4 if
other colors appear later.

The images are read as they are drawn, not from the screen: other windows are not seen, and macOS asks for no permission.
There is no window to record in headless mode: use the [cameras](#cameras) there.

### Joint commands and actuators

The `set_joint_target_*` methods write to the MuJoCo actuator (`d->ctrl`) attached to each joint, so their meaning
depends on the actuator defined in the XML:

| Method | Expected actuator |
|---|---|
| `set_joint_target_positions` | `<position>` (as in the example manipulator), or `<general>` with an affine bias |
| `set_joint_target_velocities` | `<velocity>` |
| `set_joint_target_forces` | `<motor>` |

`set_joint_positions` is different: it teleports the joints by writing `qpos` directly, bypassing the dynamics. Use it
for initialization and resets, not for control.

### Dynamics of the joints

```cpp
const MatrixXd M = mi.get_mass_matrix(joints);           // M(q)
const VectorXd h = mi.get_joint_bias_forces(joints);     // C(q, q_dot)*q_dot + g(q)
const VectorXd g = mi.get_joint_gravity_forces(joints);  // g(q)
```

They are the terms of `M(q)*q_dot_dot + h(q, q_dot) = tau`, computed by MuJoCo for the current state: use them to compare
with your own dynamic model, or in a controller. For example, with `<motor>` actuators, `tau = M*u + h` gives the joints the
accelerations `u`.

- `M` includes the `armature` of the joints in the XML model (the inertia of the rotors), which adds to its diagonal.
- `h` does not include the damping, the friction and the springs of the joints, nor the contacts: they are part of `tau`.
- The rows and columns are those of the given joints, in the same order. For a floating base, those of the base are not
  included.

### Sites

`get_site_pose` and `set_site_pose` work with [sites](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-site),
which are frames with no physics. They are useful as end-effector frames or as visual targets. `set_site_pose` stores
the pose relative to the site's parent body: a site in the `worldbody` stays fixed in the world, and a site on a robot
link moves with that link. The generic manipulator of the robots library
([`generic_manipulator.xml`](robots/models/generic_manipulator/generic_manipulator.xml)) has both kinds:

```xml
<worldbody>
  <!-- a free-standing visual target -->
  <site name="target" type="sphere" size="0.03" rgba="1 0 0 0.5" pos="0.4 0 0.4"/>
  ...
      <body name="link6" pos="0 0 0.10">
        <!-- a frame attached to the last link -->
        <site name="end_effector" pos="0 0 0.06" size="0.01"/>
```

Site frames are drawn in the viewer by default; hide them with `set_site_frame_view(false)`.

### Sensors

MuJoCo computes the [sensors](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor) of a model at every
step. Any sensor can be read by its name, and the common ones, as DQ Robotics types, by their site (like a real
sensor, mounted somewhere), whatever the names of their MuJoCo sensors. Like the other getters, they read the
latest step, also while the simulation runs.

```cpp
VectorXd v = mi.get_sensor_data("hinge_angle");               // any sensor, by name (get_sensor_names())
DQ r      = mi.get_imu_orientation("dog_imu");                // unit quaternion (framequat), in the world
DQ w      = mi.get_imu_angular_velocity("dog_imu");           // pure quaternion (gyro), in the IMU frame
DQ a      = mi.get_imu_linear_acceleration("dog_imu");        // pure quaternion (accelerometer), in the IMU frame
DQ wrench = mi.get_wrench("wrist");                           // f + E_*tau (force and torque sensors)
double f  = mi.get_touch("FL_touch");                         // normal force, in N (touch)
double d  = mi.get_range("height");                           // distance along the z axis of the site, in m, or -1
```

| Sensor | Measures | Conventions |
|---|---|---|
| IMU | orientation, angular velocity, linear acceleration | The acceleration includes gravity, as a real accelerometer: at rest it is 9.81 m/s² upwards, in free fall zero. MuJoCo does not compute accelerations of bodies welded to the world: mount IMUs on bodies that move |
| Force/torque | the wrench that the parent body exerts on the body of the site | In the frame of the site, about its origin: a sensor at a wrist measures the weight of what hangs from it, upwards |
| Touch | the normal force of the contacts inside the volume of the site | Only the contacts of the geometries of the body of the site |
| Rangefinder | the distance to the first geometry along the z axis of the site | -1 if there is none. It does not see the geometries of its own body |

The scene builder adds them, on any body of the scene (e.g., of a robot, with its prefixed name) or in the world,
also while the simulation runs (`edit_scene()`). Each one is a site, named as the sensor, with its MuJoCo sensors
(named after it, e.g., `wrist_force` and `wrist_torque`):

```cpp
scene.add_imu("trunk_imu", DQ(1), "dog_trunk");                                // pose relative to the body
scene.add_force_torque_sensor("wrist", DQ(1), "arm_link6");                    // on the measured body
scene.add_touch_sensor("FL_touch", 1 + 0.5*E_*(-0.15*k_), {0.04, 0.04, 0.04}, "dog_FL_calf");  // a box
scene.add_rangefinder("height", x_down, "dog_trunk");                          // along its z axis
scene.remove("trunk_imu");                                                     // with its MuJoCo sensors
```

Robots can have sensors in their models: the IMU of a robot is in `imu_site` of its description (e.g., the generic
quadruped has one, prefixed by `add_robot()`: `"dog_imu"`).

### Cameras

Cameras (MuJoCo [`<camera>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera) elements, or added
with the scene builder) are rendered offscreen by a camera thread, each at its own rate, while the simulation runs or
not, in WINDOW and HEADLESS mode:

```cpp
scene.add_camera("head", DQ_MujocoSceneBuilder::look_at(0.2*i_ + 0.05*k_, 1.0*i_), "dog_trunk",
                 60, 640, 480);                              // pose, parent body, fovy (degrees), resolution
...
mi.start_camera("head", 30.0, true);                         // 30 images per second, with depth
DQ_MujocoInterface::CameraImage image = mi.get_camera_image("head");
// image.width, image.height
// image.rgb:   3*width*height bytes (R, G, B), rows from top to bottom
// image.depth: width*height distances in meters along the optical axis (if started with depth)
// image.time:  simulation time of the state in the image
// image.count: images rendered so far (read the image again when it changes)
mi.stop_camera("head");
```

With the GUI, a floating window shows what a camera sees, as a vision sensor in CoppeliaSim:

```cpp
mi.set_gui_enabled(true);
mi.load_model(scene.build());
mi.set_camera_window("head", true);  // or in the GUI: View > Camera windows, or the Properties of the body
```

It shows the colors or the depth (white: near, black: far; place the mouse over a point to see its distance), and it can
be moved, resized, docked in a panel and closed. It does not need `start_camera()`: the camera is rendered for the
window while it is open, 30 times per second. If the program started the camera, the window shows the images of the
program, and they are rendered only once.

- **Layout:** the images have the layout of a ROS `sensor_msgs/Image` (encoding `rgb8`, and `32FC1` for the depth), so
  a ROS driver can publish them as they are, stamped with their simulation time, when their count changes.
- **Frame:** a camera looks along the -z axis of its pose, with x to the right of the image and y up (MuJoCo's
  convention). `DQ_MujocoSceneBuilder::look_at(position, target, up)` gives such a pose. The ROS optical frame
  (z forward, x right, y down) is `pose*i_`. The resolution is that of the camera (`add_camera()`, or the `resolution`
  attribute of a `<camera>`), or 640x480 if it has none.
- **Quality:** `CAMERA_QUALITY::FULL` (default) renders as the viewer, with shadows, reflections and the skybox;
  `CAMERA_QUALITY::FAST` renders without them, about 2 times faster on a GPU and 3 times faster with software
  rendering.
- **Performance:** the camera thread holds the physics lock only to copy the state (a few microseconds), so cameras
  do not delay the simulation. On a GPU an image takes about 1 ms (640x480, with depth), almost whatever its
  resolution; with software rendering, tens of milliseconds. If an image is not ready in time, it is skipped (the
  count tells how many were rendered).
- **OpenGL context:** the camera thread has its own: a hidden window in WINDOW mode, and EGL in HEADLESS mode (on a GPU,
  or with Mesa's software rendering; no display needed). HEADLESS cameras need a library built with EGL.
- Start and stop cameras from the main thread; read their images from any thread. Cameras keep running across
  `edit_scene()`, and a camera removed from the scene is stopped. Loading another model stops all the cameras.

### Floating-base robots

Humanoids, quadrupeds and free objects have a floating base: a body with a [free joint](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-freejoint).
A free joint has 7 positions and 6 velocities, so it is not handled by the joint methods (they throw if you pass it).
Instead, address the base by the name of its body, which also works for unnamed free joints (`<freejoint/>`, as in most
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) robots):

```cpp
mi.load_model(GenericQuadrupedRobot::description().model);  // see the robots library below
mi.reset_simulation("home");        // most legged robots need a standing keyframe to start
mi.set_camera_tracking("trunk");    // keep the robot in view

std::vector<std::string> bases = mi.get_floating_base_names();  // {"trunk"}
std::vector<std::string> joints = mi.get_joint_names(true);     // only the hinge/slide joints of the limbs

DQ x_base = mi.get_base_pose("trunk");     // pose of the base in the world
DQ xi_base = mi.get_base_twist("trunk");   // twist of the base in the world frame
VectorXd q = mi.get_joint_positions(joints);
DQ x_foot = mi.get_body_pose("FL_calf");   // any body, e.g., a foot or a hand
```

`x_base` and `q` are the full configuration of the robot: for instance, use `x_base` as the reference frame of the
`DQ_SerialManipulator` of each leg.

`set_base_pose` and `set_base_twist` write the state directly, like `set_joint_positions`. For a robot that moves
through its own actuators and contacts (a legged robot), use them only for initialization, resets or disturbances.
A body without dynamics of its own (e.g., a free-flying object with gravity compensation) can be commanded with a
twist in every step, as in the [`twist_open_loop`](examples/twist_open_loop.cpp) example.

#### Reference frame of the twist

`get_base_twist` and `set_base_twist` take an optional `DQ_MujocoInterface::REFERENCE_FRAME` that sets the frame of
the twist. 

```cpp
using RF = DQ_MujocoInterface::REFERENCE_FRAME;
const DQ x = mi.get_base_pose("box");
const DQ p = x.translation();

// velocities -> twist
mi.set_base_twist("box", w + E_*(p_dot + cross(p, w)));                  // w, p_dot in the world frame
mi.set_base_twist("box", w_body + E_*p_dot_body, RF::BODY_FRAME);        // w_body, p_dot_body in the body frame

// twist -> velocities
const DQ xi = mi.get_base_twist("box");                                  // same as RF::WORLD_FRAME
const DQ w_measured = xi.P();
const DQ p_dot_measured = xi.D() - cross(p, w_measured);

const DQ xi_body = mi.get_base_twist("box", RF::BODY_FRAME);             // equals Ad(conj(x), xi)
const DQ w_body_measured = xi_body.P();
const DQ p_dot_body_measured = xi_body.D();
```

MuJoCo stores the velocity of a free joint (`qvel`) in a third, mixed form: the linear velocity of the body origin in
the world frame, followed by the angular velocity in the body frame. The interface converts it, so you never need to
handle `qvel` directly.

### Robots library

The generic robots library holds generic robot models (built from primitive shapes), embedded in the library: you load
a robot by including its header, with no model files to ship or find at runtime. Each robot provides a
`DQ_MujocoRobotDescription`, with the model and the names needed to use it, so that they are not hardcoded:

```cmake
target_link_libraries(${YOUR_LIBRARY} PRIVATE dqrobotics_extensions::interface-mujoco-generic-robots)
```

```cpp
#include <dqrobotics_extensions/interfaces/mujoco/robots/GenericQuadrupedRobot.h>

const DQ_MujocoRobotDescription robot = GenericQuadrupedRobot::description();
mi.load_model(robot.model);                                     // from memory
mi.reset_simulation(robot.home_keyframe);                       // "home"
VectorXd q = mi.get_joint_positions(robot.joint_names);         // FL_hip, FL_knee, ...
DQ x_base = mi.get_base_pose(robot.floating_base);              // "trunk"
DQ x_foot = mi.get_site_pose(robot.end_effector_sites.at(0));   // "FL_foot"
```

| Robot | Header | Description |
|---|---|---|
| `GenericManipulatorRobot` | [`GenericManipulatorRobot.h`](robots/include/dqrobotics_extensions/interfaces/mujoco/robots/GenericManipulatorRobot.h) | 6-DoF arm built from primitive shapes, with position actuators; fixed base, end effector `end_effector`, keyframe `home`. Also has a free-standing `target` site in the world. `kinematics()` returns its `DQ_SerialManipulatorDH` |
| `GenericQuadrupedRobot` | [`GenericQuadrupedRobot.h`](robots/include/dqrobotics_extensions/interfaces/mujoco/robots/GenericQuadrupedRobot.h) | Quadruped with 2 joints per leg, built from primitive shapes; floating base `trunk`, feet `FL_foot`, `FR_foot`, `RL_foot`, `RR_foot`, keyframe `home`. `kinematics()` returns one `DQ_SerialManipulatorDH` per leg, in the trunk frame |
| `GenericHumanoidRobot` | [`GenericHumanoidRobot.h`](robots/include/dqrobotics_extensions/interfaces/mujoco/robots/GenericHumanoidRobot.h) | Humanoid with 29 joints: the bodies, joints, inertias, motors and sensors (and their names) are those of the Unitree G1, with generic shapes; floating base `pelvis`, end effectors `left_foot`, `right_foot`, `left_hand`, `right_hand`, keyframe `home`. It is driven by torques, so it needs a controller to stand (e.g., `set_joint_motor_commands`). `kinematics()` returns one `DQ_SerialManipulatorDH` per leg, in the pelvis frame, and one per arm, in the frame of `torso_link` |
| `GenericDifferentialRobot` | [`GenericDifferentialRobot.h`](robots/include/dqrobotics_extensions/interfaces/mujoco/robots/GenericDifferentialRobot.h) | Mobile base with two wheels and two casters, built from primitive shapes, with velocity actuators; floating base `base` (its frame is on the ground, between the wheels), site `mount` on its top (e.g., for an arm), keyframe `home`, an IMU (`imu`) and a distance sensor that looks forward (`rangefinder`). `kinematics()` returns its `DQ_DifferentialDriveRobot` |

Robots can also provide their DQ Robotics kinematic model, which matches the MuJoCo model (a test checks that
`fkm(q)` equals the pose of the end-effector site), so a controller and the simulation share the same geometry:

```cpp
DQ_SerialManipulatorDH arm = GenericManipulatorRobot::kinematics();
VectorXd q = mi.get_joint_positions(robot.joint_names);  // same joint order
DQ x = arm.fkm(q);                                       // = mi.get_site_pose("end_effector")
MatrixXd J = arm.pose_jacobian(q);
```

For a floating-base robot, the limbs are expressed in the frame of the floating base, so the world pose is the base
pose times the limb pose. `GenericQuadrupedRobot::kinematics()` returns the legs in the order of
`end_effector_sites` (FL, FR, RL, RR); leg `i` has the joints `joint_names[2i]` (hip) and `joint_names[2i+1]` (knee):

```cpp
std::vector<DQ_SerialManipulatorDH> legs = GenericQuadrupedRobot::kinematics();
const DQ x_trunk = mi.get_base_pose(robot.floating_base);
const VectorXd q_FL = mi.get_joint_positions({robot.joint_names.at(0), robot.joint_names.at(1)});

DQ x_foot = x_trunk*legs.at(0).fkm(q_FL);                       // = mi.get_site_pose("FL_foot")
```

`GenericDifferentialRobot::kinematics()` relates the velocities of the wheels (right and left, as in `joint_names`) to
the velocity of the base:

```cpp
#include <dqrobotics/utils/DQ_LinearAlgebra.h>  // pinv()

const DQ_MujocoRobotDescription robot = GenericDifferentialRobot::description();
DQ_DifferentialDriveRobot base = GenericDifferentialRobot::kinematics();
const MatrixXd J = base.constraint_jacobian(0);                 // from the wheels to (x, y, phi), in the base frame
const VectorXd velocity = (VectorXd(3) << 0.3, 0, 0.5).finished();  // 0.3 m/s forward, turning at 0.5 rad/s
mi.set_joint_target_velocities(robot.joint_names, pinv(J)*velocity);
```

The model assumes that the wheels do not slip, and in the simulation they slip a little, as in a real robot: read the
pose of the base with `get_base_pose()`. The [`mobile_manipulator`](examples/mobile_manipulator.cpp) example mounts an
arm on it and moves both with a single controller.

The models live in [`robots/models`](robots/models). At build time, `dq_mujoco_embed_model()`
([`cmake/DQMujocoEmbedModel.cmake`](cmake/DQMujocoEmbedModel.cmake)) turns each model directory (the XML and its
meshes, textures and `<include>` files) into a C++ function that returns a `DQ_MujocoModel`. Steps to add a robot are
in [`robots/CMakeLists.txt`](robots/CMakeLists.txt). Configure with `-DDQ_MUJOCO_BUILD_ROBOTS=OFF` to skip the library.

**Models of real robots** (e.g., the Unitree B1 and Z1, with their meshes) are in
[cpp-interface-mujoco-robots](https://github.com/juanjqo/cpp-interface-mujoco-robots): a package built on this one, with
the same kind of classes (description and kinematics) and the models next to them.

**Your own models** can be embedded the same way: the installed package provides `dq_mujoco_embed_model()`.

```cmake
find_package(dqrobotics-interface-mujoco REQUIRED)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE dqrobotics_extensions::interface-mujoco)
dq_mujoco_embed_model(my_app
    FUNCTION  my_robot                                  # DQ_robotics_extensions::embedded_models::my_robot()
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/my_robot
    MAIN      my_robot.xml
    ASSETS    meshes/link1.stl meshes/link2.stl         # relative to DIRECTORY, as MuJoCo resolves them
)
```

```cpp
namespace DQ_robotics_extensions::embedded_models { DQ_MujocoModel my_robot(); }
mi.load_model(DQ_robotics_extensions::embedded_models::my_robot());
```

### Scene builder

`DQ_MujocoSceneBuilder` builds a scene in code. Everything is posed with unit dual quaternions, and `build()` returns
a `DQ_MujocoModel` for `load_model()` (its `xml` can also be saved to a file):

```cpp
#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h>
using BODY = DQ_MujocoSceneBuilder::BODY;

DQ_MujocoSceneBuilder scene("pick and place");
scene.set_timestep(0.002);                                     // physics options belong to the scene
scene.add_floor();
scene.add_light("sun", 3*k_, -1.0*k_, true);                   // position, direction, directional
scene.add_box("table", x_table, {0.25, 0.25, 0.2});            // FIXED: welded to the world
scene.add_sphere("ball", x_ball, 0.04, BODY::FREE, {1, 0, 0, 1}, 0.1);  // FREE: a floating base
scene.add_box("pusher", x_pusher, {0.05, 0.05, 0.05}, BODY::KINEMATIC);  // moved by the program
scene.add_site("target", x_target);                            // movable with set_site_pose()

auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", x_arm);
auto dog = scene.add_robot(GenericQuadrupedRobot::description(), "dog_", x_dog);
// arm.joint_names = {"arm_joint1", ...}, dog.floating_base = "dog_trunk", ...

mi.load_model(scene.build());
mi.reset_simulation("home");   // every robot at its home configuration, where it was placed
```

- **Robots** are added with a prefix (not empty) for all their names, so a robot can be added several times. `add_robot()`
  returns the description of the placed robot (prefixed names). Only the robot itself is added: the floor, lights and
  sky of its model are not, nor its unused materials and textures, and the physics options are those of the scene.
- **Robots from files:** `add_robot_from_file()` adds a robot from an MJCF file, e.g., of
  [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), with its meshes and textures:
  ```cpp
  auto left  = scene.add_robot_from_file("universal_robots_ur5e/ur5e.xml", "left_",  x_left);
  auto right = scene.add_robot_from_file("universal_robots_ur5e/ur5e.xml", "right_", x_right);
  // left.joint_names = {"left_shoulder_pan_joint", ...}, the joints with an actuator, in the order of the actuators
  ```
  - The description has what the file tells: the joints (those of a gripper among them), the floating base, and the "home"
    keyframe, if the file has one. The kinematics for DQ Robotics is not in the file: create it as for any other robot.
  - If more bodies are attached to the world of the file (e.g., an object, or another robot), choose the robot with the
    last argument: `scene.add_robot_from_file("aloha/aloha.xml", "left_", x, "", "left/base_link")`.
  - What is directly in the world of the file is not added, nor the sensors and the contact pairs that use it. Prefer the
    file of the robot (`ur5e.xml`) to that of its scene (`scene.xml`).
  - The physics options of the file are not used: MuJoCo prints a warning when they differ from those of the scene.
  - URDF files are not accepted. Convert them to MJCF first.
- **Mounting a robot on another one:** pass a body of the scene as the parent, e.g., an arm on the back of a
  quadruped. The pose is then relative to that body, which carries the robot:
  ```cpp
  auto dog = scene.add_robot(GenericQuadrupedRobot::description(), "dog_");
  auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", x_mount, dog.floating_base);
  ```
  Only robots without a floating base can be mounted, since MuJoCo only allows free joints in bodies attached to
  the world. The reference frame of the arm's kinematics moves with the body:
  `get_base_pose(dog.floating_base)*x_mount*kinematics.get_reference_frame()`. Removing the quadruped removes the
  arm with it.
- **The "home" keyframe** of the scene has each robot at its own home keyframe, moved to where it was placed (MuJoCo
  does not move the keyframes of attached floating-base robots), and every other element at its initial pose.
- **How objects move:**

  | `BODY` | Moved by | Use |
  |---|---|---|
  | `FIXED` (default) | Nothing: welded to the world, or to the body that carries it | Tables, walls, tools |
  | `KINEMATIC` | Your program, with `mi.set_body_pose(name, x)` (about 2 µs, also while running) | Moving obstacles, platforms, targets that collide |
  | `FREE` | The physics: it falls, collides and can be pushed | Objects to push, grasp or throw (floating bases: `get_base_pose`, `set_base_twist`, ...) |

  Kinematic objects are MuJoCo mocap bodies: gravity and contacts do not move them, but they push `FREE` objects and
  robots. MuJoCo treats them as having zero velocity in the contacts, so an object resting on a moving kinematic
  platform slides instead of being carried by friction.
- **Objects on other bodies:** pass a body of the scene as the parent, e.g., a tool on the last link of an arm, or the
  walls of a bin. The pose is then relative to that body, and the object, which must be `FIXED`, moves with it as a
  single rigid body, with its mass:
  ```cpp
  scene.add_cylinder("tool", x_tool, 0.01, 0.05, BODY::FIXED, gray, 0.1, "arm_link6");

  scene.add_box("bin", x_bin, {0.1, 0.1, 0.005}, BODY::FREE, gray, 0.2);
  scene.add_box("bin_left",  x_left,  {0.1, 0.005, 0.05}, BODY::FIXED, gray, 0.1, "bin");
  scene.add_box("bin_right", x_right, {0.1, 0.005, 0.05}, BODY::FIXED, gray, 0.1, "bin");
  ```
  Objects on the same body do not collide with each other. Removing the body removes them.
- **Meshes:** `add_mesh()` adds an object from an STL (binary), OBJ or MSH file. The scale turns the units of the file into
  meters:
  ```cpp
  scene.add_mesh("mug", x_mug, "mug.stl", BODY::FREE, {0.9, 0.9, 0.9, 1}, 0.3, 0.001);  // mass (kg), scale (from mm)
  ```
  The file is read at that moment and stored in the scene. Its colors and textures are not used. MuJoCo uses the convex
  hull of the mesh in the contacts, so a mug collides as if it were full. For a hollow object, disable the collisions of
  the mesh and put simple objects on it:
  ```cpp
  scene.set_collisions("mug", false);
  scene.add_box("mug_bottom", x_bottom, {0.03, 0.03, 0.002}, BODY::FIXED, {1, 1, 1, 0}, 0.0, "mug");  // invisible; the same for its walls
  ```
- **Planes:** `add_plane()` adds, e.g., a wall or a slope, `FIXED` or `KINEMATIC`. Its normal is the z axis of its pose,
  and it is solid behind. In MuJoCo the contacts of a plane are always infinite: its half sizes only change how it is
  drawn. For a surface that ends, e.g., a ramp, use a thin box.
- **Terrains:** `add_terrain()` adds an uneven terrain from a matrix with its heights, in meters, on a grid centered at its
  pose. `heights(i, j)` is that of the point `i` along x and `j` along y:
  ```cpp
  MatrixXd heights(81, 81);                      // 4x4 m, with a point every 5 cm
  for (int i = 0; i < 81; i++)
      for (int j = 0; j < 81; j++)
          heights(i, j) = 0.05*sin(0.05*i*M_PI)*sin(0.05*j*M_PI);
  scene.add_terrain("terrain", DQ(1), heights, 0.05);  // resolution (m)
  ```
  It is `FIXED`, and its surface is made of triangles between the points. Use it instead of the floor, or place it above.
  For ramps and stairs, boxes are simpler and faster. `get_distance()` does not support terrains.
- **Welds:** `add_weld()` adds a weld between two bodies, or between a body and the `"world"`, which the program turns on
  and off, e.g., to grasp an object without depending on the friction:
  ```cpp
  scene.add_weld("grasp", "arm_link6", "crate");  // disabled at first, and after a reset
  ...
  mi.set_weld_enabled("grasp", true);             // the arm holds the crate as it is now, also at a distance
  mi.set_weld_enabled("grasp", false);            // and releases it
  ```
  It is a bit soft, as all the constraints of MuJoCo: an object can move about 1 mm when the arm accelerates. The object
  does not become part of the robot: `get_center_of_mass()` and `get_joint_gravity_forces()` do not include it.
- **Friction:** `scene.set_friction("crate", 0.05)` sets the sliding friction of the contacts of an object, a body of a
  robot or the floor (default: 1). It is used whatever the friction of the other body: by default MuJoCo uses the greatest
  of both, so a slippery object would not slide on a normal floor. If both were set with it, the greatest is used.
- **Kinematics** of a placed robot: move its reference frame to where it was placed,
  `kinematics.set_reference_frame(x_arm*kinematics.get_reference_frame())`.
- **Robots with meshes and textures** (e.g., those of cpp-interface-mujoco-robots) must have their files in the
  assets of their model (`add_robot_from_file()` reads them). The scene keeps them, and those of `add_mesh()` and
  `add_terrain()`, under `robot_assets/`, with the hash of their content in the name, so a file used several times is
  stored once. `build()` returns them in its `assets`: to save the scene, write the `xml` and each asset at its path,
  relative to the XML file.

#### Editing a scene while it runs

`edit_scene()` edits the loaded scene with the same methods, also while the simulation runs in real time. The state is
kept: the scene changes without a reset, and new objects and robots start at their home configuration.

```cpp
mi.start_simulation();
...
mi.edit_scene([&](DQ_MujocoSceneBuilder& scene) {
    scene.add_sphere("ball_2", x, 0.04, BODY::FREE);
    scene.remove("ball_1");                                     // objects, sites, lights, the floor
    scene.add_robot(GenericManipulatorRobot::description(), "arm2_", x_arm2);
});
mi.edit_scene([](DQ_MujocoSceneBuilder& scene) { scene.remove("arm2_base"); });  // a robot, by its root body
```

- It works with any loaded model (from a file, from memory, or built), and keeps its "home" keyframe up to date.
- Edits are checked before they are applied: if one makes the scene invalid (e.g., a name already in use), or the
  function throws, the scene is left unchanged and the exception is rethrown.
- An edit recompiles the whole scene: about 10 ms with the scenes made of primitive shapes, but much longer with large
  meshes (e.g., about 260 ms to add a Unitree Z1 of cpp-interface-mujoco-robots to a running scene, and about 190 ms to
  add a ball to a scene with three of them). A real-time simulation keeps running: it waits while the model is recompiled (most of that time) and then
  catches up. The commands, the site poses set with `set_site_pose()`, the camera and the reference frames are kept.
- Something that was removed can be added again with the same name or prefix, also in the same edit. It is new: it starts
  at its home configuration, without the commands and harnesses of the old one.
- Call it from the main thread.

> **Recommendation:** build the scene before starting the control loop, and do not edit it while the loop runs.
> Editing on the go is possible, but each edit stalls the simulation while the model is recompiled (longer with
> meshes), and the controller sees a pause and a jump. Use edits for setup steps, and between experiments. To move
> objects during the loop, use `KINEMATIC` bodies with `set_body_pose()`, which take microseconds.

### Models in memory

`load_model` also accepts a `DQ_MujocoModel`: the XML text plus the files it refers to, keyed by their path relative
to the XML as MuJoCo resolves it (including `<compiler meshdir>`). Nothing is read from disk, so models can also be
generated or modified at runtime:

```cpp
DQ_MujocoModel model;
model.name = "robot.xml";
model.xml = R"(<mujoco>
                 <compiler meshdir="meshes"/>
                 <asset><mesh file="link.obj"/></asset>
                 ...
               </mujoco>)";
model.assets["meshes/link.obj"] = link_obj_bytes;  // std::vector<unsigned char>
mi.load_model(model);
```

### Reference frames

To plot a frame (a desired pose, a target, an intermediate frame of your kinematics, ...) you don't need a site in
the XML: create it at runtime. Reference frames are only drawn, so they don't affect the simulation.

```cpp
//                     name         axis length  axis width  opacity  label
mi.add_reference_frame("x_desired", 0.2,         0.009,      0.5);   // created at the world origin
mi.add_reference_frame("x");                                         // defaults: 0.1, 0.005, 1.0, true

while (!mi.should_close_window())
{
    mi.set_reference_frame_pose("x_desired", x_desired);             // any unit dual quaternion
    mi.set_reference_frame_pose("x", mi.get_site_pose("end_effector"));
    ...
}

mi.remove_reference_frame("x_desired");
```

The axes are drawn as arrows (x red, y green, z blue) with the name as a label at the origin. Use the opacity to tell
frames apart, e.g., a semi-transparent desired pose and an opaque measured pose. In headless mode the frames are stored
but not drawn.

### Trajectories

Draw a path that you know (e.g., the desired one), or the trail that a body, a site or a reference frame leaves as it
moves. As the reference frames, they are only drawn in the window.

```cpp
using TRAIL_SOURCE = DQ_MujocoInterface::TRAIL_SOURCE;

mi.add_trajectory("path", points);                               // std::vector<DQ>, positions in the world
mi.add_trajectory("plan", other_points, {1, 0, 0, 0.5}, 2.0);    // red, half transparent, 2 pixels wide

// name, what it follows, what that is, max points (default: 500), min distance (default: 0.002 m)
mi.add_trail_trajectory("x_trail", "end_effector", TRAIL_SOURCE::SITE);
mi.add_trail_trajectory("d_trail", "x_desired", TRAIL_SOURCE::REFERENCE_FRAME, 2000, 0.005);

mi.clear_trajectory("x_trail");                                  // the trail starts again
mi.remove_trajectory("path");
```

A trail adds a point when what it follows has moved the minimum distance, and keeps the last `max_points`: when it is
full, the oldest point is removed before a new one is added. With the defaults, it shows about the last meter of the
motion. `reset_simulation()` clears the trails. The color (red, green, blue, opacity) and the line width (in pixels) are
the last two arguments of both functions.

### Center of mass

```cpp
//                     body      radius  opacity  ground projection  radius of its disc
mi.add_center_of_mass("pelvis",  0.05,   0.6,     true,              0.03);  // the defaults
DQ p = mi.get_center_of_mass("pelvis");  // in the world, a pure quaternion
mi.remove_center_of_mass("pelvis");
```

It is the center of mass of the body and everything attached below it: the floating base gives the whole robot, and the
first link of an arm, the arm. MuJoCo computes it from the masses of the model; an object that the robot holds is not
included, unless it is attached to it in the model.

It is drawn as a semi-transparent sphere with a chess pattern. As it is usually inside the robot, it is also seen
through it, fainter. The projection is a vertical line to the first surface below that is not of the robot (or z = 0, if
there is none), with a disc where it lands. Without its radius, the disc is 0.6 times as big as the sphere.
`set_center_of_mass_view(true)`, or "Center of Mass" in the GUI, shows those of all the robots.

### Contacts

```cpp
for (const DQ_MujocoInterface::Contact& c : mi.get_contacts("arm_link6"))
    std::cout << c.body << " touches " << c.other_body << " at " << c.point << " with " << c.force << std::endl;
```

They are the contact points of a body and everything attached below it: the last link of an arm gives those of its hand,
and the base, those of the whole robot. Each one has:

| | |
|---|---|
| `body`, `other_body` | The body that is touched, and the one that touches it (`"world"` for the floor) |
| `point` | Where, in the world (a pure quaternion, as the next two) |
| `normal` | Unit vector, from `other_body` towards `body` |
| `force` | Force of `other_body` on `body`, with the friction (N) |
| `distance` | Between their surfaces (m), negative if one is inside the other |

There can be several between the same two bodies, e.g., one at each corner of a box: the total force is their sum. For
example, to grasp a crate (see [welds](#scene-builder)) only if the arm touches it:

```cpp
for (const auto& c : mi.get_contacts("arm_link6"))
    if (c.other_body == "crate")
        mi.set_weld_enabled("grasp", true);
```

They are those of the last step: while the simulation runs, a program that reads them at a lower rate can miss a short
one.

### Distances

```cpp
const DQ_MujocoInterface::Distance d = mi.get_distance("arm_base", "table");
std::cout << d.body << " is at " << d.distance << " m from " << d.other_body << std::endl;
DQ to_the_table = d.other_point - d.point;  // the closest points, in the world (pure quaternions)
```

It is the shortest distance between two bodies, e.g., to avoid a collision before there is a contact. Each one includes
everything attached below it: the base is the whole robot. `body` and `other_body` tell which links are the closest
ones. If a body is attached below the other, the upper one counts alone, e.g., two links of an arm, or a robot and the
`"world"`, which is the floor.

The distance is negative if one is inside the other: it is the depth, and moving the first one by `other_point - point`
separates them. Only the geometries that can collide count, and a mesh is its convex hull. Height fields and SDFs are
not supported.

### Support polygon

```cpp
//                      body      opacity of the area
mi.add_support_polygon("pelvis",  0.35);  // the default
std::vector<DQ> vertices = mi.get_support_polygon("pelvis");  // in the world, counterclockwise from above
double margin = mi.get_stability_margin("pelvis");  // in meters, negative outside the polygon
mi.remove_support_polygon("pelvis");
```

It is the convex hull, seen from above, of the contacts of the robot with its environment. MuJoCo computes them, so
there is nothing to configure, and it works with any number of legs. It is a line if the support is on two points
(e.g., the trot of a quadruped), and empty in the air. It is drawn on the ground, green if the center of mass is above
it and red otherwise.

Only the contacts that hold the robot from below count (e.g., not a hand on a wall), and only the feet that carry at
least 1% of the weight, so that the polygon does not flicker when a foot grazes the ground.

`get_stability_margin()` is the horizontal distance from the center of mass to the border of the polygon. It is a
static criterion: it tells if the robot is balanced when it is still or moves slowly, but a robot that walks fast can
have a negative margin without falling. On stairs and steep slopes it is an approximation. In the air it is
`-infinity`.

`set_support_polygon_view(true)`, or "Support Polygon" in the GUI, shows those of all the robots with a floating base.

## API

| Method | Description |
|---|---|
| `DQ_MujocoInterface(rendering, title, width, height)` | All arguments are optional (default: a 1280x920 window titled with the model name and the version of the library) |
| `load_model(xml)` | Load an MJCF file and open the viewer window (unless headless). Can be called again to switch models |
| `load_model(model)` | Same, from a `DQ_MujocoModel` held in memory (e.g., `GenericQuadrupedRobot::description().model` or `DQ_MujocoSceneBuilder::build()`) |
| `edit_scene(edit)` | Edit the loaded scene with a `DQ_MujocoSceneBuilder` (add/remove objects, lights, sites, robots), also while it runs; the state is kept |
| `save_model(file)` | Save the loaded scene, with its changes, in an MJCF file, and its meshes and textures next to it (see [Editor](#editor)) |
| `start_simulation()` / `stop_simulation()` / `is_simulation_running()` | Run the simulation in real time in a physics thread / stop it (the state is kept) / whether it runs |
| `get_real_time_factor()` | Simulated time per wall-clock time over the last 0.5 s (0 when not running) |
| `trigger_next_simulation_step()` | Advance the simulation by one timestep (`mj_step`), when it is not running in real time |
| `get_version()` | (static) Version of the library (major.minor.patch), defined in `CMakeLists.txt` |
| `get_simulation_time()` | Simulation time in seconds |
| `should_close_window()` | Process the window events and check whether the window was closed (`false` when headless) |
| `reset_simulation()` / `reset_simulation(keyframe)` | Reset the state to the model's initial configuration or to a keyframe |
| `get_joint_names(only_single_dof)` | Names of all joints in the model, or only of the named hinge and slide joints |
| `get_joint_positions/velocities/forces(names)` | Joint state and actuator forces (`qfrc_actuator`) |
| `get_mass_matrix(names)` / `get_joint_bias_forces(names)` / `get_joint_gravity_forces(names)` | [Dynamics](#dynamics-of-the-joints) of the joints: `M(q)` / `C(q, q_dot)*q_dot + g(q)` / `g(q)` |
| `set_joint_positions(names, q)` | Teleport joints (no dynamics) |
| `set_joint_target_positions/velocities/forces(names, u)` | Actuator commands |
| `get_site_pose(name)` / `set_site_pose(name, x)` | Site pose as a unit dual quaternion |
| `get_sensor_names()` / `get_sensor_data(name)` | Names of the sensors / values of any sensor, by name |
| `get_imu_orientation/angular_velocity/linear_acceleration(site)` | An IMU, by its site: unit quaternion, and angular velocity and linear acceleration in its frame |
| `get_camera_names()` | Names of the cameras of the model |
| `start_camera(name, rate, with_depth, quality)` / `stop_camera(name)` | Render a camera offscreen, at its rate (also in HEADLESS mode) / stop it |
| `get_camera_image(name)` | The latest image: RGB (and depth), rows from top to bottom, with its simulation time and count |
| `set_camera_window(name, flag)` | Show or hide a floating window of the GUI with the images of a camera (colors or depth) |
| `get_wrench(site)` / `get_touch(site)` / `get_range(site)` | A force/torque sensor (`f + E_*tau`, in its frame), a touch sensor (N), a rangefinder (m, -1: nothing) |
| `get_body_pose(name)` / `set_body_pose(name, x)` | Body pose as a unit dual quaternion / move a `KINEMATIC` body (a MuJoCo mocap body) |
| `get_floating_base_names()` | Bodies with a free joint |
| `get_base_pose(body)` / `set_base_pose(body, x)` | Floating-base pose as a unit dual quaternion (set: teleport) |
| `get_base_twist(body, frame)` / `set_base_twist(body, xi, frame)` | Floating-base twist in `WORLD_FRAME` (default, reference point at the world origin) or `BODY_FRAME` (reference point at the body origin) (set: teleport) |
| `set_camera_tracking(body)` | Make the camera follow a body (empty name: free camera) |
| `add_reference_frame(name, length, width, opacity, label)` / `remove_reference_frame(name)` | Create or remove a frame that is only drawn (no XML needed) |
| `set_reference_frame_pose(name, x)` / `get_reference_frame_pose(name)` | Pose of a reference frame as a unit dual quaternion |
| `add_trajectory(name, points, rgba, line_width)` | Draw a line through fixed points (pure quaternions, in the world) |
| `add_trail_trajectory(name, source_name, source, max_points, min_distance, rgba, line_width)` | Draw the trail of a `BODY`, a `SITE` or a `REFERENCE_FRAME`, with its last `max_points` points |
| `get_trajectory(name)` / `clear_trajectory(name)` / `remove_trajectory(name)` | Points of a trajectory or a trail / remove its points / remove it |
| `get_center_of_mass(body)` | Center of mass of a body and everything attached below it, in the world (a pure quaternion) |
| `add_center_of_mass(body, radius, opacity, project_on_ground, projection_radius)` / `remove_center_of_mass(body)` | Draw it, with its projection onto the ground / stop drawing it |
| `get_contacts(body)` | Contact points of a body and everything attached below it: the other body, the point, the normal, the force and the distance |
| `get_distance(body, other_body)` | Shortest distance between two bodies and everything attached below them, and their closest points |
| `get_support_polygon(body)` | Support polygon of a robot, given its floating base: its vertices in the world (pure quaternions) |
| `get_stability_margin(body)` | Horizontal distance from the center of mass to the border of the support polygon, negative outside |
| `add_support_polygon(body, opacity)` / `remove_support_polygon(body)` | Draw it / stop drawing it |
| `set_weld_enabled(name, flag)` / `is_weld_enabled(name)` / `get_weld_names()` | Hold the bodies of a weld as they are now, or release them / whether they are held / names of the welds |
| `set_wireframe_view`, `set_joint_view`, `set_contact_view`, `set_center_of_mass_view`, `set_support_polygon_view`, `set_site_frame_view` | Visualization toggles |
| `set_gui_enabled(flag)` / `is_gui_enabled()` / `is_gui_available()` | Show the [GUI](#gui) of the viewer (off by default) / whether it is shown / (static) whether the library has it |
| `set_editor_enabled(flag)` / `is_editor_enabled()` | Make the GUI an [editor](#editor) of models, as `mujoco_editor` (off by default) / whether it is one |
| `plot(name, value)` | Plot a number or a vector of the program in the [Plots](#plots) panel of the GUI |
| `save_screenshot(file, area)` | Save an image of the window, or only of the 3D view (`.png`) |
| `start_recording(file, fps, area)` / `stop_recording()` / `is_recording()` | Record the window in a video (`.mp4` or `.gif`, with ffmpeg) / complete it / whether it is being recorded |

`DQ_MujocoSceneBuilder`:

| Method | Description |
|---|---|
| `DQ_MujocoSceneBuilder(name)` | An empty scene with a sky and a headlight (timestep 0.002 s, `IMPLICITFAST` integrator) |
| `set_timestep(dt)` / `set_integrator(integrator)` / `set_gravity(g)` | Physics options of the scene |
| `add_floor(name)` | An infinite checkered floor at z = 0 |
| `add_light(name, position, direction, directional, parent)` | A spot or directional light, on a body (or in the world) |
| `add_box/sphere/cylinder/capsule(name, x, sizes..., body, rgba, mass, parent)` | A primitive object, `FIXED`, `KINEMATIC` or `FREE`, or `FIXED` to the body `parent` |
| `add_mesh(name, x, file, body, rgba, mass, scale, parent)` | An object from an STL, OBJ or MSH file, stored in the scene (it collides as its convex hull) |
| `add_plane(name, x, half_sizes, body, rgba)` | A plane, `FIXED` or `KINEMATIC`, with its normal along the z axis of `x` (its contacts are infinite) |
| `add_terrain(name, x, heights, resolution, rgba)` | An uneven terrain, from a matrix with its heights on a grid centered at `x` |
| `add_weld(name, body, other_body)` | A weld between two bodies, disabled at first (see `set_weld_enabled()`) |
| `set_friction(body, friction)` | Sliding friction of the contacts of a body, or of the floor |
| `add_site(name, x, size, rgba, parent)` | A site (a frame without physics), on a body (or in the world), shown as a sphere |
| `add_site(name, x, shape, size, rgba, parent)` | A site shown as a capsule, a cylinder, an ellipsoid or a box |
| `attach_site(name, x, parent)` / `attach_camera(name, x, parent)` | Move a site, with its sensors, or a camera to another body |
| `attach_light(name, position, direction, parent)` | Move a light to another body |
| `add_imu(name, x, parent)` / `add_rangefinder(name, x, parent)` | An IMU / a rangefinder (along its z axis), on a body (or in the world) |
| `add_force_torque_sensor(name, x, body)` | A force/torque sensor on a body, which measures the wrench from its parent body |
| `add_camera(name, x, parent, fovy, width, height)` | A camera on a body (or in the world), looking along the -z axis of its pose |
| `look_at(position, target, up)` | (static) The pose of a camera at `position` that looks at `target` |
| `add_touch_sensor(name, x, half_sizes, parent)` | A touch sensor: the normal force of the contacts inside a box, on a body (or in the world) |
| `add_robot(robot, prefix, x, parent)` | A robot (e.g., of the robots library), placed at `x` in the world, or mounted at `x` on the body `parent`; returns its description in the scene |
| `add_robot_from_file(file, prefix, x, parent, root_body)` | A robot from an MJCF file, with its meshes and textures. `root_body` chooses it if the file has more bodies attached to its world |
| `remove(name)` | Remove an object, site, sensor (by its site), camera, light, weld, the floor, or a robot (by its prefixed root body) |
| `build()` | The scene as a `DQ_MujocoModel`, with a "home" keyframe |

## Documentation

The documentation of all the classes and methods is at
[juanjqo.github.io/cpp-interface-mujoco](https://juanjqo.github.io/cpp-interface-mujoco/). It is generated with
[Doxygen](https://www.doxygen.nl) from the comments in the code, and updated on every push to `main`.

To build it locally (it does not need CMake or the dependencies of the library):

```shell
sudo apt install doxygen
cd ~/git/cpp-interface-mujoco
doxygen
xdg-open build/docs/index.html
```

Pull requests fail if Doxygen reports any warning. To run the same check (if its result is different, use the version of
Doxygen in [`doxygen-pages.yml`](.github/workflows/doxygen-pages.yml)):

```shell
( cat Doxyfile; echo "WARN_AS_ERROR = FAIL_ON_WARNINGS" ) | doxygen -
```

## License

Copyright (C) 2025-2026 Juan Jose Quiroz Omana. Licensed under the [LGPL-3.0-or-later](LICENSE), which supplements
the [GPL-3.0](COPYING).

This project uses [DQ Robotics](https://github.com/dqrobotics/cpp) (LGPL-3.0-or-later) but is not part of the DQ
Robotics project. It also uses [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0), which is downloaded at
build time and installed with the library; the mouse and scroll handling of the viewer is adapted from MuJoCo's
`sample/basic.cc`. Its threads are run by [sas_cpp](https://github.com/MarinhoLab/sas_cpp) (LGPL-3.0), which prints
its license notice when a thread is created. The model of `GenericHumanoidRobot` has the data (not the meshes) of the
G1 model of [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) (BSD-3-Clause, see
[its license](cmake/third_party/unitree_mujoco/LICENSE)). It is not a product of Unitree Robotics.

The installation includes the licenses, in `share/doc/dqrobotics-interface-mujoco`: those of this library, and those
of MuJoCo and of the libraries built into it (`third_party/`: libccd, LodePNG, MarchingCubeCpp, miniz, Qhull,
tinyobjloader and TinyXML-2), and of the G1 model.

# Updating to version 2.0

Version 2.0 gives the code the new name of the project, `mujoco_stage`. Only the names change: the methods, their arguments
and the recordings (`.mjrec`) are the same as in 1.16. There are no aliases for the previous names, so a program has to be
updated to be built with 2.0. The last version with the previous names is
[`v1.16.0`](https://github.com/juanjqo/mujoco_stage/tree/v1.16.0).

## Code

| 1.x | 2.0 |
|---|---|
| `#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface.h>` | `#include <mujoco_stage/Simulator.h>` |
| `#include <dqrobotics_extensions/interfaces/mujoco/DQ_MujocoSceneBuilder.h>` | `#include <mujoco_stage/SceneBuilder.h>` |
| `#include <dqrobotics_extensions/interfaces/mujoco/robots/...>` | `#include <mujoco_stage/robots/...>` |
| `DQ_robotics_extensions` | `mujoco_stage` |
| `DQ_MujocoInterface` | `mujoco_stage::Simulator` |
| `DQ_MujocoSceneBuilder` | `mujoco_stage::SceneBuilder` |
| `DQ_MujocoModel` | `mujoco_stage::Model` |
| `DQ_MujocoRobotDescription` | `mujoco_stage::RobotDescription` |
| `GenericManipulatorRobot`, `UMIRobot`, ... | `mujoco_stage::robots::GenericManipulatorRobot`, ... |

The robots are now in a namespace of their own. To use the names without their namespace, declare each one, e.g.,
`using mujoco_stage::Simulator;` and `using mujoco_stage::robots::UMIRobot;`.

## CMake

| 1.x | 2.0 |
|---|---|
| `find_package(dqrobotics-interface-mujoco)` | `find_package(mujoco_stage)` |
| `dqrobotics_extensions::interface-mujoco` | `mujoco_stage::mujoco_stage` |
| `dqrobotics_extensions::interface-mujoco-generic-robots` | `mujoco_stage::generic_robots` |
| `dqrobotics_extensions::interface-mujoco-umirobot` | `mujoco_stage_robots::umirobot`, of [mujoco_stage_robots](#version-247) |
| `dq_mujoco_embed_model()` | `mujoco_stage_embed_model()` |
| `DQ_MUJOCO_BUILD_...` (options of the build) | `MUJOCO_STAGE_BUILD_...` |

The models of real robots, `cpp-interface-mujoco-robots`, are now `mujoco_stage_robots`, also from its version 2.0:

| 1.x | 2.0 |
|---|---|
| `find_package(dqrobotics-interface-mujoco-robots)` | `find_package(mujoco_stage_robots)` |
| `dqrobotics_extensions::interface-mujoco-robots` | `mujoco_stage_robots::mujoco_stage_robots` |
| `UnitreeZ1Robot`, `UR3eRobot`, ... | `mujoco_stage::robots::UnitreeZ1Robot`, ... |

## Installed files

| 1.x | 2.0 |
|---|---|
| `libdqrobotics-interface-mujoco` (Debian package) | `libmujoco-stage` |
| `share/dqrobotics-interface-mujoco/models/umirobot` | `share/mujoco_stage_robots/models/umirobot` |

From version 2.1, the editor `mujoco_editor` is `mujoco_stage_editor`. It keeps the recent files and the favorites. The previous
program is not removed: `sudo rm /usr/local/bin/mujoco_editor`.

From version 2.1.1, the base of the UMIRobot is along the axes of its frame. Before, the model and `UMIRobot::kinematics()` were
turned -6 degrees about z, as in its URDF. Turn by 6 degrees the poses of its end effector that a program has written in its
code, or keep the previous place of the robot with a base turned -6 degrees.

Installing 2.0 does not remove the files of 1.x, except with the Debian package. Remove them, so that no program is built
with them by mistake, and build and install again the libraries that use them (e.g., mujoco_stage_robots). With the
default folder, `/usr/local`:

```shell
sudo rm -r /usr/local/include/dqrobotics_extensions/interfaces/mujoco /usr/local/lib/cmake/dqrobotics-interface-mujoco \
    /usr/local/lib/dqrobotics-interface-mujoco /usr/local/lib/libdqrobotics-interface-mujoco.* \
    /usr/local/lib/libdqrobotics-interface-mujoco-generic-robots.* /usr/local/lib/libdqrobotics-interface-mujoco-umirobot.* \
    /usr/local/share/dqrobotics-interface-mujoco /usr/local/share/doc/dqrobotics-interface-mujoco
```

## Version 2.47

The UMIRobot is now in [mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots), from its version 2.1, with the other real robots. Its model is under the GPL, so this
project, with its editor, is now only under the LGPL. The header, the class and the names of the joints are the same. Install mujoco_stage_robots, and change:

| Until 2.46 | From 2.47 |
|---|---|
| `find_package(mujoco_stage)` | `find_package(mujoco_stage_robots)`, which also finds mujoco_stage |
| `mujoco_stage::umirobot` | `mujoco_stage_robots::umirobot` |
| `share/mujoco_stage/models/umirobot` | `share/mujoco_stage_robots/models/umirobot` |

Installing 2.47 does not remove the previous files, except with the Debian package. Remove them after installing it, since the previous
editor uses them. On Linux and macOS, with the default folder, `/usr/local`:

```shell
sudo rm -r /usr/local/lib/libmujoco_stage_umirobot.* /usr/local/share/mujoco_stage/models/umirobot
```

The header stays too. Installing mujoco_stage_robots replaces it with its own. If you do not install it, remove the header:

```shell
sudo rm /usr/local/include/mujoco_stage/robots/UMIRobot.h
```

Besides, `mujoco_stage::mujoco_stage` now has the generic robots too. `mujoco_stage::generic_robots` still works.

## Changing the names automatically

In the folder of a program that is in a git repository, without changes to commit:

```shell
git grep -lE 'DQ_Mujoco|interfaces/mujoco|interface-mujoco|dq_mujoco|DQ_MUJOCO' | xargs perl -pi -e '
    s{dqrobotics_extensions/interfaces/mujoco/DQ_MujocoInterface}{mujoco_stage/Simulator}g;
    s{dqrobotics_extensions/interfaces/mujoco/(DQ_Mujoco)?}{mujoco_stage/}g;
    s{dqrobotics_extensions::interface-mujoco-generic-robots}{mujoco_stage::generic_robots}g;
    s{dqrobotics_extensions::interface-mujoco-umirobot}{mujoco_stage_robots::umirobot}g;
    s{dqrobotics_extensions::interface-mujoco-robots}{mujoco_stage_robots::mujoco_stage_robots}g;
    s{dqrobotics_extensions::interface-mujoco(?!-)}{mujoco_stage::mujoco_stage}g;
    s{dqrobotics-interface-mujoco-robots( +1\.[0-9.]+)?}{"mujoco_stage_robots" . ($1 ? " 2.0" : "")}ge;
    s{dqrobotics-interface-mujoco( +1\.[0-9.]+)?}{"mujoco_stage" . ($1 ? " 2.0" : "")}ge;
    s{DQ_robotics_extensions::(\w+Robot)}{mujoco_stage::robots::$1}g;
    s{DQ_robotics_extensions}{mujoco_stage}g;
    s{DQ_MujocoInterface}{Simulator}g;
    s{DQ_Mujoco(?=[A-Z])}{}g;
    s{dq_mujoco_embed_model}{mujoco_stage_embed_model}g;
    s{DQ_MUJOCO_BUILD_}{MUJOCO_STAGE_BUILD_}g;
'
```

Other libraries also use the namespace `DQ_robotics_extensions` (e.g., those of the constraints of the robots), and theirs
does not change. The command leaves out the files that do not use this library, but it changes the namespace of everything in
the files that use both.

Then check the changes with `git diff`. A program that had `using namespace DQ_robotics_extensions;` also needs a declaration
for each robot that it uses, e.g., `using mujoco_stage::robots::UMIRobot;`.

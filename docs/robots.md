# Robots library

The generic robots library holds generic robot models (built from primitive shapes), embedded in the library: you load
a robot by including its header, with no model files to ship or find at runtime. The robots are in the namespace
`mujoco_stage::robots`. Each one provides a `RobotDescription`, with the model and the names needed to use it, so that they are not hardcoded:

```cmake
target_link_libraries(${YOUR_LIBRARY} PRIVATE mujoco_stage::mujoco_stage)
```

```cpp
#include <mujoco_stage/robots/GenericQuadrupedRobot.h>

const RobotDescription robot = GenericQuadrupedRobot::description();
sim.load_model(robot.model);                                     // from memory
sim.reset_simulation(robot.home_keyframe);                       // "home"
VectorXd q = sim.get_joint_positions(robot.joint_names);         // FL_hip, FL_knee, ...
DQ x_base = sim.get_base_pose(robot.floating_base);              // "trunk"
DQ x_foot = sim.get_site_pose(robot.end_effector_sites.at(0));   // "FL_foot"
```

| Robot | Header | Description |
|---|---|---|
| `GenericManipulatorRobot` | [`GenericManipulatorRobot.h`](../robots/include/mujoco_stage/robots/GenericManipulatorRobot.h) | 6-DoF arm built from primitive shapes, with position actuators; fixed base, end effector `end_effector`, keyframe `home`. Also has a free-standing `target` site in the world. `kinematics()` returns its `DQ_SerialManipulatorDH` |
| `GenericQuadrupedRobot` | [`GenericQuadrupedRobot.h`](../robots/include/mujoco_stage/robots/GenericQuadrupedRobot.h) | Quadruped with 2 joints per leg, built from primitive shapes; floating base `trunk`, feet `FL_foot`, `FR_foot`, `RL_foot`, `RR_foot`, keyframe `home`. `kinematics()` returns one `DQ_SerialManipulatorDH` per leg, in the trunk frame |
| `GenericHumanoidRobot` | [`GenericHumanoidRobot.h`](../robots/include/mujoco_stage/robots/GenericHumanoidRobot.h) | Humanoid with 29 joints: the bodies, joints, inertias, motors and sensors (and their names) are those of the Unitree G1, with generic shapes; floating base `pelvis`, end effectors `left_foot`, `right_foot`, `left_hand`, `right_hand`, keyframe `home`. It is driven by torques, so it needs a controller to stand (e.g., `set_joint_motor_commands`). `kinematics()` returns one `DQ_SerialManipulatorDH` per leg, in the pelvis frame, and one per arm, in the frame of `torso_link` |
| `GenericDifferentialRobot` | [`GenericDifferentialRobot.h`](../robots/include/mujoco_stage/robots/GenericDifferentialRobot.h) | Mobile base with two wheels and two casters, built from primitive shapes, with velocity actuators; floating base `base` (its frame is on the ground, between the wheels), site `mount` on its top (e.g., for an arm), keyframe `home`, an IMU (`imu`) and a distance sensor that looks forward (`rangefinder`). `kinematics()` returns its `DQ_DifferentialDriveRobot` |

Robots can also provide their DQ Robotics kinematic model, which matches the MuJoCo model (a test checks that
`fkm(q)` equals the pose of the end-effector site), so a controller and the simulation share the same geometry:

```cpp
DQ_SerialManipulatorDH arm = GenericManipulatorRobot::kinematics();
VectorXd q = sim.get_joint_positions(robot.joint_names);  // same joint order
DQ x = arm.fkm(q);                                        // = sim.get_site_pose("end_effector")
MatrixXd J = arm.pose_jacobian(q);
```

For a floating-base robot, the limbs are expressed in the frame of the floating base, so the world pose is the base
pose times the limb pose. `GenericQuadrupedRobot::kinematics()` returns the legs in the order of
`end_effector_sites` (FL, FR, RL, RR); leg `i` has the joints `joint_names[2i]` (hip) and `joint_names[2i+1]` (knee):

```cpp
std::vector<DQ_SerialManipulatorDH> legs = GenericQuadrupedRobot::kinematics();
const DQ x_trunk = sim.get_base_pose(robot.floating_base);
const VectorXd q_FL = sim.get_joint_positions({robot.joint_names.at(0), robot.joint_names.at(1)});

DQ x_foot = x_trunk*legs.at(0).fkm(q_FL);                       // = sim.get_site_pose("FL_foot")
```

`GenericDifferentialRobot::kinematics()` relates the velocities of the wheels (right and left, as in `joint_names`) to
the velocity of the base:

```cpp
#include <dqrobotics/utils/DQ_LinearAlgebra.h>  // pinv()

const RobotDescription robot = GenericDifferentialRobot::description();
DQ_DifferentialDriveRobot base = GenericDifferentialRobot::kinematics();
const MatrixXd J = base.constraint_jacobian(0);                 // from the wheels to (x, y, phi), in the base frame
const VectorXd velocity = (VectorXd(3) << 0.3, 0, 0.5).finished();  // 0.3 m/s forward, turning at 0.5 rad/s
sim.set_joint_target_velocities(robot.joint_names, pinv(J)*velocity);
```

The model assumes that the wheels do not slip, and in the simulation they slip a little, as in a real robot: read the
pose of the base with `get_base_pose()`. The [`mobile_manipulator`](../examples/mobile_manipulator.cpp) example mounts an
arm on it and moves both with a single controller.

The models live in [`robots/models`](../robots/models). At build time, `mujoco_stage_embed_model()`
([`cmake/MujocoStageEmbedModel.cmake`](../cmake/MujocoStageEmbedModel.cmake)) turns each model directory (the XML and its
meshes, textures and [`<include>`](https://mujoco.readthedocs.io/en/stable/modeling.html#including-files) files) into a C++ function that returns a `Model`. Steps to add a robot are
in [`robots/CMakeLists.txt`](../robots/CMakeLists.txt). Configure with `-DMUJOCO_STAGE_BUILD_ROBOTS=OFF` to skip the library.

**Models of real robots** (e.g., the Unitree B1 and Z1, with their meshes) are in
[mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots): a package built on this one, with
the same kind of classes (description and kinematics) and the models next to them.

**What each target of CMake has.** Most programs only need the first one:

| Target | What it has |
|---|---|
| `mujoco_stage::mujoco_stage` | The library and the generic robots |
| `mujoco_stage::core` | Only the library, without robots |
| `mujoco_stage::generic_robots` | The same as the first one. It is the name that the programs needed until the version 2.46 |

**Your own models** can be embedded the same way: the installed package provides `mujoco_stage_embed_model()`.

```cmake
find_package(mujoco_stage REQUIRED)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE mujoco_stage::mujoco_stage)
mujoco_stage_embed_model(my_app
    FUNCTION  my_robot                                  # mujoco_stage::embedded_models::my_robot()
    DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/models/my_robot
    MAIN      my_robot.xml
    ASSETS    meshes/link1.stl meshes/link2.stl         # relative to DIRECTORY, as MuJoCo resolves them
)
```

```cpp
namespace mujoco_stage::embedded_models { Model my_robot(); }
sim.load_model(mujoco_stage::embedded_models::my_robot());
```

## Real robots

[mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots) has the models of real robots, with the same interface: the Unitree B1 and Z1, the
Universal Robots UR3e, and the [UMIRobot](https://mmmarinho.github.io/UMIRobot/), the low-cost arm for education of Murilo M. Marinho.

Until the version 2.46, the UMIRobot was in this project. To update a program that uses it, see
[the changes of the version 2.47](migration.md#version-247).

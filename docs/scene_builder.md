# Scene builder

`SceneBuilder` builds a scene in code. Everything is posed with unit dual quaternions, and `build()` returns
a `Model` for `load_model()` (its `xml` can also be saved to a file):

```cpp
#include <mujoco_stage/SceneBuilder.h>
using BODY = SceneBuilder::BODY;

SceneBuilder scene("pick and place");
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

sim.load_model(scene.build());
sim.reset_simulation("home");   // every robot at its home configuration, where it was placed
```

- **Robots** are added with a prefix (not empty) for all their names, so a robot can be added several times. `add_robot()`
  returns the description of the placed robot (prefixed names). Only the robot itself is added: the floor, lights and
  sky of its model are not, nor its unused materials and textures, and the [physics options](https://mujoco.readthedocs.io/en/stable/XMLreference.html#option) are those of the scene.
- **Robots from files:** `add_robot_from_file()` adds a robot from an [MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html) file, e.g., of
  [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), with its meshes and textures:
  ```cpp
  auto left  = scene.add_robot_from_file("universal_robots_ur5e/ur5e.xml", "left_",  x_left);
  auto right = scene.add_robot_from_file("universal_robots_ur5e/ur5e.xml", "right_", x_right);
  // left.joint_names = {"left_shoulder_pan_joint", ...}, the joints with an actuator, in the order of the actuators
  ```
  - The description has what the file tells: the joints (those of a gripper among them), the floating base, and the "home"
    [keyframe](https://mujoco.readthedocs.io/en/stable/overview.html#keyframe), if the file has one. The kinematics for DQ Robotics is not in the file: create it as for any other robot.
  - If more bodies are attached to the world of the file (e.g., an object, or another robot), choose the robot with the
    last argument: `scene.add_robot_from_file("aloha/aloha.xml", "left_", x, "", "left/base_link")`.
  - What is directly in the world of the file is not added, nor the sensors and the contact pairs that use it. Prefer the
    file of the robot (`ur5e.xml`) to that of its scene (`scene.xml`).
  - The physics options of the file are not used: MuJoCo prints a warning when they differ from those of the scene.
  - URDF files are not accepted. Convert them to MJCF first.
- **Models from files:** `add_model_from_file("kitchen/table.xml", "table_", x)` adds all the bodies of a file, with what they
  have between them (e.g., a weld), and returns the names of those attached to the world. The rest is as above: the floor, the
  lights, etc. of the file are not added.
- **Mounting a robot on another one:** pass a body of the scene as the parent, e.g., an arm on the back of a
  quadruped. The pose is then relative to that body, which carries the robot:
  ```cpp
  auto dog = scene.add_robot(GenericQuadrupedRobot::description(), "dog_");
  auto arm = scene.add_robot(GenericManipulatorRobot::description(), "arm_", x_mount, dog.floating_base);
  ```
  Only robots without a floating base can be mounted, since MuJoCo only allows [free joints](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-freejoint) in bodies attached to
  the world. The reference frame of the arm's kinematics moves with the body:
  `get_base_pose(dog.floating_base)*x_mount*kinematics.get_reference_frame()`. Removing the quadruped removes the
  arm with it.
- **The "home" keyframe** of the scene has each robot at its own home keyframe, moved to where it was placed (MuJoCo
  does not move the keyframes of attached floating-base robots), and every other element at its initial pose.
- **How objects move:**

  | `BODY` | Moved by | Use |
  |---|---|---|
  | `FIXED` (default) | Nothing: welded to the world, or to the body that carries it | Tables, walls, tools |
  | `KINEMATIC` | Your program, with `sim.set_body_pose(name, x)` (about 2 µs, also while running) | Moving obstacles, platforms, targets that collide |
  | `FREE` | The physics: it falls, collides and can be pushed | Objects to push, grasp or throw (floating bases: `get_base_pose`, `set_base_twist`, ...) |

  Kinematic objects are MuJoCo [mocap bodies](https://mujoco.readthedocs.io/en/stable/modeling.html#mocap-bodies): gravity and contacts do not move them, but they push `FREE` objects and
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
  Objects on the same body [do not collide](https://mujoco.readthedocs.io/en/stable/computation/index.html#selection) with each other. Removing the body removes them.
- **Meshes:** `add_mesh()` adds an object from an STL (binary), OBJ or MSH file. The scale turns the units of the file into
  meters:
  ```cpp
  scene.add_mesh("mug", x_mug, "mug.stl", BODY::FREE, {0.9, 0.9, 0.9, 1}, 0.3, 0.001);  // mass (kg), scale (from mm)
  ```
  The file is read at that moment and stored in the scene. Its colors and textures are not used, but
  `set_texture()` can put an image on it, with the texture coordinates of the OBJ if it has them. MuJoCo uses the [convex
  hull](https://mujoco.readthedocs.io/en/stable/computation/index.html#collision-detection) of the mesh in the contacts, so a mug collides as if it were full. For a hollow object, disable the collisions of
  the mesh and put simple objects on it:
  ```cpp
  scene.set_collisions("mug", false);
  scene.add_box("mug_bottom", x_bottom, {0.03, 0.03, 0.002}, BODY::FIXED, {1, 1, 1, 0}, 0.0, "mug");  // invisible; the same for its walls
  ```
- **Planes:** `add_plane()` adds, e.g., a wall or a slope, `FIXED` or `KINEMATIC`. Its normal is the z axis of its pose,
  and it is solid behind. In MuJoCo the contacts of a [plane](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-geom-type) are always infinite: its half sizes only change how it is
  drawn. For a surface that ends, e.g., a ramp, use a thin box.
- **Terrains:** `add_terrain()` adds an uneven terrain (a [height field](https://mujoco.readthedocs.io/en/stable/overview.html#height-field) of MuJoCo) from a matrix with its heights, in meters, on a grid centered at its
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
- **Welds:** `add_weld()` adds a [weld](https://mujoco.readthedocs.io/en/stable/XMLreference.html#equality-weld) between two bodies, or between a body and the `"world"`, which the program turns on
  and off, e.g., to grasp an object without depending on the friction:
  ```cpp
  scene.add_weld("grasp", "arm_link6", "crate");  // disabled at first, and after a reset
  ...
  sim.set_weld_enabled("grasp", true);             // the arm holds the crate as it is now, also at a distance
  sim.set_weld_enabled("grasp", false);            // and releases it
  ```
  It is a bit soft, as [all the constraints of MuJoCo](https://mujoco.readthedocs.io/en/stable/overview.html#softness-and-slip): an object can move about 1 mm when the arm accelerates. The object
  does not become part of the robot: `get_center_of_mass()` and `get_joint_gravity_forces()` do not include it.
- **Friction:** `scene.set_friction("crate", 0.05)` sets the sliding friction of the contacts of an object, a body of a
  robot or the floor (default: 1). It is used whatever the friction of the other body: by default MuJoCo uses [the greatest
  of both](https://mujoco.readthedocs.io/en/stable/XMLreference.html#option-fricmix), so a slippery object would not slide on a normal floor. If both were set with it, the greatest is used.
- **Materials:** `scene.set_material("crate", metallic, roughness)` sets what an object, a body of a robot, a site or the floor
  looks made of, in the [realistic images](gui.md#realistic-images) and in the view mode `REALISTIC`. There is also a list of them, e.g.,
  `scene.set_material("crate", SceneBuilder::MATERIAL::BRUSHED_METAL)`. `CRYSTAL` is for glass or clear acrylic: it also
  makes the object transparent, in all the views, and `set_color()` changes how much; the realistic images distort what is behind it. `GOLD` also changes its color.
- **Images:** `scene.set_texture("table", "wood.png", {2, 1})` puts a PNG image on an object, a body of a robot, a site or the
  floor, here twice along one side. It is seen in all the views. The object becomes white, to see the image as it is, and
  `set_color()` can tint it afterwards. `set_texture_repeat("table", {4, 2})` only changes how many times it is repeated, and
  `set_texture("table", "")` removes it. On the infinite floor, each image measures `2/repeat` meters.
- **Relief and roughness:** the materials of sites such as [Poly Haven](https://polyhaven.com/textures) or
  [ambientCG](https://ambientcg.com) come with more images, for the [realistic images](gui.md#realistic-images) and the view mode
  `REALISTIC`. Choose them in PNG:

  ```cpp
  scene.set_texture("wall", "bricks_diff.png", {4, 2});
  scene.set_normal_map("wall", "bricks_nor_gl.png");      // its relief: "gl" (OpenGL), not "dx"
  scene.set_roughness_map("wall", "bricks_rough.png");
  ```

  They are repeated with the image, but they do not need it. The relief only changes the light: the shape and the collisions are the
  same. The roughness of `set_material()` multiplies the map (`set_roughness_map()` sets it to 1). An empty file removes each one.
- **Sky:** six square PNG images of the same size, one for each side of a cube seen from its center (a sky box, or cube map):

  ```cpp
  SceneBuilder::SkyImages images;
  images.right = "right.png";  // towards -x
  images.left = "left.png";    // towards +x
  images.up = "up.png";        // towards +z
  images.down = "down.png";    // towards -z
  images.front = "front.png";  // towards -y
  images.back = "back.png";    // towards +y
  scene.set_sky(images);
  ```

  They are seen as in their files (MuJoCo draws those of a [`skybox` texture](https://mujoco.readthedocs.io/en/stable/XMLreference.html#asset-texture) as in a mirror). It is only the background, in all the
  views: it does not light the objects.
- **Kinematics** of a placed robot: move its reference frame to where it was placed,
  `kinematics.set_reference_frame(x_arm*kinematics.get_reference_frame())`.
- **Robots with meshes and textures** (e.g., those of mujoco_stage_robots) must have their files in the
  assets of their model (`add_robot_from_file()` reads them). The scene keeps them, and those of `add_mesh()`, `set_texture()`, its maps,
  `set_sky()` and `add_terrain()`, under `robot_assets/`, with the hash of their content in the name, so a file used several times is
  stored once. `build()` returns them in its `assets`: to save the scene, write the `xml` and each asset at its path,
  relative to the XML file.

## Assets

The library has objects ready to use, so no files are needed (for more objects and robots, see [More models](#more-models)). Their materials are made for the
[realistic images](gui.md#realistic-images), and their contacts use simple shapes, which are fast:

![A table, a workbench, a chair, a stool, a shelf and a pedestal on a floor of concrete, with monkeys of several materials, a beaker and a flask](images/assets.jpg)

```cpp
scene.add_asset("floor", "floor_concrete");                              // instead of add_floor()
scene.add_asset("table", "table", 1 + 0.5*E_*(0.5*i_));                  // its origin is at the center of its base
scene.add_asset("monkey", "suzanne_gold", 1 + 0.5*E_*(0.5*i_ + 0.74*k_));  // on the table
scene.add_asset("chair", "chair", x_chair, BODY::FIXED);                 // it would be FREE
```

| Asset | What it is | Body |
|---|---|---|
| `table`, `workbench` | Of oak and steel: 1.4 x 0.7 x 0.74 m, and 2 x 0.8 x 0.9 m with a shelf below | `FIXED` |
| `shelf` | Four boards of oak, at 0.12, 0.6, 1.08 and 1.56 m: 1 x 0.32 x 1.6 m | `FIXED` |
| `pedestal` | Of brick, with a slab of stone: 0.57 x 0.57 x 0.91 m | `FIXED` |
| `chair`, `stool` | Of oak, with a seat at 0.46 m, and of leather and steel, at 0.67 m | `FREE` |
| `cardboard_box_small`, `cardboard_box_medium` | Closed boxes of 0.2 x 0.15 x 0.1 m (0.3 kg) and 0.4 x 0.3 x 0.25 m (1.5 kg) | `FREE` |
| `cardboard_box_large`, `cardboard_box_extra_large` | The same, of 0.6 x 0.4 x 0.4 m (4 kg) and 0.8 x 0.6 x 0.6 m (8 kg) | `FREE` |
| `beaker`, `flask` | Of glass, with a liquid (only drawn), 0.11 and 0.15 m high. The contacts of the beaker are those of a closed cylinder | `FREE` |
| `suzanne_amber`, `_chrome`, `_copper`, `_gold`, `_leather`, `_marble`, `_walnut` | Suzanne, the monkey of Blender | `FREE` |
| `floor_concrete`, `floor_oak` | An infinite floor. A scene should have only one: `remove()` the other one first | `FIXED` |
| `environment_laboratory` | An empty room of 7 x 6 x 3.2 m, with its floor and its lights: see below | `FIXED` |
| `environment_warehouse_a` | A hall of 16 x 12 x 6 m, with racks along a wall, its floor and its lights: see below | `FIXED` |

- `SceneBuilder::get_asset_names()` returns their names. In the [editor](gui.md#adding-and-changing-objects), they are in
  **Add > Asset** and **Add > Environment**.
- Each one is an MJCF file of the folder `assets`, with a body named `object`: a new file there is a new asset.

### Environments

An environment is a complete place, with its floor and its lights, so `add_floor()` and `add_light()` are not needed. There
is an empty laboratory, with the light of the sun through its window, and a warehouse with racks and pallets, lit by its lamps:

![A table, a chair, a golden monkey and a beaker in an empty laboratory, with white walls, a floor of concrete and the sun through a big window](images/environment_laboratory.jpg)

![A warehouse with walls of white blocks and blue-green panels, blue and orange racks with boxes on pallets, and a floor of concrete with yellow lines](images/environment_warehouse_a.jpg)

```cpp
SceneBuilder scene;
scene.add_asset("laboratory", "environment_laboratory");     // its center is at the origin of the world
scene.add_robot(robot, "arm_");
sim.load_model(scene.build());
sim.set_view_mode(Simulator::VIEW_MODE::REALISTIC);  // see is_renderer_available()
```

- It is made for the [realistic images](gui.md#realistic-images). In the other views it has simple lights.
- A scene should have only one, and no other floor. Its floor, its walls and what stands on the floor have contacts; the ceiling, the
  duct and the lamps do not.
- It is a body, so `remove("laboratory")` removes everything, also its lights.
- It can be moved, but not turned: part of its light is an image of what is around, which does not turn with it.
- An asset whose name starts with `environment_` is an environment. Those with an image light ([`<light type="image">`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-light-type)) let the editor
  place the other objects inside them.
- Your own can be in a file named `environment_*.xml`, with its floor and its lights in the body `object`, as those of the folder `assets`.
  The [Library panel](gui.md#your-folders) adds it in place of the floor and the lights of the scene. `add_model_from_file()` adds it too,
  but it replaces nothing.

### More models

These two repositories are optional. Clone the ones that you want:

| Repository | What it has |
|---|---|
| [mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie), of Google DeepMind | Models of real robots: arms, hands, quadrupeds, humanoids, drones... Each one has its own license |
| [mujoco_stage_assets](https://github.com/juanjqo/mujoco_stage_assets) | More objects for this library (containers, furniture, valves, a kitchen, a task for robots...), and more [environments](#environments): an industrial plant, a kitchen and a studio |

![The editor, with a yellow quadruped with an arm next to the red wheel of a valve, in an industrial plant with white tanks](images/editor.jpg)

In the picture, two robots of mujoco_menagerie are in the industrial plant of mujoco_stage_assets. In the code:

```cpp
SceneBuilder scene;  // the plant has its floor and its lights
scene.add_model_from_file("/home/user/mujoco_stage_assets/environments/plant/environment_plant.xml", "plant_");
scene.add_robot_from_file("/home/user/mujoco_menagerie/boston_dynamics_spot/spot_arm.xml", "spot_");
sim.load_model(scene.build());
sim.reset_simulation("home");
```

In the editor, **Add folder...** adds the models of a repository to the [Library panel](gui.md#your-folders).

## Making a robot

A robot can be made of objects: each link is an object, on the body that carries it, and a joint lets it move. For example, an arm with two
links:

```cpp
using JOINT = SceneBuilder::JOINT;
using ACTUATOR = SceneBuilder::ACTUATOR;

scene.add_box("base", 1 + 0.5*E_*(0.05*k_), {0.05, 0.05, 0.05});
scene.add_capsule("upper", 1 + 0.5*E_*(0.15*k_), 0.02, 0.1, BODY::FIXED, gray, 0.5, "base");   // 0.5 kg, in the frame of the base
scene.add_capsule("lower", 1 + 0.5*E_*(0.2*k_), 0.02, 0.1, BODY::FIXED, gray, 0.3, "upper");
scene.add_site("tip", 1 + 0.5*E_*(0.1*k_), 0.01, {1, 0, 0, 1}, "lower");

scene.add_joint("shoulder", "upper", JOINT::HINGE, -0.1*k_, j_);  // a point of its axis and its direction, in the frame of "upper"
scene.add_joint("elbow", "lower", JOINT::HINGE, -0.1*k_, j_);
for (const std::string joint : {"shoulder", "elbow"})
{
    scene.set_joint_limits(joint, -1.5, 1.5);                              // rad
    scene.set_joint_damping(joint, 0.1);
    scene.set_joint_armature(joint, 0.01);                                 // the inertia of the motor
    scene.add_actuator(joint + "_motor", joint, ACTUATOR::POSITION, 100, 5);  // kp, kv
}

sim.load_model(scene.build());
sim.set_joint_target_positions({"shoulder", "elbow"}, q);
```

- **A joint** is between a body and the one that carries it, or the world (e.g., a door). It moves the body with everything on it. The pose
  that the body was given is that of the joint at 0. `HINGE` turns about the axis, `SLIDE` moves along it, and `BALL` turns in any direction
  about the point.
- **To join objects that are already in the scene**, also `FREE` ones, `attach_body("link", x, "base")` puts an object, or a whole robot, on
  another body, at the pose `x` in the frame of that body. It keeps its joints, sensors, actuators and welds.
- **In the [editor](gui.md#making-a-robot)**, the same is done with the mouse.
- **Actuators:** `MOTOR` takes torques (`set_joint_target_forces()`, `set_joint_motor_commands()`), `POSITION` takes positions
  (`set_joint_target_positions()`) and `VELOCITY`, velocities (`set_joint_target_velocities()`). A joint without an actuator swings freely.
  `set_actuator_gains("elbow_motor", 200, 10)` changes its gains.
- **Home:** `set_home_positions({"shoulder", "elbow"}, q)` sets where the joints are after `sim.reset_simulation("home")`.
- **Changing a link:** `set_shape()`, `set_color()` and `set_mass()` work as with the [objects](#changing-objects). The mass is only that of the link,
  without those that it carries. `sim.set_initial_pose()` places it, with its joints where they are. `set_body("base", BODY::FREE)` makes a robot with a floating base.
- **Collisions:** a link does not collide with the one that carries it, since their shapes usually overlap at the joint. It does with the others.
- `set_joint_axis()` and `set_joint_friction()` change the rest of a joint. `remove("elbow")` removes a joint, with its actuators and sensors:
  its body is then fixed. If a tendon uses a joint, it cannot be removed nor renamed.
- All of it works in a loaded scene too, in `edit_scene()`: the joints keep their positions and velocities.

### Links with several shapes

A link, or any other object, can have more shapes, which move with it. Each one has a number in its body, from 0, in the order in which they were added:

```cpp
using SHAPE = SceneBuilder::SITE_SHAPE;

const int motor = scene.add_geometry("upper", SHAPE::CYLINDER, {0.03, 0.03, 0}, 1 - 0.5*E_*(0.1*k_), gray, 0.2);  // 0.2 kg, in the frame of "upper"
scene.set_geometry_shape("upper", motor, SHAPE::BOX, {0.03, 0.03, 0.03});
scene.set_geometry_pose("upper", motor, 1 - 0.5*E_*(0.12*k_));  // also of a mesh
scene.set_color("upper", {0.1, 0.1, 0.1, 1}, motor);
scene.remove_geometry("upper", motor);
```

- The mass, the center of mass and the inertia of the link are those of its shapes, each one with its own mass, 0 if none is given. If the file of a robot gives
  the inertia of a link, it stays as it is: change its mass with `set_mass()`.
- A mesh is not a geometry that can be added. `add_mesh()` makes a body of it, which can be on a link too.

### Closed chains

The bodies of a model are a tree, so a mechanism with a loop, such as a four-bar linkage or a parallel gripper, is made open, and then closed with a connection. It keeps
two sites, one on each body, at the same point:

```cpp
// The crank and the rocker are on the base, and the coupler is on the crank, each one with its joint
scene.add_site("coupler_end", 1 + 0.5*E_*(0.2*k_), 0.01, {1, 0, 0, 1}, "coupler");
scene.add_site("rocker_end", 1 + 0.5*E_*(0.1*k_), 0.01, {1, 0, 0, 1}, "rocker");
scene.add_connection("loop", "coupler_end", "rocker_end");
```

- The bodies can still turn about that point in any direction, as with a ball joint. In a linkage in a plane, the other joints keep it in the plane.
- **Place the links with the two sites together.** Otherwise, the simulation pulls one to the other when it starts.
- It is a constraint of the simulation, which is a little soft: with large forces, the sites can be some tenths of a millimeter apart. `set_joint_positions()` does not
  know of it, so give all the joints of the loop positions that close it.
- The two bodies do not collide with each other. `remove("loop")` removes the connection, and its sites stay. It is also removed with any of its sites.

### Saving a robot

```cpp
sim.save_robot("base", "robots/my_arm.xml");           // from a loaded scene: the root body of the robot, and all that it carries

SceneBuilder other;
other.add_robot_from_file("robots/my_arm.xml", "left_");
```

The file has only the robot: its links, joints, actuators, sensors, welds and connections, and its "home" keyframe, with its meshes and textures next to it. The floor, the
lights and the other objects are left out, and also what joins the robot to them. It is at the origin, with its height and its orientation. The names are those that it has in
the scene, also with their prefix. In a folder of the [Library panel](gui.md#your-folders), it appears there at once.

## Changing objects

What is in the scene can be renamed, copied and changed, also in a loaded scene with `edit_scene()`:

```cpp
using SHAPE = SceneBuilder::SITE_SHAPE;

scene.rename("box", "crate");
const std::string copy = scene.duplicate("crate", x_copy);  // "crate_2". Also a whole robot, by its root body
scene.set_shape("crate", SHAPE::CYLINDER, {0.05, 0.1, 0});  // the mass stays the same
scene.scale("mug", 1.5);                                    // also with meshes, or {2, 1, 1}, along its axes. Its density stays the same
scene.set_color("crate", {0, 0.5, 1, 1});                   // also a body of a robot, or only one of its geometries
scene.set_mass("crate", 0.5);                               // also with several parts, which keep their shares, e.g., of add_asset()
scene.set_body("crate", BODY::KINEMATIC);                   // in edit_scene(), it stays where it is now
```

- `set_shape()` and `set_body()` are for bodies with one geometry, as those of `add_box()` (with more, see [Links with several shapes](#links-with-several-shapes)), and `scale()` for those without joints. `set_body()` is not for
  a body that is moved by joints.
- If two elements of different types have the same name, the last argument chooses one:
  `scene.remove("target", SceneBuilder::ELEMENT::SITE)`.
- `rename()` and `remove()` are also for the [joints and the actuators](#making-a-robot), and `remove()` for the welds and the connections. `duplicate()` copies them with their body.
- To move or change a site, a camera or a light of a loaded scene, `sim.set_site_properties()`, `sim.set_camera_properties()` and
  `sim.set_light_properties()` are faster: they do not recompile it.

## Cutting an object

![An arm cuts a watermelon in slices with a knife](_static/slicing.jpg)

`cut_object()` divides an object of the loaded scene with a plane, as a knife or a saw, also while the simulation runs:

```cpp
// The plane that a blade has as the x and y axes of its pose: its normal n, and the distance to the origin along it
const DQ x = sim.get_site_pose("blade");
const DQ n = rotation(x)*k_*conj(rotation(x));
const std::string slice = sim.cut_object("bread", n + E_*dot(translation(x), n));  // "bread_2"
sim.cut_object("melon", i_ + E_*0.5, {0.9, 0.2, 0.2, 1});                          // the plane x = 0.5 m, and the color of the inside
```

- The part to which the normal points is a new object, whose name it returns, and which is free also if the object is fixed. The rest keeps
  the name. Both can be cut again.
- They share the mass by their volumes, and go on with the velocity that they had. They also keep the material, the layer, and what the
  [pens](visualization.md#pens) drew on them.
- It returns an empty string if the plane does not cross the object, or only takes a crumb, too small to be simulated.
- **What can be cut:** the bodies without joints, made of boxes, spheres, capsules, cylinders, ellipsoids and meshes, one or several, as those
  of `add_asset()`. Not the robots, the floor, the terrains nor the SDF.
- **The contacts** of each piece are those of its convex hull, as with any mesh: half a cup collides as if it were full.
- **There is no force** when it cuts: call it when the blade has crossed the object. The blade must not collide with it (`set_collisions()`).
- `reset_simulation()` makes the object whole again and removes the pieces. `save_model()` saves them, as meshes in the XML file, that the
  `simulate` of MuJoCo also opens.
- A [recording](simulation.md#record-and-replay-a-simulation) goes on after a cut. Each one adds the model to the file again.
- As an edit, it recompiles the scene: some tens of milliseconds in a simple scene. Call it from the main thread.

The example [`slicing`](examples.md) cuts a watermelon in slices with an arm.

## Editing a scene while it runs

`edit_scene()` edits the loaded scene with the same methods, also while the simulation runs in real time. The state is
kept: the scene changes without a reset, and new objects and robots start at their home configuration.

```cpp
sim.start_simulation();
...
sim.edit_scene([&](SceneBuilder& scene) {
    scene.add_sphere("ball_2", x, 0.04, BODY::FREE);
    scene.remove("ball_1");                                     // objects, sites, lights, the floor
    scene.add_robot(GenericManipulatorRobot::description(), "arm2_", x_arm2);
});
sim.edit_scene([](SceneBuilder& scene) { scene.remove("arm2_base"); });  // a robot, by its root body
```

- It works with any loaded model (from a file, from memory, or built), and keeps its "home" keyframe up to date.
- Edits are checked before they are applied: if one makes the scene invalid (e.g., a name already in use), or the
  function throws, the scene is left unchanged and the exception is rethrown.
- An edit recompiles the whole scene: about 10 ms with the scenes made of primitive shapes, but much longer with large
  meshes (e.g., about 260 ms to add a Unitree Z1 of mujoco_stage_robots to a running scene, and about 190 ms to
  add a ball to a scene with three of them). A real-time simulation keeps running: it waits while the model is recompiled (most of that time) and then
  catches up. The commands, the site poses set with `set_site_pose()`, the camera and the reference frames are kept.
- Something that was removed can be added again with the same name or prefix, also in the same edit. It is new: it starts
  at its home configuration, without the commands and harnesses of the old one.
- Call it from the main thread. A controller in another thread can go on: its calls wait for the new model
  (see [Threads of your program](simulation.md#threads-of-your-program)).

> **Recommendation:** build the scene before starting the control loop, and do not edit it while the loop runs.
> Editing on the go is possible, but each edit stalls the simulation while the model is recompiled (longer with
> meshes), and the controller sees a pause and a jump. Use edits for setup steps, and between experiments. To move
> objects during the loop, use `KINEMATIC` bodies with `set_body_pose()`, which take microseconds.

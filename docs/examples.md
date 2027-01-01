# Examples

The shortest ones, with a single idea each, are the [basic examples](https://juanjqo.github.io/mujoco_stage/basic_examples.html), in
`examples/basics`. These are the complete ones.

They are built with the library. To run them:

```shell
cd ~/git/mujoco_stage/build/examples
./joint_control
./site_poses
./reference_frames
./floating_base
./twist_open_loop
./scene_builder
./force_sensor
./save_signals
./record_and_replay
./dodge_ball
./flying_kick
./demo
./stress_demo
./christmas
./welding
./candles
./sun_earth_moon
./solar_system
./tennis_racket
./free_flying_robot
```

| Example | What it shows |
|---|---|
| [`joint_control`](../examples/joint_control.cpp) | Real-time simulation with a 500 Hz control loop: sinusoidal joint references tracked by position actuators. A [ghost](visualization.md#ghosts), a transparent copy of the arm, shows the reference, so that the delay is seen; prints joint positions, velocities, torques and the real-time factor |
| [`site_poses`](../examples/site_poses.cpp) | Moves a free-standing `target` frame with `set_site_pose` and reads the `end_effector` frame with `get_site_pose` |
| [`reference_frames`](../examples/reference_frames.cpp) | Draws desired, measured and fixed reference frames, the desired path, and the trail of the end effector |
| [`floating_base`](../examples/floating_base.cpp) | A quadruped starts from its `home` keyframe, rocks its trunk with the leg actuators and gets pushed with `set_base_twist`; the camera follows it |
| [`sensors`](../examples/sensors.cpp) | Reads sensors in real time: the IMU of a quadruped, touch sensors on its feet and a rangefinder under its trunk while it bobs up and down, and a force/torque sensor on the wrist of an arm |
| [`force_sensor`](../examples/force_sensor.cpp) | An arm pushes a box on the floor to both sides, with a paddle on its flange and a force/torque sensor between them. [Plots](gui.md#plots) of the force of the sensor, and of the force that pushes the box, which is similar to its friction with the floor while it slides. [Arrows](visualization.md#arrows) in front of the box show both, with their values in [texts](visualization.md#texts). A floating window shows the images of a [camera](sensors_and_cameras.md#cameras) on the end effector |
| [`save_signals`](../examples/save_signals.cpp) | The shortest way to [save data in a `.csv` file](simulation.md#signals-in-a-csv-file): an arm follows a circle without a window, and only its joints, the pose of its end effector and two signals of the controller are saved |
| [`record_and_replay`](../examples/record_and_replay.cpp) | [Records a simulation and replays it](simulation.md#record-and-replay-a-simulation). First, without a window, an arm knocks down a wall of boxes, and the simulation is recorded in `record_and_replay.mjrec`. Then the file is read: its joints and sensors, the instant of the strongest hit, and its signals in a `.csv` file. The window shows it in real time, and that hit in slow motion. `./record_and_replay experiment.mjrec` replays any other recording |
| [`dodge_ball`](../examples/dodge_ball.cpp) | A machine throws tennis balls, which leave [rings in the air](visualization.md#trajectories), at a humanoid driven by torques: it bends backwards to dodge them, one hits its leg, and it falls on its back. It is simulated without a window and recorded in `dodge_ball.mjrec`; then the recording is shown, 20 times slower while the balls pass, with the camera going around the humanoid, and then backwards. `./dodge_ball headless` only records it. You can also [see the recording in your browser](https://juanjqo.github.io/mujoco_stage/live/dodge_ball.html), from any side |
| [`flying_kick`](../examples/flying_kick.cpp) | A humanoid jumps while it turns, opens its arms, and kicks a ball in the air against a wall of cardboard boxes, on a football pitch. The joints are driven by torques; only the jump and the throw of the ball are pushes, given with `set_base_twist()`. First it looks for the best throw: it goes back to that instant again and again with `get_state()` and `set_state()`, to try 63 of them. That one is recorded in `flying_kick.mjrec` and shown, 40 times slower while the humanoid is in the air, with the camera going around it. When the ball reaches the wall, there is [confetti](visualization.md#confetti). `./flying_kick headless` only records it |
| [`cameras`](../examples/cameras.cpp) | Renders two cameras while the simulation runs: one on the trunk of a quadruped (RGB and depth, 30 Hz) and one fixed in the world (FAST quality, 10 Hz); draws what the quadruped sees as a [point cloud](visualization.md#point-clouds), with colors that show the distance; writes their latest images to PPM files once per second. Also in HEADLESS mode (`./cameras headless`) |
| [`scene_builder`](../examples/scene_builder.cpp) | Builds a scene in code (a table, two quadrupeds, an arm and a kinematic block moved with `set_body_pose`) and edits it while it runs in real time: a ball is dropped every 2 s and the oldest is removed; the arm's kinematics, moved to where it was placed, are drawn on its end effector |
| [`gui`](../examples/gui.cpp) | The GUI of the viewer with a scene built in code (an arm, a quadruped, a rangefinder, a camera and free objects): select bodies to see their poses, watch the joints and sensors, change the visualization options, and pause, step and reset the simulation from the menu bar. [Cappy](gui.md#cappy-the-assistant) says when the crate falls |
| [`mobile_manipulator`](../examples/mobile_manipulator.cpp) | An arm on a differential-drive base: the hand follows a path much larger than the reach of the arm. A single controller, with the whole-body model of DQ Robotics (`DQ_WholeBody`) and the constraint of the wheels, moves the wheels and the joints of the arm |
| [`demo`](../examples/demo.cpp) | Several robots in a warehouse (the asset `environment_warehouse_a`), each with its controller: a humanoid driven by torques bends its knees and moves its hands, with its support polygon and center of mass; two arms follow a circle and a figure of eight with kinematic control; two quadrupeds trot around them; a mobile manipulator drives at their side while its hand follows a figure of eight. With reference frames, desired paths, trails and [plots](gui.md#plots). The window is drawn with the [realistic images](gui.md#realistic-images) if they are available; `./demo classic` uses the renderer of MuJoCo, faster without a GPU |
| [`stress_demo`](../examples/stress_demo.cpp) | How many humanoids does your computer simulate in real time, with a timestep of 1 ms? It fills the scene with `GenericHumanoidRobot`, each one with its 29 joints driven by torques, measures the real-time factor, and starts with 10 and adds 10 more each time, until it finds the limit (about a minute, depending on the computer). `./stress_demo 40` runs only that number, and `./stress_demo headless` measures without the window |
| [`christmas`](../examples/christmas.cpp) | A humanoid with a Christmas hat rides a sled around a Christmas tree, while it snows. Nine quadrupeds with antlers pull it, and the first one has a red nose. Nothing else moves the sled: they trot, tied with ropes that only pull ([tendons](https://mujoco.readthedocs.io/en/stable/XMLreference.html#tendon) of MuJoCo). It shows how to dress a robot with meshes added to its bodies, and how to add to the XML of a scene what `SceneBuilder` does not have. The snowy forest and the reindeer were [made for it](../examples/models/christmas_scene/README.md), for the [realistic images](gui.md#realistic-images), which draw the window if they are available; `./christmas classic` uses the renderer of MuJoCo, faster without a GPU |
| [`welding`](../examples/welding.cpp) | An arm carries a welding torch along the joint of two plates, with [sparks, smoke](visualization.md#smoke-and-sparks) and a red-hot seam, which is a trail. They are only drawn: there is no heat, and nothing joins the plates |
| [`candles`](../examples/candles.cpp) | An arm with a torch lights five candles, one by one, with [flames](visualization.md#flames). A candle lights up when the tip of the torch reaches its wick. The flames are only drawn: there is no heat |
| [`laser_cutting`](../examples/laser_cutting.cpp) | An arm cuts a square out of a plate with a [laser](visualization.md#lasers), and the piece falls. The laser is only drawn: the piece was apart from the start, held by a weld |
| [`marker`](../examples/marker.cpp) | An arm draws roses with a marker, a [pen](visualization.md#pens), on a disc that turns |
| [`slicing`](../examples/slicing.cpp) | An arm cuts a watermelon in slices with a knife. [`cut_object()`](scene_builder.md#cutting-an-object) divides it, and each slice is another object, that falls on the board |
| [`sun_earth_moon`](../examples/sun_earth_moon.cpp) | Is Newton's law of universal gravitation right? The Sun, the Earth and the Moon, with their real masses, distances and speeds, in a scene without gravity: the attraction between them is applied with `set_external_wrench()` before each step, and `set_base_twist()` gives them their initial velocities. The program measures how long a year and a month are, and compares them with the real ones. The torque of the wrench keeps the same side of the Moon towards the Earth. Only the drawing is not real: the bodies are larger, and the Moon is farther from the Earth. `./sun_earth_moon classic` uses the renderer of MuJoCo. [Cappy](gui.md#cappy-the-assistant), dressed as Newton, tells the results |
| [`solar_system`](../examples/solar_system.cpp) | The Sun and its eight planets, in the same way: with their real masses, distances and speeds, and only the attraction between all of them, from which the ellipses of Kepler and the year of each planet result. The drawing shows the square roots of the distances and of the sizes, so that they all can be seen: move the camera closer to see the rings of Saturn. `./solar_system classic` uses the renderer of MuJoCo. [Cappy](gui.md#cappy-the-assistant), dressed as Newton, tells the year of each planet. You can also [try it in your browser](https://juanjqo.github.io/mujoco_stage/live/solar_system.html), and make the Sun up to 500 times heavier, so that the planets fall into it |
| [`tennis_racket`](../examples/tennis_racket.cpp) | The Dzhanibekov effect, also called tennis racket theorem or intermediate axis theorem: three rackets float without gravity, each one turning about a different axis of inertia. The one with the intermediate inertia turns over again and again, although nothing touches it, as the equations of Euler say: the program compares the time between two turns with their exact solution. It uses the RK4 integrator, which keeps the angular momentum. [Cappy](gui.md#cappy-the-assistant), dressed as Newton, tells what happens. You can also [try it in your browser](https://juanjqo.github.io/mujoco_stage/live/tennis_racket.html) |
| [`free_flying_robot`](../examples/free_flying_robot.cpp) | A cup of coffee flies to a desired pose between ten spheres, without touching them or the floor. [Zones](visualization.md#zones) show the safe distance of each sphere, in red while its constraint is active. The cup is a free-flying robot, whose configuration is a unit dual quaternion, and a quadratic program gives its twist, with a vector field inequality for each sphere. It is solved with qpOASES ([`marinholab::solvers::qpoases`](https://github.com/MarinhoLab/solver-qpoases)). A camera flies behind the cup. Move the spheres or the target with the gizmo, and the cup reacts. It is the [example of DQ Robotics](https://github.com/dqrobotics/cpp-examples/pull/17) for CoppeliaSim, in mujoco_stage. [Cappy](gui.md#cappy-the-assistant) says when the coffee is served |
| [`realistic_images`](../examples/realistic_images.cpp) | The same scene with both renderers: an arm and objects made of gold, steel, plastic and rubber. It writes an image with each one and a video with [Filament](gui.md#realistic-images), which needs Vulkan on Linux |
| [`laboratory`](../examples/laboratory.cpp) | A room made for the [realistic images](gui.md#realistic-images): concrete, oak, steel, brick, glass, leather, gold... with a bench by the window. `./laboratory ~/git/mujoco_stage_robots/models/umirobot/umirobot_metal.xml` also puts on it a UMIRobot of aluminium that moves, whose model is in [mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots). It saves `laboratory.png`, and shows the room in the window. The model was [made in Blender](../examples/models/laboratory_scene/README.md). It needs Filament, and Vulkan on Linux |
| [`twist_open_loop`](../examples/twist_open_loop.cpp) | Stepped simulation in real time, with `wait_for_next_cycle()`: commands a floating box with constant twists (no feedback) in `WORLD_FRAME` and `BODY_FRAME`, before every step: rise, orbit the world z axis, spin in place, drive in a circle, descend |

All the examples, except `save_signals`, show the [GUI](gui.md), if the library was built with it. The first three
examples use `GenericManipulatorRobot`, a generic 6-DoF arm, `floating_base` uses
`GenericQuadrupedRobot`, `force_sensor`, `save_signals` and `record_and_replay` use the arm, `scene_builder` and `gui` use both, `mobile_manipulator` uses
`GenericManipulatorRobot` on a `GenericDifferentialRobot`, `demo` uses all of them and `GenericHumanoidRobot`, `welding`, `candles`, `laser_cutting`, `marker` and `slicing` use the arm, `christmas` uses the humanoid and the quadruped, and `dodge_ball`, `flying_kick` and `stress_demo` use only the humanoid. They are from the
[robots library](robots.md), so they need no model files.
`twist_open_loop` uses [`examples/models/floating_box.xml`](../examples/models/floating_box.xml), a box with gravity
compensation, which is copied next to the executables at build time.

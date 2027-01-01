# Simulation and robot state

How to run a simulation, and to read and command the joints, the sites and the bases of the robots.

## Real time and stepped simulation

There are two ways to run the simulation. In both, a viewer thread draws the window at 60 Hz, so there is nothing to
render; just call `should_close_window()` regularly from the main thread (e.g., as the loop condition), since GLFW
only processes the window events (mouse, resize, close) there.

| | Real time: `start_simulation()` ... `stop_simulation()` | Stepped: `trigger_next_simulation_step()` |
|---|---|---|
| Who advances the time | A physics thread, which keeps the simulation time equal to the wall-clock time | Your program, one timestep per call |
| Your loop | Runs at [its own rate](#the-rate-of-your-loop) (e.g., 500 Hz), like the control loop of a real robot | Must pace itself if it should run in real time; otherwise the simulation runs as fast as possible |
| Getters (`get_*`) | Read the state published after the last step: they never wait for a step (about 1 µs) | Read the current state |
| Commands (`set_joint_target_*`) | Applied before the next step | Applied at the next `trigger_next_simulation_step()` |
| Teleports (`set_joint_positions`, `set_base_pose`, `reset_simulation`, ...) | Take effect at once (they wait for the step in progress) | Take effect at once |
| Use it for | Demos, teleoperation, controllers that will run on a real robot | Deterministic experiments, CI, per-step control |

If the computer cannot keep up, the real-time simulation runs as fast as it can; `get_real_time_factor()` and the
window overlay show the simulated time per wall-clock time. `trigger_next_simulation_step()` throws while the
simulation runs in real time, and `load_model()` stops it.

In stepped mode, nothing slows the loop down: without pacing, the simulation runs as fast as the computer allows. To
step it in real time, end each cycle with `wait_for_next_cycle()`, as in [`twist_open_loop`](../examples/twist_open_loop.cpp),
or use `start_simulation()`.

### The rate of your loop

The shortest way is `run()`, which starts the simulation in real time and calls your function at a frequency, in Hz, until the window is closed:

```cpp
sim.run(500, [&]()
{
    sim.set_joint_target_positions(joints, controller(sim.get_joint_positions(joints)));
});
```

- It does not return until the loop ends, and then it stops the simulation. `sim.stop_simulation()`, in your function, ends it too. **Without a window, this is the
  only way to end it**, besides an exception.
- The pause of the GUI does not end it: your function is still called.
- If your function throws an exception, the simulation stops and your program receives it.

To write the loop yourself, `set_control_period()` says how often it runs, and `wait_for_next_cycle()`, at the end of each cycle, waits until the next one:

```cpp
sim.start_simulation();
sim.set_control_period(0.002);  // seconds: 500 Hz
while (!sim.should_close_window())
{
    sim.set_joint_target_positions(joints, controller(sim.get_joint_positions(joints)));
    sim.wait_for_next_cycle();
}
sim.stop_simulation();
```

- It waits for what is left of the period, so the time that your controller takes does not make the loop slower. If a cycle takes longer than the
  period, the next one starts at the next multiple of it.
- Without `set_control_period()`, the period is the [timestep](#timestep) of the model. In stepped mode, this is real time.
- It is the time of the clock: the loop goes on while the simulation is paused in the GUI.
- It is optional: to run as fast as possible, or to follow another clock, such as that of a robot, write the loop without it.
- Call it from one thread, that of the loop.

### Threads of your program

A controller can run in its own thread. From any thread, also while the main one edits the scene (with `edit_scene()` or in the GUI) or loads
another one:

- **Read and command the robots:** the joints and their dynamics, the bases, the bodies, the sites, the sensors, the images of
  the cameras, the contacts, the distances, the centers of mass, the support polygons, the harnesses, the welds and the wrenches.
- **Save, restore and reset the state:** `get_state()`, `set_state()` and `reset_simulation()`.

These calls wait while the model is replaced: some milliseconds, or more with large meshes. After it, the names are the same,
but what was removed is not found, and the method throws an exception. `load_model()` also stops the simulation.

Call from the main thread those of the window, `load_model()`, `edit_scene()`, and `start_simulation()` and `stop_simulation()`.

A [plugin](plugins.md#plugins-with-threads) can have a thread that is paused while the model is replaced, or a controller that runs
[before each step](plugins.md#controllers-before-each-step).

## Integrator

It computes the velocities and the positions after each step. `set_integrator()` changes that of the loaded model, also while the
simulation runs, and the scene builder has the same function for a new scene:

```cpp
sim.set_integrator(SceneBuilder::INTEGRATOR::RK4);
```

- **`IMPLICITFAST`**, the default of the scene builder: stable with stiff actuators, damping and contacts. Use it for robots.
- **`RK4`**: computes the forces four times per step. It is slower, but much more accurate for smooth motions without contacts, such as
  a body that turns freely in space. In [`tennis_racket`](../examples/tennis_racket.cpp), it keeps the angular momentum, which slowly
  changes with the other ones.
- **`EULER`**: the default of MuJoCo, so that of the files that do not have one.
- **`IMPLICIT`**: as `IMPLICITFAST`, with more terms in its derivatives. It is slower.

These integrators are part of MuJoCo: this library only selects one of them. Its documentation has
[their equations](https://mujoco.readthedocs.io/en/stable/computation/index.html#integrators) and
[how to choose the integrator and the timestep](https://mujoco.readthedocs.io/en/stable/computation/index.html#gechoosingtimestepintegrator).

## Timestep

It is the simulated time of each step, 0.002 s by default. `set_timestep()` changes that of the loaded model, also while the simulation
runs, and the scene builder has the same function for a new scene:

```cpp
sim.set_timestep(0.001);
```

With a smaller one, the simulation is more accurate and more stable, e.g., with stiff contacts, but it needs more steps for the same
time. If the computer cannot keep up with real time, `get_real_time_factor()` is below 1. See
[how to choose the timestep and the integrator](https://mujoco.readthedocs.io/en/stable/computation/index.html#gechoosingtimestepintegrator) in the documentation of MuJoCo.

In stepped mode, each `trigger_next_simulation_step()` advances the new timestep: change also the period of your loop, if it has one.

The **Physics** panel of the [editor](gui.md#editor) changes the integrator and the timestep. In a program, its code decides them.

## Save and restore the state

`get_state()` keeps an instant of the simulation, and `set_state()` goes back to it as many times as you want. For example, to
compare two controllers from just before a grasp:

```cpp
const auto before_grasp = sim.get_state();
run(controller_a);
sim.set_state(before_grasp);
run(controller_b);
```

- **What it has:** the time, the joints, the floating bases, the kinematic bodies, the sites, the commands of the actuators, the
  welds, the external wrenches and the harnesses. The properties of the scene (masses, colors, lights, ...) are not part of it.
- **Exact repetitions:** in stepped mode, the same commands from the same state give exactly the same motion, since MuJoCo is
  [deterministic](https://mujoco.readthedocs.io/en/stable/computation/index.html#reproducibility). In real time, the commands arrive at slightly different steps each time, so the motions are similar but not equal.
- **After `edit_scene()`:** the state is restored by the names of the elements, and the new ones stay as they are.
- **In another object:** a second `Simulator` with the same scene can start from the state, e.g., a headless one to
  predict the motion.
- The plots and the trails start again, as after a reset. The state is in memory: to keep a simulation in a file,
  [record it](#record-and-replay-a-simulation).

In the GUI, F5 saves the state and F9 goes back to it.

## Record and replay a simulation

A recording keeps a simulation in a file, to see it again later as if it was running:

```cpp
sim.start_state_recording("experiment.mjrec");
run(controller);                       // stepped or in real time
sim.stop_state_recording();

sim.load_state_recording("experiment.mjrec");   // in this program or in another one: the file has the model
sim.start_simulation();                         // replay it in real time
```

It is not a video: it has the state of each step, with the commands and the forces. The replay computes each step again from
the recorded state, so the contacts, the forces, the sensors, the cameras, the plots and the trails are also those of that
instant, and errors do not add up. You can look at it from another point of view, plot a joint that you did not plot, or read what you
forgot to read, with the same functions as in a simulation.

| Function | What it does |
|---|---|
| `start_simulation()`, `stop_simulation()`, `trigger_next_simulation_step()`, `reset_simulation()` | Play it, pause it, one step, go back to the beginning |
| `set_replay_time(seconds)` | Go to any instant, from the beginning of the recording |
| `set_replay_speed(speed)` | For example 0.25 (slower), 4 (faster) or -1 (backwards) |
| `end_replay()` | Leave the recording, and simulate from the instant shown |

- **The commands have no effect** in a replay, nor the teleports and the forces, so the program that made the recording can also
  replay it. The **Messages** panel says so once. The scene cannot be edited.
- **Also recorded:** what the program gives to `plot()` and `log_message()`, its reference frames, its trajectories, the
  harnesses, the [smoke, the sparks](visualization.md#smoke-and-sparks), the [flames](visualization.md#flames), the [confetti](visualization.md#confetti), the [lasers](visualization.md#lasers), what the [pens](visualization.md#pens) draw, the [arrows](visualization.md#arrows), the [texts](visualization.md#texts), the [zones](visualization.md#zones), the [ghosts](visualization.md#ghosts), the [point clouds](visualization.md#point-clouds) and the [layers](visualization.md#layers). **Not recorded:** the point of view, and the changes of
  the colors, the lights and the cameras after the start.
- **What was hidden is also recorded.** The layers are hidden and shown as in the simulation, but you can show one that was hidden, or
  hide another one, with the panel **Layers** or `set_layer_visible()`. It stays like that until the end of the replay.
- **Cost:** some tenths of a microsecond per step, since another thread writes the file. One minute at 500 Hz takes about 7 MB for
  a UR5e and 35 MB for a Unitree G1, plus the meshes of the model.
- **If the disk is too slow**, a simulation in real time does not wait: after about 10 s of delay, steps are left out, and the **Messages**
  panel says how many. In stepped mode, the program waits, so that nothing is lost.
- **`edit_scene()`, `set_timestep()` and `load_model()` end the recording**, with a warning. What was recorded until then can be
  replayed, also if the program crashes. [`cut_object()`](scene_builder.md#cutting-an-object) does not end it: the replay changes the scene at
  that instant, in the main thread, so call `should_close_window()` in its loop. The versions before 2.34.0 cannot replay a file with cuts.
- After a jump, the plots and the trails show the last 10 s before that instant.
- After `end_replay()`, the wrenches of `set_external_wrench()` are not applied any more: give them again.
- The exact values need the same version of MuJoCo. With another one, the replay is similar.
- **Each file says which version recorded it:** that of this library, its commit, if it was built from a clone of the repository,
  and that of MuJoCo. If a future version cannot replay it, the error gives them, to know which one to use. The oldest files only
  have the version of MuJoCo.

### Signals in a .csv file

```cpp
Simulator::export_state_recording("experiment.mjrec", "experiment.csv");
```

The file has a row per step, with the time, and the joints, the floating bases, the sensors and the signals of `plot()` in that same
step, with all their digits. It is written after the simulation, so it does not slow it down. To choose what it has:

```cpp
Simulator::RecordedSignals signals;
signals.joints = {"joint1", "joint2"};
signals.sites = {"end_effector"};
signals.every = 10;                     // one row every 10 steps
Simulator::export_state_recording("experiment.mjrec", "experiment.csv", signals);
```

What MuJoCo does not have, e.g., the output or the error of a controller, is also saved if the program gives it to `plot()`, with or
without a window: `sim.plot("u", u)` gives the columns `u[0]`, `u[1]`, ..., with `signals.plots = {"u"}`. The commands of the actuators
are already in the joints.

Two examples: [`save_signals`](../examples/save_signals.cpp) only saves some data in a `.csv` file, and
[`record_and_replay`](../examples/record_and_replay.cpp) also reads the recording and shows it in the window.

In the GUI, all this is in the **Capture** menu (see [Replay](gui.md#replay)).

## Window and headless mode

```cpp
Simulator windowed;  // opens a 1280x920 window with the GUI, titled with the model name and the version
Simulator custom(Simulator::DISPLAY::WINDOW, "My simulation", 1920, 1080);
Simulator headless(Simulator::DISPLAY::HEADLESS);  // no window, no display needed
```

In headless mode, no window is opened and `should_close_window()` always returns `false`, so the same simulation loop
works in both modes. Real-time and stepped simulation work in both.

## Joint commands and actuators

The `set_joint_target_*` methods write to the MuJoCo [actuator](https://mujoco.readthedocs.io/en/stable/modeling.html#actuators) (`d->ctrl`) attached to each joint, so their meaning
depends on the actuator defined in the XML:

| Method | Expected actuator |
|---|---|
| `set_joint_target_positions` | [`<position>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-position) (as in the example manipulator), or [`<general>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-general) with an affine bias |
| `set_joint_target_velocities` | [`<velocity>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-velocity) |
| `set_joint_target_forces` | [`<motor>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#actuator-motor) |

A step takes the commands of all the joints of a call or none, also in real time. If a joint does not exist, or a value
is not finite, the call throws and the previous commands stay.

`set_joint_positions` is different: it teleports the joints by writing `qpos` directly, bypassing the dynamics. Use it
for initialization and resets, not for control.

## Dynamics of the joints

```cpp
const MatrixXd M = sim.get_mass_matrix(joints);           // M(q)
const VectorXd h = sim.get_joint_bias_forces(joints);     // C(q, q_dot)*q_dot + g(q)
const VectorXd g = sim.get_joint_gravity_forces(joints);  // g(q)
```

They are the terms of `M(q)*q_dot_dot + h(q, q_dot) = tau`, computed by MuJoCo for the current state (see its
[general framework](https://mujoco.readthedocs.io/en/stable/computation/index.html#general-framework)): use them to compare
with your own dynamic model, or in a controller. For example, with `<motor>` actuators, `tau = M*u + h` gives the joints the
accelerations `u`.

- `M` includes the [`armature`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-joint-armature) of the joints in the XML model (the inertia of the rotors), which adds to its diagonal.
- `h` does not include the damping, the friction and the springs of the joints, nor the contacts: they are part of `tau`.
- The rows and columns are those of the given joints, in the same order. For a floating base, those of the base are not
  included.

## Sites

`get_site_pose` and `set_site_pose` work with [sites](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-site),
which are frames with no physics. They are useful as end-effector frames or as visual targets. `set_site_pose` stores
the pose relative to the site's parent body: a site in the `worldbody` stays fixed in the world, and a site on a robot
link moves with that link. The generic manipulator of the robots library
([`generic_manipulator.xml`](../robots/models/generic_manipulator/generic_manipulator.xml)) has both kinds:

```xml
<worldbody>
  <!-- a free-standing visual target -->
  <site name="target" type="sphere" size="0.03" rgba="1 0 0 0.5" pos="0.4 0 0.4"/>
  ...
      <body name="link6" pos="0 0 0.10">
        <!-- a frame attached to the last link -->
        <site name="end_effector" pos="0 0 0.06" size="0.01"/>
```

Site frames are drawn in the viewer by default, each one with the size of the shape of its site; hide them with `set_site_frame_view(false)`, or **Visualization > Site axes** in the GUI.
The [editor](gui.md#editor) starts without them: a site is only its shape, and the selected one has its axes.

## Floating-base robots

Humanoids, quadrupeds and free objects have a floating base: a body with a [free joint](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-freejoint).
A free joint has 7 positions and 6 velocities, so it is not handled by the joint methods (they throw if you pass it).
Instead, address the base by the name of its body, which also works for unnamed free joints (`<freejoint/>`, as in most
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) robots):

```cpp
sim.load_model(GenericQuadrupedRobot::description().model);  // see the robots library (robots.md)
sim.reset_simulation("home");        // most legged robots need a standing keyframe to start
sim.set_camera_tracking("trunk");    // keep the robot in view

std::vector<std::string> bases = sim.get_floating_base_names();  // {"trunk"}
std::vector<std::string> joints = sim.get_joint_names(true);     // only the hinge/slide joints of the limbs

DQ x_base = sim.get_base_pose("trunk");     // pose of the base in the world
DQ xi_base = sim.get_base_twist("trunk");   // twist of the base in the world frame
VectorXd q = sim.get_joint_positions(joints);
DQ x_foot = sim.get_body_pose("FL_calf");   // any body, e.g., a foot or a hand
```

`x_base` and `q` are the full configuration of the robot: for instance, use `x_base` as the reference frame of the
`DQ_SerialManipulator` of each leg.

`set_base_pose` and `set_base_twist` write the state directly, like `set_joint_positions`. For a robot that moves
through its own actuators and contacts (a legged robot), use them only for initialization, resets or disturbances.
A body without dynamics of its own (e.g., a free-flying object with gravity compensation) can be commanded with a
twist in every step, as in the [`twist_open_loop`](../examples/twist_open_loop.cpp) example.

### Reference frame of the twist

`get_base_twist` and `set_base_twist` take an optional `Simulator::REFERENCE_FRAME` that sets the frame of
the twist.

```cpp
using RF = Simulator::REFERENCE_FRAME;
const DQ x = sim.get_base_pose("box");
const DQ p = x.translation();

// velocities -> twist
sim.set_base_twist("box", w + E_*(p_dot + cross(p, w)));                  // w, p_dot in the world frame
sim.set_base_twist("box", w_body + E_*p_dot_body, RF::BODY_FRAME);        // w_body, p_dot_body in the body frame

// twist -> velocities
const DQ xi = sim.get_base_twist("box");                                  // same as RF::WORLD_FRAME
const DQ w_measured = xi.P();
const DQ p_dot_measured = xi.D() - cross(p, w_measured);

const DQ xi_body = sim.get_base_twist("box", RF::BODY_FRAME);             // equals Ad(conj(x), xi)
const DQ w_body_measured = xi_body.P();
const DQ p_dot_body_measured = xi_body.D();
```

MuJoCo stores the velocity of a free joint (`qvel`) in a third, [mixed form](https://mujoco.readthedocs.io/en/stable/overview.html#floating-objects): the linear velocity of the body origin in
the world frame, followed by the angular velocity in the body frame. The simulator converts it, so you never need to
handle `qvel` directly.

## Wrenches of the bodies

They are `f + E_*tau`, a force (N) and a torque (N·m), **expressed in the body frame**, not in the world. The torque is about the
origin of the body:

```cpp
sim.set_external_wrench("box", 5*k_ + E_*(0.1*i_));   // from now on, turning with the box. DQ(0) stops it
DQ w = sim.get_external_wrench("box");                // the one that is applied, or DQ(0)
DQ w_ground = sim.get_contact_wrench("left_foot");    // what touches the body does to it: all the contacts together
```

- `set_external_wrench` works with the bodies that the physics moves: `FREE` objects, floating bases and links of a robot.
- To push in a direction of the world, change its frame in each iteration, since the body turns:

  ```cpp
  const DQ r = sim.get_body_pose("box").P();
  sim.set_external_wrench("box", conj(r)*f*r + E_*(conj(r)*tau*r));   // f and tau in the world
  ```

  [`sun_earth_moon`](../examples/sun_earth_moon.cpp) does it with the attraction between the Sun, the Earth and the Moon.

- `get_contact_wrench` includes everything attached below the body, e.g., the whole robot from its base, but not the contacts
  between its own links. [`get_contacts`](visualization.md#contacts) gives each contact, in the world.
- With `xi_body = sim.get_base_twist("box", RF::BODY_FRAME)`, the power of a wrench is `dot(f, xi_body.D()) + dot(tau, xi_body.P())`.
- A force/torque sensor measures the wrench between a body and its parent, e.g., in a wrist: see `get_wrench()` in
  [Sensors](sensors_and_cameras.md).

## Models in memory

`load_model` also accepts a `Model`: the XML text plus the files it refers to, keyed by their path relative
to the XML as MuJoCo resolves it (including [`<compiler meshdir>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#compiler-meshdir)). Nothing is read from disk, so models can also be
generated or modified at runtime:

```cpp
Model model;
model.name = "robot.xml";
model.xml = R"(<mujoco>
                 <compiler meshdir="meshes"/>
                 <asset><mesh file="link.obj"/></asset>
                 ...
               </mujoco>)";
model.assets["meshes/link.obj"] = link_obj_bytes;  // std::vector<unsigned char>
sim.load_model(model);
```

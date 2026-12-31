# Plugins

These are the plugins of this library. MuJoCo has others, which add actuators, sensors and shapes to its physics: see
[The plugins of MuJoCo](#the-plugins-of-mujoco).

A plugin is an object that adds something to a simulator, e.g., the connection of a robot of the scene to its driver, or to a
network. The library does not know what it does nor what it needs: that stays in your code, which you can use in any program.

Derive a class from `Plugin`, with the methods that you need, and give it to the simulator:

```cpp
#include <mujoco_stage/Plugin.h>

class SpeedPlotter : public mujoco_stage::Plugin
{
public:
    void start(mujoco_stage::Simulator& sim) override { joints_ = sim.get_joint_names(true); }
    void model_changed(mujoco_stage::Simulator& sim) override { joints_ = sim.get_joint_names(true); }
    void update(mujoco_stage::Simulator& sim) override
    {
        sim.plot("speed", sim.get_joint_velocities(joints_).norm());
    }

private:
    std::vector<std::string> joints_;
};
```

```cpp
sim.load_model("my_robot.xml");
sim.add_plugin("speed", std::make_shared<SpeedPlotter>());
sim.start_simulation();
while (!sim.should_close_window())
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
```

| Method | When it is called |
|---|---|
| `start(sim)` | By `add_plugin()` or `load_plugin()`. There is already a model. If it throws an exception, the plugin is not added |
| `stop(sim)` | By `remove_plugin()`, or before the simulator is destroyed. The threads of the plugin must end here |
| `before_model_change(sim)` | Before the model changes: `edit_scene()`, a change in the window, undo and redo, `load_model()`, `load_state_recording()` |
| `model_changed(sim)` | After it, also if the change failed. Names that the plugin uses may have disappeared |
| `update(sim)` | In each `should_close_window()`, also in headless mode |
| `setting_changed(sim, name)` | When one of its [settings](#settings) changed |
| `button_pressed(sim, name)` | When one of its [buttons](#buttons-values-and-drawings) was pressed |
| `before_step(sim)` | [Before each step](#controllers-before-each-step) of the simulation, if `has_before_step()` returns `true` |

All of them are optional, and are called from the main thread, except `before_step()`. The scene can be edited in `start()`, `update()`, `button_pressed()` and
`stop()`, but not in `before_model_change()`, `model_changed()` nor `setting_changed()`. Moving an object, or changing its color in the window, may not change the model: then
the plugins are not told.

If one of them throws an exception (except `start()`, `setting_changed()` and `button_pressed()`), a warning tells it, in the terminal and in the Messages panel, the plugin is
stopped and removed, and the program continues.

## Settings

A plugin can have settings, e.g., the gain of a controller or the address of a robot. They appear in the **Plugins** panel of the window, and are
saved with the scene. Add them in the constructor or in `start()`, and read them with `get_setting()`, which any thread can call:

```cpp
class Controller : public mujoco_stage::Plugin
{
public:
    Controller()
    {
        add_setting("enabled", true);
        add_number_setting("gain", 50.0, 0, 500, "Of the position error (Nm/rad)");
        add_choice_setting("mode", "position", {"position", "torque"});
        add_setting("address", "192.168.1.10");
        add_file_setting("trajectory", "", {".csv"});
    }
    bool has_before_step() const override { return true; }
    void before_step(mujoco_stage::Simulator& sim) override
    {
        const double gain = get_setting("gain").as_double();
        // ...
    }
};
```

The first value gives the type of the setting: `true` or `false`, an integer (`50`), a number (`50.0`) or a text. From your code:

```cpp
sim.set_plugin_setting("controller", "gain", 80.0);
const double gain = sim.get_plugin_setting("controller", "gain").as_double();
```

- **In the panel**, a value that is dragged or written changes when you finish, and Ctrl+Z undoes it.
- **`add_file_setting()`** is for the path of a file, which is a text. The panel has a button to choose it, among those with the extensions that you give
  (all, if there are none). The path can also be written, or come from a scene of another computer, so the file may not exist.
- **`setting_changed(sim, name)`** is for what must be done then, e.g., connecting to another address. It is never called at the same time as
  `before_step()`. If it throws an exception, the setting goes back to its previous value, and the window shows the message.
- **`save_model()` and File > Save write them** in the XML file, as custom texts, which MuJoCo ignores. So its `simulate` and any other program
  open the same file:

  ```xml
  <custom>
    <text name="mujoco_stage_plugin:controller" data="address=192.168.1.10; enabled=true; gain=80; mode=position; trajectory=walk.csv"/>
  </custom>
  ```

- **The file does not load the plugin.** When a plugin with that name is added, now or later, it gets those values. If it never is, they stay in the
  file.
- **When another scene is loaded**, a plugin gets the values of that scene. The settings that the scene does not have stay as they are.

Do not use a setting for a password: anyone with the file can read it.

## Buttons, values and drawings

A plugin can also have these in the **Plugins** panel, above its settings:

```cpp
class RobotDriver : public mujoco_stage::Plugin
{
public:
    RobotDriver()
    {
        add_button("Connect", "To the robot of the setting address");
        add_setting("address", "192.168.1.10");
    }
    void button_pressed(mujoco_stage::Simulator& sim, const std::string& name) override
    {
        // connect to get_setting("address")
    }
    void update(mujoco_stage::Simulator& sim) override
    {
        show_value("battery", battery_, "Of the robot (%)");

        using COLOR = mujoco_stage::PluginDrawing::COLOR;
        mujoco_stage::PluginDrawing drawing(100, 20);
        drawing.add_rectangle(0, 0, battery_, 20, battery_ > 20 ? COLOR::GREEN : COLOR::RED, true);
        drawing.add_rectangle(0, 0, 100, 20);
        show_drawing("charge", drawing);
    }

private:
    int battery_ = 100;
};
```

- **The plugin only tells what it has.** The window draws it, with its own colors and size, so a plugin does not need Dear ImGui.
- **`add_button()`** is for the constructor or `start()`. If `button_pressed()` throws an exception, the window shows the message, and the plugin
  stays. From your code: `sim.press_plugin_button("driver", "Connect")`.
- **`show_value()` and `show_drawing()`** can be called at any time and from any thread. With the same name, the new one replaces the previous one. They
  are not saved with the scene. To see how a value changes, use `sim.plot()`.
- **A `PluginDrawing`** has lines, circles, rectangles and texts. Its size is in the units that you want, and the panel scales it. `x` goes to the
  right, and `y` goes down.
- **`sim.get_plugin_items("driver")`** gives them all, also in headless mode.

The [gamepad](https://github.com/juanjqo/mujoco_stage_plugins/tree/main/gamepad) of mujoco_stage_plugins draws its buttons like this.

## Plugins in a library

A plugin can also be a library of its own, which a program loads while it runs. The program does not have to be built again, nor to know what
the plugin uses, e.g., the driver of a robot. It is also how the [editor](gui.md#editor) gets plugins.

[mujoco_stage_plugins](https://github.com/juanjqo/mujoco_stage_plugins) has some that are ready to build, and a
[tutorial](https://github.com/juanjqo/mujoco_stage_plugins/blob/main/sound/README.md) to write one step by step: it gives sound to the
simulator, with a library that mujoco_stage does not have.

Write `MUJOCO_STAGE_PLUGIN()` once in its code, with the name of the class. Its constructor has no arguments:

```cpp
#include <mujoco_stage/Plugin.h>

class SpeedPlotter : public mujoco_stage::Plugin
{
    // ...
};

MUJOCO_STAGE_PLUGIN(SpeedPlotter)
```

```cmake
cmake_minimum_required(VERSION 3.16)
project(speed_plotter LANGUAGES CXX)

find_package(mujoco_stage REQUIRED)
add_library(speed_plotter MODULE speed_plotter.cpp)
target_link_libraries(speed_plotter PRIVATE mujoco_stage::mujoco_stage)
```

It makes `libspeed_plotter.so` (Windows: `speed_plotter.dll`). To load it from your code, instead of `add_plugin()`:

```cpp
sim.load_plugin("speed", "build/libspeed_plotter.so");
```

In the editor, use **Plugins > Load plugin...** The menu shows the plugins that are loaded, with a mark, and those that were loaded before: a
click removes or loads them. The editor remembers them for the next time, but it does not load any on its own.

- **A plugin runs its code in your program, with all its permissions.** Load only those that you trust. Opening a model or a recording
  never loads a plugin.
- **Build it with the same version of mujoco_stage** that loads it. Only the last number can be different: a plugin built with 2.32.2 is
  loaded by 2.32.5, but not by 2.33.0. Otherwise, it is not loaded, and the error says both versions. On Windows, both must also be Release, or both Debug.
- **After you build a plugin again, start the program again.** Its library stays loaded, also after `remove_plugin()`, and
  `load_plugin()` says so instead of using the old one.
- It is not available if mujoco_stage is a static library (`BUILD_SHARED_LIBS=OFF`).

## Controllers before each step

A controller in its own thread, or in the main loop, reads a state that can be some steps old, and its commands arrive at any time. With
`before_step()`, it runs exactly once before each step, with the current state, and its commands are used in that step. It is what a
controller of torques needs, and the results are the same each time if the program steps the simulation:

```cpp
class Controller : public mujoco_stage::Plugin
{
public:
    void start(mujoco_stage::Simulator& sim) override { joints_ = sim.get_joint_names(true); }
    void model_changed(mujoco_stage::Simulator& sim) override { joints_ = sim.get_joint_names(true); }
    bool has_before_step() const override { return true; }
    void before_step(mujoco_stage::Simulator& sim) override
    {
        const VectorXd q = sim.get_joint_positions(joints_);
        const VectorXd q_dot = sim.get_joint_velocities(joints_);
        sim.set_joint_target_forces(joints_, sim.get_joint_gravity_forces(joints_) - 50*q - 5*q_dot);
    }

private:
    std::vector<std::string> joints_;
};
```

- **It needs `has_before_step()`**, which is asked once, after `start()`.
- **It runs in the thread that steps the simulation:** that of `start_simulation()`, or the one that calls
  `trigger_next_simulation_step()`. Call only the methods that
  [can be called from any thread](simulation.md#threads-of-your-program). Those that edit the scene, load a model or start and stop the
  simulation throw an exception.
- **The simulation waits for it.** If it takes longer than the timestep, the simulation is slower than real time.
- **No step is done without it.** While the model changes, the simulated time stops, and then continues from there. Without these plugins,
  the simulation catches up instead.
- **It is not called in a replay**, which has its own commands.

If it throws an exception, it is not called again, and the simulation continues with the last commands. The main thread calls `stop()`
later, in the next `should_close_window()` or change of the model.

## Plugins with threads

`update()` is as regular as the calls to `should_close_window()`. For something that needs its own rate, start a thread in `start()`, and
end it in `stop()`. It can call the methods of the simulator that
[can be called from any thread](simulation.md#threads-of-your-program).

Pause it while the model changes, so that it does not ask for a joint that was removed. A mutex is enough:

```cpp
void start(Simulator& sim) override
{
    joints_ = sim.get_joint_names(true);
    thread_ = std::thread([this, &sim]() {
        while (!stop_)
        {
            {
                const std::lock_guard<std::mutex> lock(pause_);
                driver_.send(sim.get_joint_positions(joints_));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
}
void before_model_change(Simulator&) override { pause_.lock(); }
void model_changed(Simulator& sim) override
{
    joints_ = sim.get_joint_names(true);
    pause_.unlock();
}
void stop(Simulator&) override
{
    stop_ = true;
    thread_.join();
}
```

The same mutex can protect what `before_step()` uses. But do not hold it in `update()` while you edit the scene or remove a plugin, which wait
for the `before_step()` that is running.

An exception in the thread of a plugin ends the program, as in any other thread: catch those of your driver there.

## Plugins with threads of sas_cpp

The `ThreadManager` of [sas_cpp](https://github.com/MarinhoLab/sas_cpp) calls a function with a fixed period, and mujoco_stage already
uses it for its own threads. The same plugin is shorter with it: `stop()` waits until the function ends, and `start()` can be called again,
so the plugin does not need a mutex, a flag nor a sleep:

```cpp
#include <iostream>
#include <memory>
#include <mujoco_stage/Plugin.h>
#include <mujoco_stage/Simulator.h>
#include <marinholab/sas/core/sas_thread_manager.hpp>

using marinholab::sas::core::ThreadManager;

class RobotConnection : public mujoco_stage::Plugin
{
public:
    void start(mujoco_stage::Simulator& sim) override
    {
        joints_ = sim.get_joint_names(true);
        thread_ = std::make_unique<ThreadManager>("robot", 0.002, [this, &sim]() { send(sim); });  // every 2 ms
        thread_->start();
    }
    void before_model_change(mujoco_stage::Simulator&) override { thread_->stop(); }
    void model_changed(mujoco_stage::Simulator& sim) override
    {
        joints_ = sim.get_joint_names(true);
        thread_->start();
    }
    void stop(mujoco_stage::Simulator&) override { thread_->stop(); }

private:
    void send(mujoco_stage::Simulator& sim)
    {
        try
        {
            driver_.send(sim.get_joint_positions(joints_));
        }
        catch (const std::exception& e)
        {
            std::cerr << "robot: " << e.what() << std::endl;
        }
    }

    Driver driver_;  // that of your robot
    std::vector<std::string> joints_;
    std::unique_ptr<ThreadManager> thread_;  // the last one: it ends before the others are destroyed
};
```

mujoco_stage does not give sas_cpp to the programs and the plugins that use it, so link it too. `find_package(mujoco_stage)` already finds it:

```cmake
find_package(mujoco_stage REQUIRED)
add_library(robot_connection MODULE robot_connection.cpp)
target_link_libraries(robot_connection PRIVATE mujoco_stage::mujoco_stage marinholab::sas::core)
```

- **Do not call `start()` nor `stop()` of the thread in its own function:** it would wait for itself forever.
- **The period is of the real time**, not of the simulated one. For something in each step of the simulation, use
  [`before_step()`](#controllers-before-each-step).
- **On Linux, it can also have a priority and a core of the CPU**, which are the last two arguments:

  ```cpp
  ThreadManager("robot", 0.002, function, ThreadManager::PRIORITY::REALTIME, 2);
  ```

  The priorities `HIGH`, `REALTIME` and `CRITICAL` need permissions of the system. Without them, the thread shows a warning and runs with the
  normal one.

## The plugins of MuJoCo

MuJoCo has its own [engine plugins](https://mujoco.readthedocs.io/en/stable/programming/extension.html#engine-plugins), which are part of the
physics: actuators, sensors, shapes and forces. They are in the `<extension>` of a model, so other programs need them too to open it.

**Those that come with MuJoCo are ready to use.** Load the model as any other, also in the editor:

| Plugin | What it is |
|---|---|
| `mujoco.pid` | An actuator with a PID controller, with limits for its integral and its speed. Command it with `set_joint_target_positions()` |
| `mujoco.sensor.touch_grid` | A touch sensor with many cells. Read them with `get_sensor_data()`. The window draws them, except with Filament |
| `mujoco.sdf.bolt`, `bowl`, `gear`, `nut`, `torus` | Shapes given by a signed distance function, which collide as they are, and not as their convex hull |

For others, load their library before the model:

```cpp
sim.load_mujoco_plugins("plugins/libmy_actuator.so");  // or a folder with some
sim.load_model("robot_with_my_actuator.xml");
```

In the editor, **Plugins > Load plugin...** also opens these libraries.

- They stay until the program ends, and all its simulators can use them.
- They run their code in your program: load only those that you trust.
- If a library has a plugin with a name that is already used, it is not loaded, since MuJoCo would end the program. The previous one stays.
- Build them for the same version of MuJoCo as this library.

| | Plugins of mujoco_stage | Plugins of MuJoCo |
|---|---|---|
| What they add | Drivers, controllers, tools | Parts of the physics |
| Where they are defined | `Plugin.h`, in C++ | `mjplugin.h` of MuJoCo, in C |
| Needed to open the scene | No | Yes, in any program |

# Plugins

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
| `start(sim)` | By `add_plugin()`. There is already a model. If it throws an exception, the plugin is not added |
| `stop(sim)` | By `remove_plugin()`, or before the simulator is destroyed. The threads of the plugin must end here |
| `before_model_change(sim)` | Before the model changes: `edit_scene()`, a change in the window, undo and redo, `load_model()`, `load_state_recording()` |
| `model_changed(sim)` | After it, also if the change failed. Names that the plugin uses may have disappeared |
| `update(sim)` | In each `should_close_window()`, also in headless mode |
| `before_step(sim)` | [Before each step](#controllers-before-each-step) of the simulation, if `has_before_step()` returns `true` |

All of them are optional, and are called from the main thread, except `before_step()`. The scene can be edited in `start()`, `update()` and `stop()`, but not
in `before_model_change()` nor in `model_changed()`. Moving an object, or changing its color in the window, may not change the model: then
the plugins are not told.

If one of them throws an exception (except `start()`), a warning tells it, in the terminal and in the Messages panel, the plugin is
stopped and removed, and the program continues.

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

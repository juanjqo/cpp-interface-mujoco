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

All of them are optional, and are called from the main thread. The scene can be edited in `start()`, `update()` and `stop()`, but not
in `before_model_change()` nor in `model_changed()`. Moving an object, or changing its color in the window, may not change the model: then
the plugins are not told.

If one of them throws an exception (except `start()`), a warning tells it, in the terminal and in the Messages panel, the plugin is
stopped and removed, and the program continues.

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

An exception in the thread of a plugin ends the program, as in any other thread: catch those of your driver there.

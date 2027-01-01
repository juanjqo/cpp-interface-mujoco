# The window of your simulation

What your program can show in its window: visual aids, panels, camera views, and Cappy. They only change the window, not the physics, and they
can also be changed while the simulation runs.

This is for a program that runs a simulation, e.g., with your controller. To make or edit a model, use the [editor](gui.md#editor).

## A complete program

An arm moves, with its frames and its trail, and Cappy says when it is done. Copy it, and remove what you do not need:

```cpp
#include <mujoco_stage/SceneBuilder.h>
#include <mujoco_stage/Simulator.h>
#include <mujoco_stage/robots/GenericManipulatorRobot.h>
#include <cmath>

using DQ_robotics::k_;
using mujoco_stage::SceneBuilder;
using mujoco_stage::Simulator;
using mujoco_stage::robots::GenericManipulatorRobot;

int main()
{
    SceneBuilder scene;
    scene.add_floor();
    const auto robot = scene.add_robot(
        GenericManipulatorRobot::description(), "arm_");

    Simulator sim;
    sim.set_window_maximized(true);  // before load_model()
    sim.load_model(scene.build());
    sim.reset_simulation("home");

    // Visual aids
    using OPTION = Simulator::VIEW_OPTION;
    sim.set_view_option(OPTION::WORLD_AXES, true);
    sim.set_view_option(OPTION::JOINT_AXES, true);
    sim.set_view_option(OPTION::MOVE_GUIDE, true);
    sim.add_trail_trajectory("trail", robot.end_effector_sites.at(0),
                             Simulator::TRAIL_SOURCE::SITE);
    sim.set_headlight_intensity(0.7);  // moves with the view
    sim.set_camera_view({0.4*k_, 2.0, 135, -20});

    // Panels
    using PANEL = Simulator::PANEL;
    for (const PANEL& panel :
         {PANEL::SENSORS, PANEL::VISUALIZATION, PANEL::PROFILER,
          PANEL::MESSAGES, PANEL::PROPERTIES})
        sim.set_panel_visible(panel, false);
    sim.set_panel_visible(PANEL::ASSISTANT, true);  // Cappy

    const auto home = sim.get_joint_positions(robot.joint_names);
    sim.run(500, [&]()
    {
        const double t = sim.get_simulation_time();
        Eigen::VectorXd q = home;
        q(0) += t < 5 ? std::sin(2*M_PI*t/5) : 0;
        sim.set_joint_target_positions(robot.joint_names, q);
        if (t > 5)
            sim.show_assistant_message("The robot finished",
                                       Simulator::MESSAGE::INFO,
                                       Simulator::CAPPY::CELEBRATING);
    });
}
```

![An arm with its joint axes and the trail of its tip, over the axes of the world. Cappy celebrates that the robot finished](images/window_options.jpg)

## Where to put each option

After `load_model()`, which opens the window, and before the loop or in it. The exception is `set_window_maximized(true)`: before `load_model()`, the window
opens maximized.

Without a window (`HEADLESS`), or without the GUI, the options of the panels and of Cappy do nothing, so the same program works.

## Visual aids

```cpp
sim.set_view_option(Simulator::VIEW_OPTION::CONTACT_FORCES, true);
```

These are off at first, unless the table says otherwise:

| `VIEW_OPTION` | What it shows |
|---|---|
| `WORLD_AXES` | The X and Y axes of the world, on the floor |
| `MOVE_GUIDE` | A line to the surface below what you move with the mouse, and its coordinates (see [The move guide](visualization.md#the-move-guide)) |
| `JOINT_AXES` | An arrow on the axis of each joint |
| `CAMERAS`, `LIGHTS`, `SENSORS` | Where those of the model are |
| `PREVIEW_ENVIRONMENT` | A light, a floor and a background, if the model does not have them. Nothing collides with that floor |
| `CONTACT_POINTS`, `CONTACT_FORCES` | Where the bodies touch, and how much they push |
| `CENTERS_OF_MASS`, `SUPPORT_POLYGONS` | The [balance](visualization.md#center-of-mass) of the robots |
| `INERTIAS` | The mass of each body, as a box |
| `TRANSPARENT` | The bodies that move are translucent, to see what is inside |
| `SHADOWS`, `REFLECTIONS`, `SKYBOX`, `HAZE` | The look of the image: **on at first**. Without the first two, it is drawn faster |

The rest are in [What is shown](visualization.md#what-is-shown). There are also:

| Function | What it does | At first |
|---|---|---|
| `set_view_frames(VIEW_FRAMES::BODIES)` | Draws the frames of the bodies, the geometries, the sites, ... | Those of the sites |
| `set_view_labels(VIEW_LABELS::JOINTS)` | Writes the names of the joints, the bodies, ... | None |
| `set_view_mode(VIEW_MODE::DYNAMIC)` | Changes [how the scene is drawn](visualization.md#view-modes): what collides, what moves, realistic, ... | `NORMAL` |
| `set_headlight_intensity(0.7)` | Makes the scene [brighter or darker](visualization.md#lights), from 0 to 1 | 0.4, unless the model has another |
| `add_reference_frame()`, `add_trail_trajectory()`, `add_arrow()`, `add_text()`, `add_callout()`, ... | Draw things of your program (see [Frames, trajectories and measurements](visualization.md)) | None |

When another model is loaded, some options start again: see [which ones are kept](visualization.md#what-is-shown).

## Panels

```cpp
using PANEL = Simulator::PANEL;

sim.set_panel_visible(PANEL::PROFILER, false);   // hides it
sim.set_panel_visible(PANEL::PROPERTIES, true);  // shows it
bool is_shown = sim.is_panel_visible(PANEL::PROPERTIES);
sim.reset_panels();  // all in their places again
```

In the window, the **View** menu shows and hides each one. A panel is also hidden with the **X** of its tab, which appears when the mouse is over it.
`reset_panels()` shows again those that are shown at first, except the navigation gizmo. It does not change Cappy nor the plots.

| `PANEL` | What it has | In the View menu | At first |
|---|---|---|---|
| `SCENE` | The tree of the model | Scene | Shown |
| `PROPERTIES` | The pose, the mass, etc. of what is selected | Properties | Shown |
| `JOINTS` | The positions and the velocities of the joints | Joints | Shown |
| `SENSORS` | What the sensors measure | Sensors | Shown |
| `VISUALIZATION` | The checkboxes of the visual aids | Visualization | Shown |
| `PROFILER` | What takes the time of each step | Profiler | Shown |
| `MESSAGES` | What happened: messages, warnings and errors | Messages | Shown |
| `PLOTS` | The values of `plot()`, `plot_joint()` and `plot_sensor()` | Plots | Hidden. The first plot shows it |
| `LAYERS` | Groups of elements, to hide many at once | Layers | Hidden |
| `LIBRARY` | Objects to add | Library | Hidden |
| `PHYSICS` | The integrator and the timestep | Physics | Only in an editor (see below) |
| `PLUGINS` | The settings of the plugins | Plugins | Only if a plugin has some |
| `ASSISTANT` | [Cappy](#cappy) | Cappy, the assistant | Hidden |
| `TOOLS`, `VIEW_MODES`, `STATUS_BAR` | The [bars](gui.md#the-bars-of-the-3d-view) | Tools bar, View modes bar, Status bar | Shown |
| `NAVIGATION_GIZMO` | The axes that turn the view, and the bar below them | Navigation gizmo and bar | Shown |
| `MENU_BAR` | The menus and the buttons of the simulation | None: only from the code | Shown |

`PHYSICS` is only there with `sim.set_editor_enabled(true)`: without it, `set_panel_visible()` does nothing for that panel. A program does not need it, since
it has `set_integrator()` and `set_timestep()`.

To see only the 3D view and Cappy, e.g., in a demo:

```cpp
using PANEL = Simulator::PANEL;

for (const PANEL& panel :
     {PANEL::SCENE, PANEL::PROPERTIES, PANEL::JOINTS, PANEL::SENSORS,
      PANEL::VISUALIZATION, PANEL::PROFILER, PANEL::MESSAGES,
      PANEL::TOOLS, PANEL::VIEW_MODES, PANEL::NAVIGATION_GIZMO,
      PANEL::MENU_BAR, PANEL::STATUS_BAR})
    sim.set_panel_visible(panel, false);
sim.set_panel_visible(PANEL::ASSISTANT, true);
```

`sim.set_gui_enabled(false)` hides everything at once, also Cappy.

## Add and remove what is drawn

What your program draws has a name. With it, you can hide it, show it again, or remove it:

```cpp
using SOURCE = Simulator::TRAIL_SOURCE;

sim.add_trail_trajectory("trail", "box", SOURCE::BODY);  // adds it
sim.set_trajectory_visible("trail", false);  // hides it
sim.set_trajectory_visible("trail", true);   // shows it again
sim.remove_trajectory("trail");              // removes it
```

| What | To hide and show it | To remove it |
|---|---|---|
| Trajectory, trail | `set_trajectory_visible()` | `remove_trajectory()` |
| Arrow | `set_arrow_visible()` | `remove_arrow()` |
| Text | `set_text_visible()` | `remove_text()` |
| [Callout](visualization.md#callouts) | `set_callout_visible()` | `remove_callout()` |
| [Text on the screen](visualization.md#texts-on-the-screen) | `set_screen_text_visible()` | `remove_screen_text()` |
| Zone | `set_zone_visible()` | `remove_zone()` |
| Ghost | `set_ghost_visible()` | `remove_ghost()` |
| Point cloud | `set_point_cloud_visible()` | `remove_point_cloud()` |
| Measurement | `set_measurement_visible()` | `remove_measurement()` |
| Smoke | `set_smoke_enabled()` | `remove_smoke()` |
| Flame | `set_flame_enabled()` | `remove_flame()` |
| Laser | `set_laser_enabled()` | `remove_laser()` |
| Reference frame | Its [layer](gui.md#layers) | `remove_reference_frame()` |
| Plot | `PANEL::PLOTS`, all of them | `remove_plot()` |

The function that adds each one has the same name, e.g., `add_arrow()`. [Frames, trajectories and measurements](visualization.md) explains them. The windows of the cameras
are opened and closed with the same function:

```cpp
sim.set_camera_window("camera", true);   // opens it
sim.set_camera_window("camera", false);  // closes it
```

In the window:

- The **Visualization** panel has a checkbox for each [visual aid](#visual-aids), and shows and hides the trajectories, the arrows, etc.
- **View > Layers** hides the elements one by one, or many at once.
- **View > Camera windows** opens and closes the window of each camera, and **View > Layout** divides the 3D view.
- The **x** of a plot removes it.
- **View > Reset layout** puts the panels in their places, as `reset_panels()`.

## Window and cameras

```cpp
// Larger buttons, e.g., for a projector
sim.set_large_tools_enabled(true);
// Look at (0, 0, 0.5) from 2 m. In degrees: azimuth and elevation
sim.set_camera_view({0.5*k_, 2.0, 135, -20});
// Or move the view to see an object whole
sim.fit_view("box");
// Follow a body. An empty name ends it
sim.set_camera_tracking("box");
// What a camera of the model sees, in a small window
sim.set_camera_window("camera", true);
// Or beside the 3D view. LAYOUT::SINGLE ends it
sim.set_view_layout(Simulator::LAYOUT::SIDE_BY_SIDE, {"camera"});
```

## Cappy

[Cappy](gui.md#cappy-the-assistant), the capybara of the editor, can also be in your simulation. Show it, and make it speak:

```cpp
sim.set_panel_visible(Simulator::PANEL::ASSISTANT, true);

sim.show_assistant_message("The robot is very close to the wall",
                           Simulator::MESSAGE::WARNING);
sim.show_assistant_message("The energy is conserved",
                           Simulator::MESSAGE::INFO,
                           Simulator::CAPPY::NEWTON);
```

- The last argument chooses the capybara: `COFFEE`, `TIPS`, `NOTES`, `WARNING`, `NEWTON`, `GAUSS`, `MOZART`, `BEETHOVEN` or `CELEBRATING`.
- You can call it in each cycle of the loop: Cappy says a message once, and again only if it stops for some seconds. For that, do not write numbers that
  change in the text. For them, use `plot()`.
- While it is shown, Cappy also gives tips and explains some errors of MuJoCo.
- To hide it: `false` in `set_panel_visible()`, or **Hide Cappy** in the window.
- It is not shown while the 3D view is too small for it. Its messages are also in the **Messages** panel.

## And the editor?

`sim.set_editor_enabled(true)` turns on many of these at once: Cappy, the library, the axes of the world, the cameras, the lights, the sensors and the
move guide. The simulation runs in the same way, also with `run()`.

But then the user can also delete or rename anything of the model, or open another one, and a program that uses those names fails. Use it in
programs that do not depend on what the model has. For the others, choose the options of this page.

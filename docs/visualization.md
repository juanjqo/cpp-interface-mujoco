# Frames, trajectories and measurements

What can be drawn in the window from the program, and what can be measured in the scene.

## View modes

`set_view_mode()` chooses how the window draws the scene, as the buttons of the [GUI](gui.md):

```cpp
using VIEW_MODE = Simulator::VIEW_MODE;
sim.set_view_mode(VIEW_MODE::COLLISION);
```

| Mode | What is drawn |
|---|---|
| `WIREFRAME` | The edges of the geometries |
| `NORMAL` | The scene, as the model defines it (default) |
| `DYNAMIC` | Each body with the color of how it moves: by the physics (green), by the program (`KINEMATIC`, purple) or not at all (gray and translucent; the ground, darker) |
| `COLLISION` | Only the geometries that can collide (in CoppeliaSim, the respondable shapes), also if the model hides them in a group or makes them transparent. The meshes are drawn as MuJoCo uses them: their [convex hulls](https://mujoco.readthedocs.io/en/stable/computation/index.html#collision-detection) |
| `REALISTIC` | As `NORMAL`, but with [Filament](gui.md#realistic-images), a physically based renderer. It needs Linux with Vulkan, or macOS (Apple silicon), and a library [built with Filament](installation.md#realistic-images-filament) (the default) |

`DYNAMIC` also shows the [centers of mass](#center-of-mass) of the robots, and the [support polygons](#support-polygon) of
those with a floating base. They can be hidden with the checkboxes of the Visualization panel or with `set_view_option()`. When
the mode ends, they are hidden again, unless you had chosen to show them.

`COLLISION` shows, e.g., why two bodies touch before their meshes do, or pass through each other. If the model has no
separate collision geometries, as the generic robots, it draws the same shapes as `NORMAL` in one color.

`REALISTIC` shows everything that is drawn from the program, and the GUI, over the image of Filament. The selected body has an
outline instead of another color, and there is no [preview light nor floor](#models-without-a-light-or-a-floor). `FOG` and `TEXTURES` have no effect. The simulation
does not wait for it. An image takes about 6 ms at 1920x1080 with an NVIDIA RTX 5060, so the window keeps its 60 frames per
second; if the images take longer (e.g., in a 4K window, or without a GPU), it shows the last one, a bit late. Start and end this mode from the main thread:

```cpp
if (Simulator::is_renderer_available(Simulator::RENDERER::FILAMENT))
    sim.set_view_mode(VIEW_MODE::REALISTIC);
```

The mode only changes the drawing of the window: neither the simulation nor the images of the cameras. It can be set
before `load_model()`, and it is kept when the scene is edited or another model is loaded.

## What is shown

`set_view_option()` shows or hides everything that the Visualization panel of the GUI does, and `get_view_option()` tells what
is shown:

```cpp
using VIEW_OPTION = Simulator::VIEW_OPTION;

sim.set_view_option(VIEW_OPTION::CONTACT_POINTS, true);
sim.set_view_option(VIEW_OPTION::SHADOWS, false);                 // also before load_model()
sim.set_view_frames(Simulator::VIEW_FRAMES::BODIES);              // the frames of the bodies, instead of those of the sites
sim.set_view_labels(Simulator::VIEW_LABELS::JOINTS);              // the names of the joints
sim.set_view_group(Simulator::VIEW_GROUP::GEOMETRIES, 3, true);   // usually, the collision geometries
sim.set_camera_view({0.5*k_, 2.0, 135, -20});                     // 2 m away from (0, 0, 0.5)
sim.set_orthographic_view(true);                                  // instead of in perspective
```

In an **orthographic** view, what is far looks as large as what is near, and parallel lines stay parallel. It is useful to align objects
or to compare their sizes. A model can start with it, also in the `simulate` program of MuJoCo, if its XML has
`<visual><global orthographic="true"/></visual>`. The cameras of the model keep their own projection. In an environment with
walls, such as the laboratory, what is behind the point of view is not drawn, as in perspective.

The effects of the rendering (`SHADOWS`, `REFLECTIONS`, `SKYBOX`, `HAZE`, `FOG`), `PREVIEW_ENVIRONMENT`, `WORLD_AXES`, `CAMERAS`, `LIGHTS`, `SENSORS`,
`JOINT_AXES` and `MOVE_GUIDE` are kept when another model is loaded. The others start again with each model.

### Lights

A [light](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-light) is a spotlight, or directional (as the sun). A model also has a [headlight](https://mujoco.readthedocs.io/en/stable/XMLreference.html#visual-headlight), which moves with the camera and gives no
shadows. The brightness of all of them is that of their colors, and they add up: with many, the white parts look burnt.

```cpp
sim.set_light_intensity("lamp", 0.3);    // larger than 0, and up to 1. The default of MuJoCo is 0.7
sim.set_headlight_intensity(0.6);        // between 0 (off) and 1. The default of MuJoCo is 0.4

auto lamp = sim.get_light_properties("lamp");
lamp.color = {1, 0.9, 0.7};             // also its position, direction, shadows, ...
sim.set_light_properties("lamp", lamp);
```

The intensity is the largest component of the diffuse color. Changing it keeps the hue, and scales the ambient and specular
colors too. Unlike the view options, the lights are part of the model: they are kept by `edit_scene()` and `save_model()`, and
the images of the cameras have them. The window draws up to 8 lights, with the headlight. The attribute `intensity` of the
lights in the XML file has no effect on it.

### The cameras and the lights of the model

`CAMERAS` and `LIGHTS` draw the cameras and the lights of the model where they are, as in Blender, in any [view mode](#view-modes):

- A camera is a pyramid with the shape of what it sees, and a triangle on its upper side. An orthographic camera is a box.
- A spotlight is a cone with its angle; a directional light, a sun with a line towards where it shines; and a point light, a small circle
  with rays. A light that is turned off is fainter. The lights that are an image around the scene are nowhere, so they are not drawn.

```cpp
sim.set_view_option(VIEW_OPTION::CAMERAS, true);   // also before load_model(). On by default in the editor.
sim.set_view_option(VIEW_OPTION::LIGHTS, true);    // the same
sim.set_view_camera("front");                      // the window looks from that camera. "": the free view again
```

They are 20 cm long, unless they would be too small or too large in the view. They are only drawn, in the window and in its screenshots and
videos, and not in the images of the cameras. The camera or light that is selected in the GUI is always drawn, over the objects. In the GUI, a
button shows and hides both (see [The GUI](gui.md)), and **Visualization** has a box for each one.

### The sensors of the model

Most sensors of a robot are inside it, and their sites are too small to be seen. `SENSORS` draws a symbol on each site that has sensors, in any
[view mode](#view-modes), also through the bodies, where it is fainter:

| Sensors of the site | Symbol |
| --- | --- |
| Accelerometer, gyroscope, velocimeter, magnetometer (an IMU) | A chip with its pins |
| Force, torque | A flange with an arrow along the z axis of the site |
| Touch | A target, which faces the view |
| Rangefinder | Waves towards where it measures |
| Any other one, e.g., the pose of the site | A crosshair, which faces the view |

```cpp
sim.set_view_option(VIEW_OPTION::SENSORS, true);   // also before load_model(). On by default in the editor.
sim.set_view_option(VIEW_OPTION::SENSORS, false);  // without the sites of the sensors, their frames and their rays
```

By default, a program draws those sites, and not the symbols. The symbols are not in the model or in its file, nor in the images of its cameras. The sensors that are not on a
site, e.g., those of a joint, have none. The [layer](#layers) `sensors` shows or hides them too, and one of them can go to another layer.

### The joints of the model

`JOINT_AXES` draws a symbol on each joint, in any [view mode](#view-modes), also through the bodies:

| Joint | Symbol |
| --- | --- |
| Hinge | Its axis, with an arrow around it, which turns with the body |
| Slide | Its axis, with an arrow at its end, and a sleeve |
| Ball | Three circles |

```cpp
sim.set_view_option(VIEW_OPTION::JOINT_AXES, true);   // also before load_model(). Off by default, also in the editor.
```

The arrows show where the position of the joint grows. The symbols are as large as their bodies, up to 20 cm, so those of a finger are small. The free joints have
none, and those of a hidden body are not drawn. As the other symbols, they are not in the images of the cameras of the model. The joint that is
selected in the GUI always has its symbol. `JOINTS` is something else: the cylinders of MuJoCo, which the robot often hides.

### The axes of the world

`WORLD_AXES` draws the X axis (red) and the Y axis (green) of the world, which cross at its origin, as in Blender:

```cpp
sim.set_view_option(VIEW_OPTION::WORLD_AXES, true);   // also before load_model(). On by default in the editor.
```

They are at z = 0, they have the same width near and far, and they vanish towards the horizon. They are only drawn, in the window and in its
screenshots and videos: they are not in the model, in the file that `save_model()` writes or in the images of the cameras of the model, and
they cannot be selected. In the GUI, use **Visualization > World axes**.

### The move guide

In perspective, it is easy to lose where an object is while it is moved. With `MOVE_GUIDE`, while something is dragged with Move in the GUI, a
vertical dashed line goes from it to the first surface below, with a circle there and its position:

```cpp
sim.set_view_option(VIEW_OPTION::MOVE_GUIDE, true);   // also before load_model(). On by default in the editor.
```

- It is drawn for all that Move moves: bodies, sites, cameras, lights, and the joints and geometries of a robot that is being made.
- The position is that of its origin in the world, in meters: X and Y are those of the circle too, and Z is the height of the origin, not that
  over the surface.
- Only the geometries that collide count as a surface, without those of the body that is moved and of what it carries.
- With nothing below, the line goes to the floor of the preview, or to z = 0, also upwards if the object is under the floor.

In the GUI, use **Visualization > Move guide**.

### Models without a light or a floor

Use the same choices as **Visualization > Floor** before or after loading a model.

```cpp
using Floor = mujoco_stage::Simulator::FLOOR_MODE;
sim.set_floor_mode(Floor::GRID);  // or Floor::MUJOCO or Floor::OFF
const auto floor = sim.get_floor_mode();
```

`GRID` draws a metric grid on a gray background at z = 0. `MUJOCO` shows the model floor or adds preview tiles
if needed. `OFF` keeps only the model floor. The choice survives loading another model. The getter returns the
normal view choice even while Local View temporarily shows Grid. Calling the setter leaves editor preferences
and XML unchanged. Realistic uses its own environment outside Local View.

Until you choose a floor, the preview floor follows `PREVIEW_ENVIRONMENT`. After a choice, that option controls the
preview light and background independently of the floor. The program `mujoco_stage_editor` chooses `GRID`, unless another
floor was chosen in its window before.

The file of a robot usually has no floor, and often no light: these are in the scene that includes it. To see such a model
well, `PREVIEW_ENVIRONMENT` draws what it does not have:

```cpp
sim.set_view_option(VIEW_OPTION::PREVIEW_ENVIRONMENT, true);   // also before load_model(). On by default in the editor.
```

- **A floor**, if the model has no plane or height field. It is at z = 0, or at the lowest point of the model if a good part of
  it is below (a hand or a drone centered at the origin).
- **A light**, if the model has no light. If it has one but no floor, a weaker light is added, since most robots only have a
  spotlight that leaves the rest dark.
- **A background**, if the model has no skybox.

They are only drawn, in the window and in its screenshots and videos: they are not in the model, in the file that `save_model()`
writes or in the images of the cameras of the model, and nothing collides with that floor. To hold a robot with a floating base,
add a real one with `add_floor()` (see [Scene builder](scene_builder.md)).

They have the mean size of the links of the robots, as the joints, the centers of mass and the contacts that are drawn, also in
a large room. Without robots, it is that of the free objects, and if nothing moves, it is at most 20 cm. [`<statistic meansize="0.05"/>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#statistic-meansize) in the model sets another size, in meters.

## Reference frames

To plot a frame (a desired pose, a target, an intermediate frame of your kinematics, ...) you don't need a site in
the XML: create it at runtime. Reference frames are only drawn, so they don't affect the simulation.

```cpp
//                     name         axis length  axis width  opacity  label
sim.add_reference_frame("x_desired", 0.2,         0.009,      0.5);   // created at the world origin
sim.add_reference_frame("x");                                         // defaults: 0.1, 0.005, 1.0, true

while (!sim.should_close_window())
{
    sim.set_reference_frame_pose("x_desired", x_desired);             // any unit dual quaternion
    sim.set_reference_frame_pose("x", sim.get_site_pose("end_effector"));
    ...
}

sim.remove_reference_frame("x_desired");
```

The axes are drawn as arrows (x red, y green, z blue) with the name as a label at the origin. Use the opacity to tell
frames apart, e.g., a semi-transparent desired pose and an opaque measured pose. In headless mode the frames are stored
but not drawn.

## Trajectories

Draw a path that you know (e.g., the desired one), or the trail that a body, a site or a reference frame leaves as it
moves. As the reference frames, they are only drawn in the window.

```cpp
using TRAIL_SOURCE = Simulator::TRAIL_SOURCE;

sim.add_trajectory("path", points);                               // std::vector<DQ>, positions in the world
sim.add_trajectory("plan", other_points, {1, 0, 0, 0.5}, 2.0);    // red, half transparent, 2 pixels wide

// name, what it follows, what that is, max points (default: 500), min distance (default: 0.002 m)
sim.add_trail_trajectory("x_trail", "end_effector", TRAIL_SOURCE::SITE);
sim.add_trail_trajectory("d_trail", "x_desired", TRAIL_SOURCE::REFERENCE_FRAME, 2000, 0.005);

sim.clear_trajectory("x_trail");                                  // the trail starts again
sim.remove_trajectory("path");
```

A trail adds a point when what it follows has moved the minimum distance, and keeps the last `max_points`: when it is
full, the oldest point is removed before a new one is added. With the defaults, it shows about the last meter of the
motion. `reset_simulation()` clears the trails. The color (red, green, blue, opacity) and the line width (in pixels) are
the last two arguments of both functions.

![A humanoid bends backwards while tennis balls pass over it. Behind each ball there are transparent rings in the air, which bend what is behind them](_static/dodge_ball.jpg)

A trail can also be the **air** that something fast leaves behind, as that of a bullet in slow motion: transparent rings that bend what is
behind them. The opacity is how much they are seen, and the color, a slight tint:

```cpp
sim.add_trail_trajectory("trail", "ball", TRAIL_SOURCE::BODY, 400, 0.03, {1, 1, 1, 0.9});  // up to 12 m
// the radius where they start, about that of the ball (default: 0.03 m), and how long the air moves (default: 0.5 s of simulation)
sim.set_trail_style("trail", Simulator::TRAIL_STYLE::AIR, 0.033, 0.35);
```

The rings stay where they are in the air, also when a recording goes backwards. They are seen in the 3D view of the window, but not in the
realistic images. The example [`dodge_ball`](examples.md) uses them.

## Smoke and sparks

![An arm welds two plates: sparks jump from the torch, whose smoke rises, and the seam behind it is red-hot](_static/welding.jpg)

As the trajectories, they are only drawn: they push nothing, there is no heat, and no sensor detects them.

```cpp
//            name     source       what that is        intensity  size (m)  duration (s)  color
sim.add_smoke("fumes", "torch_tip", TRAIL_SOURCE::SITE, 0.4,       0.04,     2.5,          {0.75, 0.75, 0.78});  // the defaults
sim.set_smoke_intensity("fumes", 0.8);   // also while the simulation runs
sim.set_smoke_enabled("fumes", false);   // no more smoke comes out, and that in the air vanishes
sim.remove_smoke("fumes");

//              point     direction  intensity  speed of the fastest ones (m/s)
sim.emit_sparks(p,        k_,        0.4,       2.5);  // once: call it again for more
```

The **intensity** goes from 0 (nothing) to 1. For the smoke, it is how dense it is: with 1, what is behind is not seen. For the
sparks, it is how many jump (100 with 1), how thick they are, and the size of the flash. For a jet of sparks, as that of a torch,
call `emit_sparks()` many times per second with a low intensity, e.g., 0.08 each 0.02 s, as the example
[`welding`](examples.md) does.

- The size of the smoke where it comes out is up to 1 m, its duration, up to 10 s, and the speed of the sparks, up to 20 m/s.
- They move with the time of the simulation: they stop when it is paused, and `reset_simulation()` removes them. The sparks fall
  with the gravity of the model and bounce on its geometries. The smoke always rises along z, and goes through the objects.
- The smoke is removed with its body, site or reference frame.
- They are drawn in the window, in all the view modes, in its screenshots and videos, and in the images of the
  [cameras](sensors_and_cameras.md#cameras), but not in their depth. `set_particles_in_cameras(false)` leaves the images of the
  cameras without them.
- They are **not** in the images that are [rendered with Filament](gui.md#realistic-images).
- The [recordings](simulation.md#record-and-replay-a-simulation) have them: when each smoke starts, changes and stops, and each
  call to `emit_sparks()`. A replay makes them again, so they look the same, but each particle can follow another path.

## Flames

![An arm with a torch lights the last of five candles: each one has a small flame](_static/candles.jpg)

A flame rises from a body, a site or a reference frame. As the smoke, it is only drawn: it burns nothing, gives no heat and does not
light the objects around it.

```cpp
//            name    source        what that is        intensity  width (m)  color
sim.add_flame("fire", "torch_tip", TRAIL_SOURCE::SITE, 0.6,       0.1,       {1.0, 0.45, 0.1});  // the defaults
sim.add_flame("gas",  "burner",    TRAIL_SOURCE::SITE, 0.8,       0.035,     {0.1, 0.4, 1.0});   // blue, as that of a gas burner
sim.set_flame_intensity("fire", 0.3);   // lower, also while the simulation runs
sim.set_flame_enabled("fire", false);   // put it out
sim.remove_flame("fire");
```

- The **intensity** goes from 0 (nothing) to 1, and is how high it is, up to four times its width, and how much it shines.
- The width is up to 1 m. A small flame is a drop, as that of a candle, and a large one has several thin tongues, as a fire.
- The color is that of its middle: it is lighter below and darker above.
- It always rises along z, and leans back when the physics moves its body or its site. The time of the simulation moves it, so
  it is still while the simulation is paused.
- For its smoke, add [smoke](#smoke-and-sparks) to the same source.
- It is removed with its body, site or reference frame.
- It is seen where the [smoke](#smoke-and-sparks) is: in the window, in the images of the cameras (unless
  `set_particles_in_cameras(false)`) and in the recordings, but not in the images rendered with Filament.

The example [`candles`](examples.md) lights a candle when the tip of the torch reaches its wick.

## Confetti

![Confetti of many colors flies over a wall of cardboard boxes that falls apart, after the ball that a humanoid kicked hit it](_static/confetti.jpg)

To celebrate that a robot does its task. As the sparks, it is thrown from a point, and is only drawn:

```cpp
//                point     direction  intensity  speed of the fastest pieces (m/s)  length of the pieces (m)
sim.emit_confetti(p,        k_,        0.5,       5,                                 0.02);  // the defaults
```

- The intensity goes from 0 (nothing) to 1, which throws 300 pieces, and the speed is up to 20 m/s. The air stops them soon: with
  5 m/s, they go up about 1.5 m.
- The pieces are up to 0.2 m long. For a scene that is seen from far away, larger ones are better: `flying_kick` has them of 0.06 m.
- They fall slowly while they tumble, and lie on what they find, also if it moves: on a robot, they go with it. They push nothing.
- They vanish after 5 to 8 seconds, and `reset_simulation()` removes them.
- They are seen where the [smoke](#smoke-and-sparks) is: in the window, in the images of the cameras (unless
  `set_particles_in_cameras(false)`) and in the recordings, but not in the images rendered with Filament.

The example [`flying_kick`](examples.md) throws it when the ball reaches the wall.

## Lasers

![An arm cuts a plate with a red laser: sparks fall below the plate, and a black line shows the cut](_static/laser_cutting.jpg)

A laser is a ray of light that goes along the z axis of a body, a site or a reference frame, up to the first object. As the smoke,
it is only drawn: it does not heat, cut or push anything.

```cpp
//            name     source      what that is        intensity  color             width (m)  range (m)
sim.add_laser("laser", "head_tip", TRAIL_SOURCE::SITE, 0.5,       {1, 0.05, 0.05},  0.003,     100);  // the defaults
sim.set_laser_intensity("laser", 0.8);   // from 0 (it is not seen) to 1, also while the simulation runs
sim.set_laser_enabled("laser", false);   // off
DQ p = sim.get_laser_point("laser");         // where it ends, in the world, a pure quaternion. Also while it is off
double d = sim.get_laser_distance("laser");  // to what it hits, or -1 if it hits nothing
sim.remove_laser("laser");
```

- The smoke that it crosses shines. With a short range and a greater width, it is a bar of light.
- Its body does not stop it, nor the object in which it starts, nor what is not seen by default (the groups 3 to 5 of
  geometries). Mirrors do not reflect it.
- To measure distances, a [rangefinder](sensors_and_cameras.md#sensors) is a sensor of the model, which is computed at each step.
- The width is up to 0.1 m, and the range, up to 1000 m. From far away, it is drawn as thin as a pixel or two.
- It is removed with its body, site or reference frame.
- It is seen where the [smoke](#smoke-and-sparks) is: in the window, in the images of the cameras (unless
  `set_particles_in_cameras(false)`) and in the recordings, but not in the images rendered with Filament.

The example [`laser_cutting`](examples.md) makes smoke and sparks at `get_laser_point()`, and a [pen](#pens) draws the cut. The piece
that falls was apart from the start: a [weld](scene_builder.md) holds it until the program releases it.

## Pens

![An arm draws roses of three colors with a marker on a disc that turns](_static/marker.jpg)

A pen draws on the surface that it touches along the z axis of a body, a site or a reference frame: the ink of a marker or, with a
longer range, the cut of a laser. What it draws stays on that object, and moves with it.

```cpp
//          name      source        what that is        color                  width (m)  range (m)
sim.add_pen("marker", "marker_tip", TRAIL_SOURCE::SITE, {0.03, 0.03, 0.03, 1}, 0.004,     0.01);  // the defaults
sim.add_pen("cut",    "head_tip",   TRAIL_SOURCE::SITE, {0.03, 0.03, 0.03, 1}, 0.002,     100);   // what a laser hits
sim.set_pen_enabled("marker", false);          // it moves without a line
sim.set_pen_color("marker", {0.8, 0, 0, 1});   // of what it draws from now on
bool b = sim.is_pen_drawing("marker");         // whether it touches something now
std::vector<std::vector<DQ>> strokes = sim.get_pen_strokes("marker");  // their points, in the world, e.g., to measure an error
sim.clear_pen("marker");                       // removes what it drew
sim.remove_pen("marker");                      // and the pen too
```

- The tip draws from **the range** to 5 mm inside of the object, so it does not need to touch it exactly.
- It is only drawn: it pushes nothing, and it does not cut the object. For a marker that presses, give it a geometry and control its
  force. To cut an object, see [`cut_object()`](scene_builder.md#cutting-an-object).
- It draws neither on its own body nor on those that are fixed to it, nor on what is not seen by default (the groups 3 to 5 of
  geometries).
- It draws at each step, where its tip is then. Each stroke is on one object: it ends at the edges, and when the pen is lifted.
- `reset_simulation()` removes the drawings. With `edit_scene()`, they stay, except those of the objects that were removed. The pen is
  removed with its source. Neither the pens nor the drawings are in the [XML](scene_builder.md).
- A pen keeps up to 200000 points, and straight lines only need their ends. Then, the oldest strokes vanish.
- They are seen where the [smoke](#smoke-and-sparks) is: in the window, in the images of the cameras (unless
  `set_particles_in_cameras(false)`) and in the recordings, but not in the images rendered with Filament.

A [trail](#trajectories) is a line in the air, that stays there when the objects move. The example [`marker`](examples.md) draws on a
disc that turns.

## Arrows

![A paddle pushes a box: a red arrow in front of the box shows the force of the paddle, and a green one, next to the floor and in the opposite direction, the friction, with their values in texts](_static/arrows.jpg)

An arrow is a vector that starts at a body, a site or a reference frame, e.g., a force, a velocity or an error.

```cpp
//            name    source      what that is        vector scale  color               width (m)
sim.add_arrow("push", "box_side", TRAIL_SOURCE::SITE, DQ(0), 1.0,   {1, 0.55, 0.1, 1}, 0.01);  // the defaults
sim.set_arrow("push", 8*i_);              // in each iteration of the control loop, for example
sim.set_arrow_visible("push", false);
sim.remove_arrow("push");
```

- The **vector** is a pure quaternion, in the world. The arrow follows its source, but does not turn with it. What a sensor measures
  is in the frame of its site, so turn it: with `r = sim.get_site_pose("wrist").P()`, the force is
  `r*sim.get_wrench("wrist").P()*conj(r)`.
- The **scale** is how many meters a unit of the vector measures: with 0.02, a force of 10 N is an arrow of 0.2 m.
- The objects in front hide it, so start it at the surface of a body, e.g., at a site. An arrow that is shorter than its head is
  smaller, and it is not seen with `DQ(0)`.
- It is removed with its body, site or reference frame.
- It is drawn in the window and in the images of the [cameras](sensors_and_cameras.md#cameras), but not in their depth. A real camera
  would not see it: `set_annotations_in_cameras(false)` leaves the images without arrows, [texts](#texts) nor [zones](#zones), e.g., for a program that processes them.
- The [recordings](simulation.md#record-and-replay-a-simulation) have the arrows, with their vectors at each step. They are not in
  the images rendered with Filament.

The example [`force_sensor`](examples.md) draws the force that pushes a box, and the friction with the floor.

## Texts

A text follows a body, a site or a reference frame, and always faces the camera, e.g., the name of an object, a value or what the
program is doing.

```cpp
//           name     source       what that is        text       offset  size (m)  color
sim.add_text("state", "arm_link6", TRAIL_SOURCE::BODY, "Waiting", 0.1*k_, 0.04,     {1, 1, 1, 1});  // the defaults
sim.set_text("state", "Grasping\nforce: 8.0 N");  // two lines
sim.set_text_visible("state", false);
sim.remove_text("state");
```

- The **offset** goes from the source to the text, below it and in its middle. It is a pure quaternion, in the world. The objects in
  front hide the text, so take it out of its body.
- The **size** is the height of the capital letters. Far away they are greater, so that the text can be read. They have a black
  outline, to be seen on any color.
- The text is UTF-8, up to 1000 bytes. The letters are Latin (`ñ`, `ç`, `ü`), Greek and Cyrillic, with symbols such as `°`, `±` and
  `≤`; the others are shown as `?`. Visual Studio needs the option
  `/utf-8` to compile a program that writes them.
- It is not seen with `""`, and it is removed with its body, site or reference frame.
- It is drawn where the [arrows](#arrows) are: in the window, in the images of the cameras (unless
  `set_annotations_in_cameras(false)`) and in the [recordings](simulation.md#record-and-replay-a-simulation), with what it says at
  each step, but not in the depth nor in the images rendered with Filament.

The example [`force_sensor`](examples.md) writes the values of the forces next to their arrows.

## Callouts

![An arm next to a crate, with a title above. A white callout says "Robot arm, 6 joints", a yellow one, "End effector", with its height, and a blue one, "Crate". Each one has a line to what it names, which is between the corners of a frame](_static/callouts.jpg)

A callout explains a part of the scene, as in a video: a text on the screen, and a line to an object, with the corners of a frame around it. The
text stays in its place, and the line and the frame follow the object while it moves or the camera turns.

```cpp
const auto BODY = Simulator::TRAIL_SOURCE::BODY;
const auto SITE = Simulator::TRAIL_SOURCE::SITE;

// The name, what it follows, the text and its place
sim.add_callout("arm", "arm_base", BODY, "Robot arm", {0.2, 0.25});
// Also with the size of the font and the color
sim.add_callout("tool", "arm_tip", SITE, "End effector",
                {0.8, 0.25}, 36, {1, 0.8, 0.2, 1});

// Around the whole robot, and not only its base
sim.set_callout_with_children("arm", true);

sim.set_callout_text("tool", "Height: 0.21 m");  // also in the loop
sim.set_callout_position("tool", {0.8, 0.7});
sim.set_callout_color("tool", {0.5, 0.9, 1, 1});
sim.set_callout_font_size("tool", 48);
sim.set_callout_font("tool", Simulator::FONT::CONDENSED);
sim.set_callout_font("tool", "fonts/MyFont.ttf");  // or a file
sim.set_callout_visible("tool", false);
sim.remove_callout("tool");
```

- The **place** is that of the middle of the text, from the top left corner of the 3D view, `{0, 0}`, to the bottom right one, `{1, 1}`. The text
  never leaves the view: a long one is made smaller.
- The **size of the font** is in pixels of a view with a height of 1080. It follows the height of the view, so a large window and a small one show
  the same. It does not go below 11 pixels, to be read.
- The **font** is one of the [five of the library](#fonts), or a TrueType or OpenType file (`.ttf`, `.otf`).
- The **color** is that of the text, the line and the frame, with its opacity. They have a black outline, to be seen on any background. Each part can have
  its own one: see [the styles](#styles-of-the-callouts).
- The frame is around what is seen of the **body**, or also of what hangs from it with `set_callout_with_children()`. That of a **site** or a
  **reference frame** is small, around its origin. With the text `""`, only the frame is seen.
- It is drawn over everything, so what is in front does not hide it. It is not seen while its object is out of the view.
- It is removed with its body, site or reference frame.

### Styles of the callouts

![The same scene with each style. FRAME: corners around the crate, and all the text with the color. CARD: the text on a dark card with a bar of the color. UNDERLINE: a line of the color under the title. LABEL: the title on a dark card, and the rest on a label of the color](_static/callout_styles.jpg)

```cpp
using STYLE = Simulator::CALLOUT_STYLE;
// The first line of the text is the title
sim.set_callout_text("tool", "End effector\nheight: 0.21 m");
sim.set_callout_style("tool", STYLE::CARD);

// The three colors
sim.set_callout_color("tool", {1, 0.3, 0.55, 1});
sim.set_callout_line_color("tool", {1, 0.8, 0.2, 1});
sim.set_callout_text_color("tool", {0.9, 0.95, 1, 1});

// The line and the text have those of the style again
sim.reset_callout_colors("tool");
```

| `CALLOUT_STYLE` | `set_callout_color()` | Line, if it is not chosen | Text, if it is not chosen |
|---|---|---|---|
| `FRAME` (default) | The line along the text | The same color | The same color |
| `CARD` | The bar of the card | White | White |
| `UNDERLINE` | The line under the title | The same color | White |
| `LABEL` | The label | White | White |

- `set_callout_line_color()` is for the line to the object, and for what marks it: the corners of its frame, or a ring in the middle of what is seen of it.
- In all of them but `FRAME`, the first line is larger than the others, and a ring marks the body itself: `set_callout_with_children()` has no effect.
- The text on the label of `LABEL` is always black or white, what is read better. `set_callout_text_color()` is for its title.
- The colors that are chosen stay when the style changes.

### Texts on the screen

A text without an object, e.g., a title or the state of the program. It has the same options:

```cpp
// The name, the text, its place and the size of the font
sim.add_screen_text("title", "Pick and place", {0.5, 0.07}, 56);
// In the bottom left corner, with a color
sim.add_screen_text("state", "Waiting", {0, 1}, 32,
                    {0.6, 0.9, 1, 1});

sim.set_screen_text("state", "Grasping");
sim.set_screen_text_font("title", Simulator::FONT::CONDENSED);
```

The callouts and these texts are in the window, in its screenshots and videos (also in those of `CAPTURE_AREA::VIEW_3D`, without the panels) and in
the [recordings](simulation.md#record-and-replay-a-simulation). They are not in the images of the cameras, nor in the screenshots and videos
rendered with Filament. The bars of the GUI are over them: see [how to hide them](window_options.md#panels).

The example [`callouts`](examples.md) explains a scene with them, one by one.

### Fonts

![The same text with each font: SANS, CONDENSED, SERIF, MONO and HANDWRITTEN](_static/fonts.jpg)

| `Simulator::FONT` | For | Font |
|---|---|---|
| `SANS` | Anything: the default | Roboto |
| `CONDENSED` | A title, or a long text | Roboto Condensed |
| `SERIF` | A formal look, as that of a paper | Liberation Serif |
| `MONO` | A number that changes: the text does not move | Cousine |
| `HANDWRITTEN` | An informal note | Comic Neue |

- They are in the library, so a demo looks the same on any computer.
- A letter that a font does not have, e.g., a Greek one in `MONO`, is that of `SANS`.
- `get_callout_font_type()` is `CUSTOM` with the font of a file, and `get_callout_font()` is that file.

### With the mouse

**Add > Text** adds them in the window, and the text can be dragged to its place: see [the GUI](gui.md#callouts-and-texts).

## Zones

![A cup of coffee flies between spheres of colors. A larger transparent sphere around each one shows its safe distance: three of them are red, and the others, blue](_static/zones.jpg)

A zone is a transparent shape that moves and turns with a body, a site or a reference frame, e.g., a workspace, a forbidden region or
a safe distance.

```cpp
using ZONE = Simulator::ZONE;
//           name    source      what that is        shape         size (m)    color
sim.add_zone("safe", "obstacle", TRAIL_SOURCE::BODY, ZONE::SPHERE, {0.25, 0, 0}, {1, 0.25, 0.15, 0.2});  // the default color
sim.set_zone_color("safe", {1, 0, 0, 0.4});  // e.g., when something enters it
sim.set_zone_size("safe", {0.3, 0, 0});
sim.set_zone_visible("safe", false);
sim.remove_zone("safe");

// In the world, with its pose
sim.add_zone("workspace", "world", TRAIL_SOURCE::BODY, ZONE::BOX, {0.5, 0.4, 0.3}, {0.2, 0.8, 0.3, 0.15},
             1 + 0.5*E_*(0.6*i_ + 0.3*k_));
```

| Shape | Size |
|---|---|
| `SPHERE` | The radius |
| `BOX` | Half of its size along x, y and z |
| `CYLINDER` | The radius, and half of its length, along z |
| `PLANE` | A rectangle, with its normal along z: half of its size along x and y |

- The numbers that a shape does not use are ignored.
- The **pose** is in the frame of the source. The body `world` does not move.
- It is **only drawn**: nothing collides with it, and the simulator does not check what is inside. The program does, e.g., with
  the position of a body or with [`get_distance()`](#distances), and changes the color.
- The objects in front hide it, and what is inside is seen through it, unless its opacity is 1: then it hides what is behind it. It is
  removed with its body, site or reference frame.
- It is drawn where the [arrows](#arrows) and the [texts](#texts) are: in the window, in the images of the cameras (unless
  `set_annotations_in_cameras(false)`) and in the [recordings](simulation.md#record-and-replay-a-simulation), with its size and its
  color at each step, but not in the depth nor in the images rendered with Filament.
- The panels **Visualization** and **Layers** list it. With `set_zone_listed(name, false)` they do not, and it is drawn as before, e.g., for a program or a
  [plugin](plugins.md) that adds and removes many small ones all the time.

In the example [`free_flying_robot`](examples.md), a zone shows the safe distance of each sphere, and turns red while its constraint is
active.

## Ghosts

![A humanoid with its arms down, and a transparent blue copy of it, on the same place, with its arms raised](_static/ghosts.jpg)

A ghost is a transparent copy of a robot with other joint positions, e.g., the desired ones: the difference between both is the error.

```cpp
//            name       the body that is copied, with everything attached below it
sim.add_ghost("desired", "base");                      // of the default color
sim.add_ghost("desired", "base", {1, 0.6, 0.1, 0.5});  // or with its color and its opacity

// In the control loop
sim.set_joint_target_positions(joint_names, q_desired);
sim.set_ghost_joint_positions("desired", joint_names, q_desired);

DQ x = sim.get_ghost_body_pose("desired", "hand");  // where the hand would be
sim.set_ghost_color("desired", {1, 0, 0, 0.5});     // e.g., when the error is too large
sim.set_ghost_visible("desired", false);
sim.remove_ghost("desired");
```

- With the **base** of a robot, the ghost is of all of it. With another body, e.g., a shoulder, it is only of the arm, which moves with
  the robot.
- The joints that were not set are where those of the robot are. Without `set_ghost_joint_positions()`, the ghost is where its robot is.
- The base of a **floating robot**, such as a humanoid, moves with the robot too, so that only the joints are compared. Set where it
  should be with `set_ghost_base_pose("desired", x_base)`.
- It is **only drawn**: it has no physics, and nothing collides with it. It has the shapes that are seen by default (the geometry groups
  from 0 to 2), without their materials.
- It is not seen where it coincides with the robot, and the objects in front hide it. It is removed with its body.
- It is drawn where the [arrows](#arrows), the [texts](#texts) and the [zones](#zones) are: in the window, in the images of the cameras
  (unless `set_annotations_in_cameras(false)`) and in the [recordings](simulation.md#record-and-replay-a-simulation), with its joints at
  each step, but not in the depth nor in the images rendered with Filament.

In the example [`joint_control`](examples.md), a ghost of the arm shows the reference of its joints.

## Point clouds

![A quadruped in front of a red box and a blue sphere. The points that its camera sees cover the floor and the front of the objects, from yellow, the nearest ones, to cyan](_static/point_cloud.jpg)

A point cloud is a set of points that moves with a body, a site or a reference frame, e.g., what a depth camera sees, the measurements of
a LIDAR, or a map. There is a point per column of a 3xN matrix.

```cpp
//                   name    source   what that is        points  size (m)
sim.add_point_cloud("map",  "world", TRAIL_SOURCE::BODY, points, 0.02);  // in the world, which does not move
sim.set_point_cloud("map", points);          // other points, of the color of the cloud
sim.set_point_cloud("map", points, colors);  // or with a color each: red, green and blue, from 0 to 1
sim.set_point_cloud_visible("map", false);
sim.remove_point_cloud("map");
```

`get_camera_point_cloud()` gives the points that a [camera](sensors_and_cameras.md#cameras) sees, in the world, with their colors:

```cpp
sim.start_camera("head", 30.0, true);    // with depth
sim.set_annotations_in_cameras(false);   // the camera must not see the points
sim.add_point_cloud("seen", "world", TRAIL_SOURCE::BODY);

// In the loop: a pixel of every 8 rows and 8 columns
const auto cloud = sim.get_camera_point_cloud("head", 8);
sim.set_point_cloud("seen", cloud.points, cloud.colors);
```

- The points are squares that face the camera, of 1 cm by default. The objects in front hide them.
- For a sensor whose measurements are in its own frame, use that frame as the source, or the `pose` of `add_point_cloud()`.
- The sky and the horizon have no points in `get_camera_point_cloud()`.
- The points that are not finite (NaN) are ignored, so that the measurements of a sensor can be given as they are.
- There can be a **million points** at most per cloud. On a GPU, some tens of thousands take almost no time.
- It is drawn where the [arrows](#arrows), the [texts](#texts), the [zones](#zones) and the [ghosts](#ghosts) are: in the window, in the
  images of the cameras (unless `set_annotations_in_cameras(false)`) and in the
  [recordings](simulation.md#record-and-replay-a-simulation), but not in the depth nor in the images rendered with Filament.
- In a recording, each point takes 6 bytes, or 9 with its color, every time that the points are set: 5000 points, 15 times per second,
  are 27 to 41 MB per minute.

In the example [`cameras`](examples.md), a point cloud shows what the camera of a quadruped sees.

## Layers

A layer shows or hides many elements at once, e.g., all the zones that represent the constraints of a robot, or all the obstacles.

```cpp
using LAYER_ELEMENT = Simulator::LAYER_ELEMENT;
sim.set_layer(LAYER_ELEMENT::ZONE, "table limit", "constraints");  // the layer is created the first time
sim.set_layer(LAYER_ELEMENT::ZONE, "wall limit", "constraints");
sim.set_layer(LAYER_ELEMENT::TEXT, "wall label", "constraints");

sim.set_layer_visible("constraints", false);  // hides the three of them
sim.remove_layer("constraints");              // they go back to the layer "default"

sim.set_layer(LAYER_ELEMENT::BODY, "shelf", "obstacles");  // an object
sim.set_layer(LAYER_ELEMENT::BODY, "arm_base", "robots");  // a robot, by its base
sim.set_layer(LAYER_ELEMENT::CAMERA, "front", "cameras");  // a camera of the model
sim.set_layer(LAYER_ELEMENT::LIGHT, "lamp", "lights");     // a light of the model
sim.set_layer(LAYER_ELEMENT::SENSOR, "imu", "inertial");   // the sensors of a site, by the name of the site
sim.set_layer_visible("sensors", false);                   // hides the other ones
```

In the window, **View > Layers** opens a [panel](gui.md#layers) to do it with the mouse.

- The elements that can be in a layer are the bodies (objects and robots), the cameras, the lights and the sensors of the model, the reference frames, the trajectories and trails, the
  arrows, the texts, the callouts, the texts on the screen, the measurements, the zones, the ghosts and the point clouds. The type is needed because, e.g., a zone and an arrow can have the
  same name.
- Each element is in **one layer**. At first, it is `default`, which always exists, `sensors` for the sensors, or `measurements` for the [measurements](#measurements).
- An element is seen if it is shown and its layer is shown too. So what was hidden on its own, e.g., with `set_zone_visible()`, stays
  hidden when its layer is shown again.
- What hangs from a body is in its layer, unless it has another one. So a robot moves whole, and its hand can have its own layer. What
  is drawn on a robot, e.g., a zone, always has its own layer.
- A camera or a light of the model is in the layer of its body too, unless it has another one. Its layer hides only
  [its drawing](#the-cameras-and-the-lights-of-the-model): the camera has the same images, and the light shines the same. A light without a name
  cannot have its own layer.
- The [sensors](#the-sensors-of-the-model) are at first in the layer `sensors`, wherever they are, to show or hide them all at once. The layer exists if the model has
  sensors on its sites. All those of a site are one element, e.g., an IMU. A hidden sensor measures the same. It is not seen either if its body is hidden.
- What is in the world itself, e.g., the floor, is not in a layer: it is always shown.
- The layers do not change the simulation: **a hidden body still collides**, and the cameras of the scene see it. The other elements
  of a hidden layer, which are only drawn, are not in the images of the cameras.
- `save_model()` writes the layers of the bodies, the cameras, the lights and the sensors, and whether they are hidden, and `load_model()` reads them. The [callouts](#callouts),
  the texts on the screen and the [measurements](#measurements) are [saved](#what-is-saved-with-the-scene) with theirs. The other elements are only of the program.
- The [recordings](simulation.md#record-and-replay-a-simulation) have the layers of everything, and what was hidden too. So a layer that
  was hidden during the simulation can be shown in the replay.

## What is saved with the scene

What is done in the [editor](gui.md#editor) can be used later in a simulation: `save_model()`, or **File > Save**, writes it in the XML file, and
`load_model()` reads it.

| Saved | Not saved |
|---|---|
| The [layers](#layers), and which ones are hidden | Arrows, texts in the world, zones, ghosts and point clouds |
| [Callouts](#callouts), [texts on the screen](#texts-on-the-screen) and [measurements](#measurements) | Smoke, flames, lasers, pens and trajectories |
| The view: its mode, what it shows, and its camera | The panels of the window, and its layout |

In the file, they are custom texts, which MuJoCo ignores. So its `simulate` and any other program open the same file, without them:

```xml
<custom>
  <!-- Written by mujoco_stage 2.52.0 (...) -->
  <text name="mujoco_stage_layer:obstacles"
        data="body:box; body:shelf"/>
  <text name="mujoco_stage_callout:tool"
        data="site=tool; text=The tool; position=0.2 0.3; style=card"/>
  <text name="mujoco_stage_view" data="mode=wireframe; haze=false"/>
  <text name="mujoco_stage_version" data="2.52.0"/>
</custom>
```

- Only what is not as usual is written. A scene without any of this has no custom texts.
- **What the program does after `load_model()` goes first.** It can change the view, and its `add_callout()` replaces the one of the file with the same name.
- When another model is loaded, what the file had is removed, and the view is as before.
- The file of a font is copied next to the scene, in `assets`, as the meshes.
- A callout of a reference frame is not saved, since the frame is of the program.

## Center of mass

```cpp
//                     body      radius  opacity  ground projection  radius of its disc
sim.add_center_of_mass("pelvis",  0.05,   0.6,     true,              0.03);  // the defaults
DQ p = sim.get_center_of_mass("pelvis");  // in the world, a pure quaternion
sim.remove_center_of_mass("pelvis");
```

It is the center of mass of the body and everything attached below it: the floating base gives the whole robot, and the
first link of an arm, the arm. MuJoCo computes it from the masses of the model; an object that the robot holds is not
included, unless it is attached to it in the model.

It is drawn as a semi-transparent sphere with a chess pattern. As it is usually inside the robot, it is also seen
through it, fainter. The projection is a vertical line to the first surface below that is not of the robot (or z = 0, if
there is none), with a disc where it lands. Without its radius, the disc is 0.6 times as big as the sphere.
`set_center_of_mass_view(true)`, or "Center of Mass" in the GUI, shows those of all the robots.

In **Visualization**, enable **Center of Mass** to adjust the sphere. Enable **Ground Projection** to adjust
the disc independently. The mode and value of each marker apply to all robots.

- **Auto** multiplies the mean link size of each robot by the MuJoCo COM scale and the chosen factor.
  The editor starts at 0.60 for spheres and 0.85 for discs.
- **Model** uses the scene mean instead. This is the library default with a factor of 1.
- **Manual** sets the radius directly in meters.

For Auto and Model the disc has its own reference radius, 60% of the unscaled sphere radius.
Changing the sphere leaves the disc alone. Explicit markers from `add_center_of_mass()` keep their own radii.

```cpp
using Mode = mujoco_stage::Simulator::MARKER_SIZE_MODE;
sim.set_center_of_mass_size(Mode::AUTO, 0.6);
sim.set_ground_projection_size(Mode::MANUAL, 0.02);
const auto size = sim.get_center_of_mass_size();  // size.mode and size.value
```

These settings can be changed from any thread, even before loading a model. They stay with the simulator
across loads and edits and are not written to XML.

## Contacts

```cpp
for (const Simulator::Contact& c : sim.get_contacts("arm_link6"))
    std::cout << c.body << " touches " << c.other_body << " at " << c.point << " with " << c.force << std::endl;
```

They are the [contact points](https://mujoco.readthedocs.io/en/stable/computation/index.html#contact) that MuJoCo computes for a body and everything attached below it: the last link of an arm gives those of its hand,
and the base, those of the whole robot. Each one has:

| | |
|---|---|
| `body`, `other_body` | The body that is touched, and the one that touches it (`"world"` for the floor) |
| `point` | Where, in the world (a pure quaternion, as the next two) |
| `normal` | Unit vector, from `other_body` towards `body` |
| `force` | Force of `other_body` on `body`, with the friction (N) |
| `distance` | Between their surfaces (m), negative if one is inside the other |

There can be several between the same two bodies, e.g., one at each corner of a box: the total force is their sum, and
[`get_contact_wrench`](simulation.md#wrenches-of-the-bodies) gives their total wrench. For
example, to grasp a crate (see [welds](scene_builder.md)) only if the arm touches it:

```cpp
for (const auto& c : sim.get_contacts("arm_link6"))
    if (c.other_body == "crate")
        sim.set_weld_enabled("grasp", true);
```

They are those of the last step: while the simulation runs, a program that reads them at a lower rate can miss a short
one.

## Distances

```cpp
const Simulator::Distance d = sim.get_distance("arm_base", "table");
std::cout << d.body << " is at " << d.distance << " m from " << d.other_body << std::endl;
DQ to_the_table = d.other_point - d.point;  // the closest points, in the world (pure quaternions)
```

It is the shortest distance between two bodies, e.g., to avoid a collision before there is a contact. By default each one includes
everything attached below it: the base is the whole robot. `body` and `other_body` tell which links are the closest
ones. If a body is attached below the other, the upper one counts alone, e.g., two links of an arm, or a robot and the
`"world"`, which is the floor.

Use `BODY` to check one link and `BRANCH` to include its descendants. For example, to check the torso alone against an entire arm, use

```cpp
using Scope = Simulator::BODY_SCOPE;
const auto gap = sim.get_distance("torso", "arm_base", Scope::BODY, Scope::BRANCH);
```

The Scene tree does not affect this query. If either end has no collision geometries in its chosen scope, the query throws
`std::runtime_error`. The [ruler](#measurements) can also measure purely visual geometries.

The distance is negative if one is inside the other: it is the depth, and moving the first one by `other_point - point`
separates them. Only the geometries that can collide count, and a mesh is its convex hull (see [how MuJoCo computes it](https://mujoco.readthedocs.io/en/stable/computation/index.html#geom-distance)). Height fields and SDFs are
not supported.

## Measurements

```cpp
//                  name   bodies          between what             color
sim.add_measurement("gap", "box", "table", MEASUREMENT::SURFACES, {0.35, 0.85, 1, 1});  // the defaults
const double gap = sim.get_measurement("gap").distance;  // the one that is seen
sim.set_measurement_type("gap", MEASUREMENT::ORIGINS);
sim.set_measurement_color("gap", {1, 0.6, 0, 1});
sim.set_measurement_visible("gap", false);
sim.remove_measurement("gap");
```

A measurement is a line between two bodies with its length, in meters, which follows them. It is seen through what is in front. In the window,
the [ruler](gui.md#measuring-distances) adds them with two clicks.

By default both ends include descendants, as in [`get_distance()`](#distances). To measure from the torso alone to a whole robot, use

```cpp
using Scope = Simulator::BODY_SCOPE;
sim.add_measurement("clearance", "torso", "robot", Simulator::MEASUREMENT::SURFACES, Scope::BODY, Scope::BRANCH);
const auto ends = sim.get_measurement_scopes("clearance");
sim.set_measurement_scopes("clearance", ends.from, Scope::BODY);
```

Each end keeps its choice across changes to the Scene tree, saves and recordings. If one end is a descendant of the other,
the ancestor always counts alone, so the two sets of surfaces stay separate.

- `SURFACES` joins the closest points of the chosen surfaces. The distance is negative if they overlap.
  If an end has nothing that collides, what is only seen counts. The distance is always the
  shortest one, but the line does not jump when several places are almost as close: between two parallel faces, it is in the middle of what is in front of each
  other, and goes smoothly to the closest corner if one of them tilts.
- `ORIGINS` joins the origins of their frames, e.g., the centers of two boxes. It keeps the scopes for when you return to `SURFACES`.
- `"world"` is the floor, and whatever else is fixed in the world without a body.
- They are at first in the [layer](#layers) `measurements`, which exists while there are some.
- They are drawn where the [texts](#texts) are, also in the recordings, and are removed with any of their bodies. They are [saved with the scene](#what-is-saved-with-the-scene).

## Support polygon

```cpp
//                      body      opacity of the area
sim.add_support_polygon("pelvis",  0.35);  // the default
std::vector<DQ> vertices = sim.get_support_polygon("pelvis");  // in the world, counterclockwise from above
double margin = sim.get_stability_margin("pelvis");  // in meters, negative outside the polygon
sim.remove_support_polygon("pelvis");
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

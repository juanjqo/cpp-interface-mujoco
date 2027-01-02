# GUI and editor

To choose what the window of your program shows, see [The window of your simulation](window_options.md).

The window shows a GUI around the 3D view. To show only the 3D view, turn it off:

```cpp
Simulator sim;
sim.set_gui_enabled(false);  // before or after load_model()
sim.load_model(scene.build());
```

## Panels

The GUI surrounds the 3D view with docked panels: **Scene** (the tree of the model, with a search box: each joint is
between the body that it moves and the parent of that body, and the sites, cameras, lights and sensors are on their
bodies; **Show** chooses what is listed, also the geometries; select a body there or by clicking it in the 3D view, and
the highlight and yellow box cover the body alone when its row is expanded, or its whole branch when collapsed.
Search keeps the last expansion of the tree. This only changes the selection display. The ruler and the visibility
shortcuts keep their own rules. A mark shows the origin of the body: an orange point in a white ring, with a circle of red and white dashes if
the physics moves it; Escape clears the selection), **Properties** (the pose of the selected body:
position and rotation; its mass; follow it with the camera; or the data of the selected joint, site, camera, light or
sensor, e.g., the pose of a site in the world and in its body), **Joints** (positions
within their limits, and velocities), **Sensors**, and **Visualization** (shadows, reflections, joint axes,
contact forces, frames, labels, groups, ...). The **Profiler** shows what takes the time of a simulation step
(collisions, constraints, solver and the rest), the average, the standard deviation and the slowest step of the last 10 s
(the average is also a line in the chart), and the number of contacts,
constraints and iterations of the [solver](https://mujoco.readthedocs.io/en/stable/computation/index.html#constraint-solver). It measures the physics, not the program. **Plots** draws joints, sensors and signals
of the program (see [Plots](#plots)). **Messages** lists what happened (see [Messages](#messages)). **Library** has
the objects that can be added, with their images (see [Library](#library)). An editor also has **Physics**, with the integrator and the
timestep of the model (see [Editor](#editor)). **Layers** (View menu) shows or hides many elements at once (see [Layers](#layers)). **Plugins** has the settings of the
[plugins](plugins.md#settings), and their buttons, values and drawings, if they have some. The panels can be moved, docked elsewhere
and closed (View menu). **View > Camera windows** shows the images of a camera in a floating window (see
[Cameras](sensors_and_cameras.md#cameras)). The menu bar has the simulation controls (also reset to a keyframe), the camera (free, following
a body, or a camera of the model) and the version and license of the library (Help > About mujoco_stage), and
the status bar shows the simulation time, the real-time factor, the time to compute a step and the timestep, the
[integrator](simulation.md#integrator), and the frame rate (place the mouse over each one to see what it is). On its right are the name of the
model, and the version and the author of the library (a click opens About), as far as they fit.

## The bars of the 3D view

| Bar | Where | What it does |
|---|---|---|
| **Tools** | On the left | Selects, moves, rotates and scales the objects, [measures](#measuring-distances) between them, and fits them to the view |
| **View modes** | Above | Chooses how the scene is drawn |
| **Navigation** | On the right, below the navigation gizmo | Moves the view, and changes its projection or its camera |

They do not add objects: the **Add** menu does.

**View > Large tools** makes the buttons of the three bars larger, e.g., for a large screen, as far as they fit in the 3D view. As well as:

```cpp
sim.set_large_tools_enabled(true);   // also before load_model()
```

They are shown at first, and the **View** menu hides them, as well as the status bar: then, the name of the library and its author are in a
corner of the 3D view. A program can also hide the menu bar, e.g., for a demo with only the 3D view and the plots,
after `load_model()`:

```cpp
using PANEL = Simulator::PANEL;

for (const PANEL& panel : {PANEL::TOOLS, PANEL::VIEW_MODES, PANEL::NAVIGATION_GIZMO, PANEL::MENU_BAR, PANEL::STATUS_BAR})
    sim.set_panel_visible(panel, false);
```

Without the menu bar, only the program shows it again, with the same function or `reset_panels()`, but the keys, e.g., Space, still work. `set_gui_enabled(false)`
hides the whole GUI.

## Several views

**View > Layout** divides the 3D view, to see at the same time what some cameras of the scene see: side by side, stacked, one large view and
two small ones, or four views. The 3D view is always the first one, in the top-left corner, and the only one where the objects are selected and
moved.

- The other views take the cameras of the scene, in order. The list over each image chooses another one. If there are no more cameras, the
  view has a button that adds one with what the 3D view shows.
- They have the controls of the [windows of the cameras](sensors_and_cameras.md#cameras): the colors or the depth, the renderer, the
  resolution, and the eye, which hides the controls and the list so that the image has more room.
- Drag the lines between the views to change their sizes. **View > Reset layout** goes back to a single view.

```cpp
using LAYOUT = Simulator::LAYOUT;

sim.set_view_layout(LAYOUT::ONE_AND_TWO, {"head", "hand"});  // without names: the cameras of the model, in order
sim.set_view_layout(LAYOUT::SINGLE);
```

The layout is of the window: it is kept when another model is loaded, and it is not saved in the XML file. The cameras are rendered 30 times
per second while their views are shown.

## Moving the camera with the mouse

Drag in the 3D view with the left button to rotate the camera, and with the right button to move it. The cursor shows it: two
curved arrows, or a closed hand. The scene follows the cursor, from any side and with any zoom. With Shift, the right button moves it in the horizontal
plane. The wheel, or a drag with the middle button, zooms.

The first three buttons of the **Navigation** bar do the same with only the left button, as in Blender. They are for the camera, not for
the objects. Hold one, and drag:

| Button | Drag |
|---|---|
| Magnifier | Up to go nearer, down to go away |
| Hand | The scene follows the cursor. With Shift, in the horizontal plane |
| Two curved arrows | Rotates the camera |

The drag can go out of the 3D view, and when the cursor arrives at a side of the window it goes on from the other one (not on Wayland).
The hand is disabled while the camera follows a body. With a camera of the model, which does not move, only the last button is shown. There is none if the
3D view is too low for them. **View > Navigation gizmo and bar** hides them, with the gizmo.

**5**, or the button with a grid, changes between the view in perspective and the **orthographic** one, in which what is far
looks as large as what is near, e.g., to align objects or to compare their sizes. It is also in the Camera menu, and
`sim.set_orthographic_view(true)` in the code.

The button with a **camera** looks from a camera of the scene, and another click goes back to the free view. If there are several, it opens
a list to choose one. In the code, it is `sim.set_view_camera("name")`. The cameras are drawn as pyramids in the editor, and in other programs with
**Visualization > Cameras**; the selected one is always drawn (see [The cameras and the lights of the model](visualization.md#the-cameras-and-the-lights-of-the-model)).

**F**, or the last button of the **Tools** bar, moves the camera to see the selected object whole, with all that hangs
from it (e.g., the base of a robot is the whole robot). If nothing is selected, it is the whole scene, without its floor. The
direction of the camera does not change, and it stays inside the walls of an environment if there is room. It is also in the Camera menu, and `sim.fit_view("name")` in the code.

What is very near the camera is not drawn. In MuJoCo that distance depends only on the size of the scene ([`<map znear>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#visual-map-znear)), and
small objects would be cut in a large room. Here it is also at most 2 % of the distance to the point that the camera
looks at, down to 1 cm. The cameras of the model keep the distance of MuJoCo.

## Moving bodies with the mouse

**Ctrl + drag** in the 3D view interacts with the selected body, as in MuJoCo's simulate (MuJoCo's [perturbation](https://mujoco.readthedocs.io/en/stable/programming/visualization.html#perturbations)):
left drag rotates it, right drag moves it up, down and to the sides (with Shift, or seen almost from above or below: in the horizontal plane). While the simulation steps, a spring
force pulls the body towards the mouse, so the robot and its controller respond (e.g., push a quadruped to test its
balance, or lift an object into a gripper); while it does not run, free and kinematic bodies are moved to the mouse at
once. The force is only applied while dragging.

The **gizmo** moves (W) and rotates (R) the selected body with handles, in the world or body axes
(with the **Tools** bar, whose button with three axes chooses between them; Q hides it). It moves free bodies (objects, floating bases),
kinematic bodies, and fixed bodies attached to the world, such as the base of a fixed robot, which moves the whole
robot, and sites, cameras and lights, and the axis of a [joint](#making-a-robot). In the [editor](#editor), it also moves the links of the robots; otherwise, bodies moved by their joints have none. A dragged body is held at the gizmo, also while the
simulation runs (free bodies are released with zero velocity). Fixed bodies, sites, cameras and lights keep their new pose, also in `edit_scene()`;
`reset_simulation()` puts free and kinematic bodies back, unless they were moved before the simulation started (at time
0): then they start where they were placed. The **navigation gizmo**, in the top-right corner, shows the
axes of the world (X, Y, Z), as in Blender: click an axis to look along it, or drag the gizmo to turn the camera.

While something is moved in the editor, a dashed line goes from it to the first surface below, with a circle there, to see where it is:

![A mug is moved over a table: a vertical dashed line ends in a circle on the table, with the position of the mug](images/move_guide.jpg)

The numbers are the position of its origin in the world, in meters. Without the line (**Visualization > Move guide**), how far it is moved is
written beside it instead. See the [move guide](visualization.md#the-move-guide), also to have it in your own programs.

To turn an object by an exact angle, e.g., 90 degrees, hold **Shift** while you drag a ring of the gizmo: the angle has whole degrees. They go
one by one while the mouse is slow, and five by five while it is fast. The angle is written where the drag started, and it starts at 0 in each drag.

With **Scale** (S, as in Blender), the gizmo makes the selected object or site larger or smaller: drag a handle to change it along one of its own
axes, or the one in the center to change all of them. The axes that its shape needs to keep equal change together, e.g., those of the radius of a cylinder.
The origin of the object stays where it is, and its density too, so the mass changes as its volume. The yellow box shows the new size of an object with meshes until
the mouse is released. It has no handles for the robots, the floors and the environments. When the mouse is released, the tool goes back to **Select**, so that the next click
selects another object. It is `scale()` of the scene builder, and it can be undone.

The **View modes** bar, beside it (below it, if the 3D view is narrow), chooses how the scene is drawn: **wireframe**,
**normal**, **dynamic** (how each body moves, the centers of mass and the support polygons), **collision** (only what can collide) and
**realistic**. They are the [view modes](visualization.md#view-modes) of `set_view_mode()`. The button on their left, a ball with lines, shows
and hides the [cameras and the lights](visualization.md#the-cameras-and-the-lights-of-the-model) of the model, in any mode, and the one with waves, its
[sensors](visualization.md#the-sensors-of-the-model) with their sites. Both are on at the start in the editor. The third one, an axis with an arrow around it,
draws the [joints](visualization.md#the-joints-of-the-model), also through the robot.

## Adding and changing objects

The **Add** menu (or a right click on a body or a joint of the Scene panel) adds a **site** to the selected body: a
sphere, a capsule, a cylinder, an ellipsoid, a box or a plane (a thin box) that the body carries, without mass or
collisions, so the robot moves as before. It is useful, e.g., to mark a link with the primitives of a constraint. Place
it with the gizmo, or with exact values in the Properties panel, relative to the world or to its body, and change its
name, size, color and material there. To move it to another body, drop it on that body (or on the joint that moves it) in the
Scene panel: it stays where it is in the world. The program reads its pose with `get_site_pose()`.

**Help**, at the end of each submenu from **Object** to **Light**, opens a window where Cappy explains it: what it adds, how, each of its items, and
when they are disabled. With what is selected now, it says whether they can be added, and what to do if not. For example, **Geometry of a body** is
disabled until a body is selected, since it adds a shape to it. The window can stay open while you work. From the code:

```cpp
sim.show_help(Simulator::HELP::GEOMETRY);
sim.show_help(Simulator::HELP::NONE);  // closes it
```

The menu also adds **objects with physics**: a box, a sphere, a cylinder or a capsule. In the Properties panel, change their
name, shape, size, color, mass and friction, whether they collide, and their type: free, fixed or kinematic (it moves and
pushes the others, but nothing moves it). The mass stays the same when the size changes there, and not with the [Scale tool](#moving-bodies-with-the-mouse).
The free objects with several parts, as most of those of the [Library](#library), only have the **Mass** of all of them there: each part keeps its share.

**Material**, below them, is what the object looks made of: metal, gold, paint, plastic, rubber or crystal, or your own values of
**Metallic** and **Roughness**. It keeps its color, except with **Gold**. It is only seen in the
[view mode](visualization.md#view-modes) `REALISTIC` and in the [realistic images](#realistic-images), except the color of **Gold** and the transparency of
**Glass, crystal**, also for clear acrylic: the last value of the color changes how much it is seen. In those images it also distorts
what is behind it.

**Image** puts a PNG image on the object, e.g., of wood, and **Repeat** sets how many times it is repeated along each side. It is seen
in all the views. The object becomes white, to see the image as it is, and its color tints it. The floor can have one too.

**Relief** and **Rough. map** are for the other images that the materials of, e.g., [Poly Haven](https://polyhaven.com/textures) have:
the normal map (PNG, of the OpenGL kind: `nor_gl`) and the roughness map. They are repeated with the image, and are only seen in the
view mode `REALISTIC` and in the realistic images.

In the [editor](#editor), the bodies of a robot have a material too, and also a **Color**, or one for each color of their shapes. To
change only one shape, choose it in the Scene panel, with **Show > Geometries**.

**Add > Asset** adds an object of the library: furniture, cardboard boxes, glassware, a floor or a monkey (see
[Assets](scene_builder.md#assets)). It is placed on the ground, in the nearest free place to where the 3D view looks. A floor
replaces that of the scene.

**Add > Environment** adds a complete place with its floor and its lights, a laboratory or a warehouse (see
[Environments](scene_builder.md#environments)). It is placed at the origin, and replaces the floor and the lights of the scene. Choose
the view mode **Realistic** to see its light.

All of them are also in the [Library](#library) panel, with their images.

The floor is in the Scene panel, under `world`: click it to select it, and press **Del** to delete it.

**Add > Robot or model** adds to the scene all the bodies of a MuJoCo file ([MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html), `.xml`), e.g., a robot of
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), with its joints, actuators, sensors, meshes and textures, at
its "home" keyframe if it has one. In the [editor](#editor), you can also drop the file on the window. It asks for a name, with which
the names of its joints, bodies, etc. start (`ur5e_elbow_joint`), so the same robot can be added several times. The model is placed on
the ground, in the nearest free place to where the 3D view looks: move it with the gizmo. Its floor, its lights and its cameras are not
added, nor its physics options. If they differ from those of the scene, MuJoCo says it in the Messages panel.

**Add > Mesh** adds an object from an STL, OBJ or MSH file, which can also be dropped on the window of the editor. These files do not
say their units: choose them, and check the size that the window shows. It is a free object of 1 kg, on the ground: change its type, its
mass, etc. as those of the others. It collides as its convex hull, so a mug is full.

**Add > Floor** adds an infinite floor at z = 0, with collisions, if the scene has none. To change
its color, its image and its material, or to delete it, select the world in the Scene panel, and then the floor in the Properties panel.

**Duplicate** (Ctrl+D, or a right click in the Scene panel) copies the selected site, camera or light, or a body of the world with
everything on it: an object, or a whole robot with its joints, actuators and sensors, in the posture that it has now. The
copy is placed beside the original one, and the names of what it has end in a number: `box_2`, `joint1_2`, ...

**Add > Sensor** adds an IMU, a force/torque sensor, a touch sensor, a rangefinder or a camera, as the
[scene builder](sensors_and_cameras.md#sensors) does, and they are placed and moved to another body in the same way. The Properties panel shows
what a sensor measures (right click: plot it). A camera added in the world is in front of the 3D view, and looks in the same
direction; **Align with the view** moves it there, to see exactly what the 3D view shows. Its field of view can be changed. The program reads them by their names, e.g., with
`get_wrench()` or `start_camera()`.

**Add > Camera with this view** adds a camera that sees exactly what the 3D view shows: move the view until you like it, and add it. The
camera is in the world, with the pose and the field of view of the 3D view, and its images have the shape of the 3D view, with 640 pixels on
their longest side. The view stays where it is, so move it to see the new camera. With an orthographic view, the camera is in perspective,
and sees the same height at the point that the view looks at.

**Add > Light** adds a **spot** light (a cone, as a lamp) or a **sun** (a directional light, from far away). In the world, it shines down on what
the 3D view looks at; on a body, along its x axis and without shadows, since the body would cover it. Place it as the
others, with its direction instead of a rotation, or with **Align with the view**. The Properties panel also turns it on and
off, and changes its type, its color, the angle of its cone and whether it casts shadows. A light of the model without a name
needs one to be changed: the panel gives it. MuJoCo draws at most 8 lights, with the headlight.

What was added in the window can be deleted (Del) and changed, but not what the program or the model has, since the program
can be using it. Each of these changes recompiles the scene as
`edit_scene()` does, so with large meshes the simulation stops for some tenths of a second. They are lost when the
program ends, unless they are saved in a file (see [Editor](#editor)).

## Library

The **Library** panel shows the assets, the environments and the robots with an image of each one. Double-click one to add it to the scene, as the
**Add** menu does. A click selects it, and if the panel is wide enough, it says at its right what it is and its size. Choose a
category at the left, or search by name or by description (e.g., `oak`).

Or drag one to the 3D view, to choose its place: a box shows where it would be. It rests on what is under the cursor, such as the
floor or a table. On a wall, or on the side of a table, it is put in front of it. Press Esc to cancel it. The floors and the
environments have only one place, so they can be dropped anywhere in the 3D view. A program does the same with the pose of
`add_asset()`, `add_robot()` or `add_model_from_file()`, in `edit_scene()`.

In the [editor](#editor), the panel is open from the start, below the 3D view and beside **Messages**. It grows with the window, e.g.,
when it is maximized, until you change its height; **View > Reset layout** makes it follow the window again. In other programs, open it
with **View > Library** or **Add > From the library**, or from the code, after `load_model()`:

```cpp
sim.set_panel_visible(Simulator::PANEL::LIBRARY, true);
```

The images are rendered the first time that they are seen, in their own thread: neither the simulation nor the window wait for them.

### Robots

`mujoco_stage_editor` has the [generic robots](robots.md) in the category **Robots**. For real ones, add the folder `models` of a copy of
[mujoco_stage_robots](https://github.com/juanjqo/mujoco_stage_robots) (see [Your folders](#your-folders)). Another program adds the robots that it wants,
such as those of the robots library, of mujoco_stage_robots, or its own:

```cpp
sim.add_library_robot("Generic manipulator", GenericManipulatorRobot::description(), "An arm with 6 joints");
```

A robot is added at its home keyframe, and the names of its bodies, joints, etc. start with that name: `generic_manipulator_`.

### Your folders

**Add folder...**, at the left of the panel, adds a folder with models, such as a copy of
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie). The panel then shows the models (`.xml`) that are in it and
inside its folders, and a double click adds one to the scene in a free place. From the code:

```cpp
sim.add_library_folder("/home/user/mujoco_menagerie");
```

- The image of a model is the `.png` file with its name, if there is one next to it (`go2.png` for `go2.xml`). Otherwise, it is
  rendered. Next to **Search**, choose **Studio** (default) or **Original**. Studio gives objects a grey background and a soft
  shadow. If a robot includes a ground plane, Studio shows it as a grey surface under the robot.
  For pictures with a blue background in `mujoco_menagerie`, it renders the model and keeps the picture as a fallback.
  Original shows the picture as it is, or renders the model with the preview floor and light.
- The variants of a model, such as `go2.xml` and `go2_mjx.xml`, share an image. Select it, and choose one at the right, where the
  panel also says how many bodies, degrees of freedom and actuators it has, or why it cannot be added.
- The files named `scene*` are left out if the folder has others, since they are the same robot with a floor and lights.
- A file named `environment_*`, such as `environment_kitchen.xml`, is an [environment](scene_builder.md#environments), and is also in the
  category **Environments**. It is added at the origin, and replaces the floor and the lights of the scene.
- A [robot that is saved](#making-a-robot) in one of the folders appears there at once.
- Right-click the folder to read it again, if its files changed, or to remove it from the panel. Its files are never changed.

`mujoco_stage_editor` keeps the folders for the next time, with the recent files (see [Editor](#editor)).

## Making a robot

In the [editor](#editor), a robot is made of objects that carry each other, with joints between them:

1. Add the links with **Add > Object**, and give them their shape, size and mass. Place them as they are when the joints are at 0.
2. In the Scene panel, drop each link on the body that carries it (one that is joined to the world, as a pendulum, does not need it: see the next step). It stays where it is in the world, and it is then fixed to that body. **On**, in the
   Properties panel, does the same. To take it off, drop it on the world.
3. Select a link, and choose **Add > Joint** (or right-click the link): a **hinge**, a **slide** or a **ball**. Its axis is at first the z axis of the
   link, through its origin. The new objects are free: if one is still in the world, the joint first fixes it there, where it is now.
4. Place the axis with the gizmo: W moves it, and R turns it. The Properties panel has its exact position and direction in the frame of the link, **Along X**,
   **Along Y** and **Along Z**, its limits, its damping, its friction and its armature (the inertia of its motor).
5. With the joint selected, choose **Add > Actuator**: a **motor** (its command is a torque or a force), or one of **position** or of **velocity**. Its name and its
   gains are in the properties of the joint. The gains that it has at first are for the inertia that it moves: change them if you add more links after it.
6. In the **Joints** panel, move the joints to where the robot starts, and press **Set as home**. **Simulation > Reset to keyframe > home** takes them back there, and
   the actuators of position hold them. **Reset** takes them to 0.
7. Right-click the base, and choose **Save only this as...** (or **File > Save only ... as...**), to use the robot in other scenes.

Both files, that of the robot and that of the complete scene (**File > Save**), are MuJoCo XML files: its `simulate` opens them too, if its version is that of
mujoco_stage or a later one. An old one may not know what is in them (e.g., 3.3.6 does not open the actuators nor the `.ktx` textures).

The links can be changed at any moment, as the objects: their shape, size, color and mass (only that of the link, without those that it carries), and their pose, with the gizmo or in the
Properties panel. A link moves with its joints and with what it carries, and its joints keep their positions. To make a robot with a floating base, change the **Type** of its base to **Free**. The Scale tool is not for the links.

**More shapes.** With a link selected, **Add > Geometry of a body** adds a box, a sphere, a cylinder, a capsule or an ellipsoid to it, at its end along its z axis and with
its density. It is then selected: the gizmo moves it (W) and turns it (R) on the link, the Properties panel has its shape, its sizes, its pose and its color, and Del removes it.
The **Geometries** of a link, in its properties, list all of them, also in the robots of a file. When a shape changes, the mass stays the same: that of the link is in its
properties, and changes all its shapes in proportion.

**Closed chains.** To close a loop, such as that of a four-bar linkage, place the links with their ends together, select one of the two that meet, and choose **Add > Connection**
and the other one. It keeps two sites, one on each link, at the same point, where the links are the closest. The properties of each site say how far it is from the other one. If
you move one, **Bring the other site here** puts both at the same point again, without moving the links, and **Delete the connection** leaves the sites. Press play to see it move.

**The saved robot** has only its links and what is on them, without the floor, the lights and the other objects. The window proposes the first folder of the [Library](#your-folders), where
the robot appears at once. Otherwise, add its folder with **Add folder...**.

A link does not collide with the one that carries it.
Everything can be undone, and it also works with the links and the joints of a robot of a file. Without the editor, only with what was added in the window. In the code, see
[Making a robot](scene_builder.md#making-a-robot).

## Undo and redo

**Undo** (Ctrl+Z) and **Redo** (Ctrl+Shift+Z or Ctrl+Y), in the Edit menu, are for the changes of the scene made in the
window: what was added, duplicated, deleted, renamed or moved to another body, the new poses and properties, and the integrator and
the timestep of the Physics panel. The simulation goes on, and
what was deleted comes back as it was. They do not undo the motion of the simulation, nor the joints and the free bodies
that were moved by hand after it started. When the program changes the scene (`edit_scene()`, `set_initial_pose()`,
`set_site_properties()`, `set_timestep()`, ...), the previous changes can no longer be undone. `sim.undo()` and `sim.redo()` do the same from the code.

## Trails

The **Trails** of the Properties panel draw the line that the selected body, or one of its sites (e.g., an end effector),
leaves as it moves, with the color, the width and the length that you choose. With **Air** instead of **Line**, it is the air behind a
bullet in slow motion. For the program, they are trajectories with the
names `gui:body:NAME` and `gui:site:NAME`, and they are removed with their body. **Visualization > Trajectories** lists all the lines, also the
[trajectories](visualization.md#trajectories) of the program, to hide them or to start the trails again.

## Measuring distances

The **ruler** of the **Tools** bar (M) draws a line between two objects with the distance between them, in meters. Click the first one, and then the
other one, which can be the floor. The line follows them, also while the simulation runs, and is seen through what is in front. Then, the tool goes
back to **Select**: press M again to add another line. Esc forgets the first object, or leaves the ruler.

![The ruler: the corners of a box around a robot arm, the first object, and around the crate under the cursor, with a line to it and the text "From arm_base to crate"](images/ruler.jpg)

Before the click, the name of the object under the cursor is next to it, and the corners of a box show what would be measured:

- Each click uses the expansion of that body in **Scene**. Expand a torso to measure just the torso (**Body**). Collapse it to include the
  arms and everything else below it (**Branch**). A body without children and the world use **Body**.
- Each end keeps its choice even if you change the tree between clicks or later. If one end is inside the other branch, only the parent body's
  own surfaces count at that end.
- A floor and an environment only show their name.
- The text is gray if there is nothing to measure there, or the body has no name.

The **Scene** panel has them below the tree, in the group **Measurements**, those of the program too, with the names of the two objects and the distance.
Open one to see its two objects, which are shortcuts: a click selects the real one in the tree. A right click on the group hides, shows or deletes all of
them. The new one is selected: the line of the selected one has a yellow outline in the 3D view, to find it. **Del**, or
**Delete** in its menu (right click), removes the selected line, and the two objects stay. Its **Properties** are:

- **From** and **To**, the two objects. Click a name to select it. For **Surfaces**, switch each end between **Body** and **Branch** here.
- **Between**, what is measured:
  - **Surfaces** is the shortest distance between the two, i.e., the free space. It is negative if they overlap. Between two
    parallel faces, the line is in the middle of what is in front of each other.
  - **Origins** goes from the origin of one to that of the other, e.g., between the centers of two boxes.
- **Color**, of the line and its text, with its opacity.
- **Shown** hides the line. All of them can be hidden at once with their [layer](#layers), `measurements`.

**Visualization > Measurements** has the same list, to compare the values.

The lines are only drawn: they are removed with their objects, and **Undo** does not bring them back. They are [saved with the scene](visualization.md#what-is-saved-with-the-scene). A program does the
same with [`add_measurement()`](visualization.md#measurements).

## Callouts and texts

![A callout of a crate, with its text on a dark card, and its properties at the right: its style, its font and its three colors](images/callouts.jpg)

A [callout](visualization.md#callouts) explains a part of the scene, as in a video: a text on the screen, with a line to an object. To add one:

1. Select a body or a site, and choose **Add > Text > Callout**, or **Add a callout** in its menu (right click) of the Scene panel. With the base of a
   robot, the frame is around the whole robot.
2. Write its text, which is selected in the **Properties** panel.
3. **Drag the text** in the 3D view to its place. It can also be done while the simulation runs.

**Add > Text > Text on the screen** adds a text without an object, e.g., a title.

A click on a text selects it, and **Del** removes it. Its **Properties** are its text, its object, whether the frame is also around what hangs from it,
its [style](visualization.md#styles-of-the-callouts), its [font](visualization.md#fonts) (one of the library, or **From a file...**), its size, its colors (the main one, that of the line and that of the text) and its position. The **Scene** panel lists all of them in
the group **Callouts and texts**, those of the program too. A right click on the group hides, shows or deletes all of them.

They are only drawn, and **Undo** does not bring them back. They are [saved with the scene](visualization.md#what-is-saved-with-the-scene). A program does the same with
[`add_callout()` and `add_screen_text()`](visualization.md#callouts).

## What the program draws

If the program adds [smoke](visualization.md#smoke-and-sparks), **Visualization > Smoke** turns it on and off, and changes its intensity.
**Visualization > Pens** chooses which [pens](visualization.md#pens) draw, and **Clear the drawings** removes what they drew. **Visualization > Flames** and **Lasers** do the same with its [flames](visualization.md#flames) and its [lasers](visualization.md#lasers), and **Arrows**, **Texts**, **Zones**, **Ghosts** and **Point clouds**, in the same panel, show and hide its [arrows](visualization.md#arrows), its [texts](visualization.md#texts), its [zones](visualization.md#zones), its [ghosts](visualization.md#ghosts) and its [point clouds](visualization.md#point-clouds).

## Exact poses and joint positions

For exact values, the **Pose** fields of the Properties panel set the position (m) and the rotation of those bodies,
as in Blender, CoppeliaSim and Omniverse: drag a value, or double-click it to type one. The rotation is shown as Euler
XYZ angles in degrees (about the world X, then Y, then Z axes: roll, pitch and yaw, as Blender's and Omniverse's
default) or as a quaternion. **Move to origin** takes the object to the position 0, 0, 0, without rotation: `DQ(1)`, also in the frame of a
body if the pose is relative to it. An object whose origin is in its center is then half under the floor. The **Joints** panel has a slider per hinge and slide joint, within its limits, which is also in
the **Properties** of the joint: click it in the Scene panel. It moves
the joint as `set_joint_positions()` does, holds it there while dragged, and then its actuator (and the program) move
it again.

The Properties of a joint also list its sensors, as those of a site, with what they measure: click one to select it, or right-click its values
to plot them. The position and the velocity above them are those of the simulation, and need no sensor.

## Layers

![The Layers panel, with the layers constraints, which is hidden, and default, and the elements of each one](images/layers.jpg)

**View > Layers** opens a panel with the [layers](visualization.md#layers) and what each one has: the objects and robots, the cameras, the lights, the sensors, the
reference frames, the trails and trajectories, the arrows, the texts, the callouts, the measurements, the zones, the ghosts and the point clouds, of the program or
added in the window.

- The **eye** of a layer hides everything in it, or shows it again. What is gray is not seen.
- **Drag** an element to another layer to move it, or use its menu (right click), which also moves it to a new layer.
- **New layer...** adds an empty one, and the menu of a layer (right click) removes it. What it has goes to the layer `default`.
- **Layer**, in the Properties panel, is that of the selected camera, light, sensor or body, also of a part of a robot, e.g., its hand. A robot moves whole to
  another layer, except the parts that have their own.

A hidden body is still in the simulation: the panels say **Hidden, but it still collides**. A click in the 3D view goes through it, but
it can be selected in the Scene panel.

The **eye in Scene** temporarily hides a body in the 3D view. The eye of a base (a direct child of the world) hides
the entire model, including parts in other layers. Click the eye of a link to hide only that body, or **Shift + click**
to hide the link and all its descendants, even in a collapsed branch. Shift + click again to restore the branch.
This preserves individual eyes, nested hidden branches and hidden layers. A dimmed open eye means that an ancestor
or the layer is hiding the body.

**Alt + click** an eye to isolate a model by its base, or a single link by its own eye. The isolated eye has a blue
background. Alt + click another eye to switch targets, or repeat on the blue eye to restore the previous view.
Isolation can reveal the selected body temporarily, even inside a hidden branch. Other eyes in an isolated model
and all layer settings still apply. A regular click on the blue eye ends isolation and toggles its usual setting.
The eyes in Scene do not affect physics or camera images and are not saved with the model.

Select a body in **Scene** or in the 3D view to use the visibility shortcuts.

- **H** hides the selected body, or the entire model if its base is selected.
- **Shift + H** isolates the selection, like Alt + click, keeping the chosen floor. Repeat to restore the previous view.
- **Alt + H** ends isolation and opens all eyes in Scene, including hidden branches. This also works without a
  selection. Hidden layers stay hidden.

Select a body and press **/** (also on the numeric keypad) or choose **View > Local View** to frame the body
and its descendants. Local View starts with the eyes of that branch open. Hidden layers stay hidden.
Local View always uses **Grid**. If you enter from Realistic, it temporarily switches to the classic renderer.
The floor selector shows Grid until you leave Local View.
You can move the camera and use the eyes within the branch. Press **/** again or click **Local View** in the
3D view to restore the previous camera and eyes, even if the selection has changed. Changes to the model
and its layers are kept.

A program can do the same:

```cpp
sim.set_body_visible("forearm", false);        // only that link. With a base, the whole model
sim.set_body_visible("forearm", false, true);  // and all that hangs from it
sim.set_isolated_body("robot_base");           // only that robot. "": the others too
sim.show_all_bodies();                         // opens all the eyes
sim.set_local_view("gripper");                 // "": back to the view from before
```

Layer changes can be undone and redone (Ctrl+Z, Ctrl+Shift+Z). Those of the bodies, the cameras, the lights and the sensors are saved with the scene. The changes that the
program makes cannot be undone.

In a [replay](simulation.md#record-and-replay-a-simulation), the eye also shows what was hidden during the simulation. What the recording
draws stays in its layers.

From the code, after `load_model()`:

```cpp
sim.set_panel_visible(Simulator::PANEL::LAYERS, true);
```

## Controls of the simulation

Play/pause, step and reset (also with Space, Right and Backspace) act as `start_simulation()`/`stop_simulation()`,
`trigger_next_simulation_step()` and `reset_simulation()`: they run in the main thread, in `should_close_window()`.
In a program that steps the simulation itself with `trigger_next_simulation_step()`, the program is the clock: play and
step are disabled in the GUI (playing would make the program's next step throw), and the status bar shows "Stepped by
the program". Reset, selection, the gizmos and Ctrl + drag still work. They are enabled again if the program calls
`start_simulation()`.

The two buttons after reset save the state of the simulation (F5) and go back to it (F9), as `get_state()` and `set_state()`. The
GUI keeps the last state that was saved there, until another model is loaded.

The GUI has no effect in headless mode.

## Everything from the code

What the GUI does is also in the API, so a program can repeat it. A click calls the function; while something is dragged, the
window does the same as the function in each frame.

| In the GUI | In the code |
|---|---|
| Play, pause, step, reset | `start_simulation()`, `stop_simulation()`, `trigger_next_simulation_step()`, `reset_simulation()` |
| Save state, restore state | `get_state()`, `set_state()` |
| File, Edit | `load_model()`, `save_model()`, `save_robot()`, `close_window()`, `undo()`, `redo()` |
| Recent files and favorite folders | `get_recent_files()`, `clear_recent_files()`, `set_favorite_folder()`, `get_favorite_folders()`, `set_file_history()` |
| The folders of the Library panel | `add_library_folder()`, `remove_library_folder()`, `get_library_folders()` |
| The robots of the Library panel | `add_library_robot()`, `remove_library_robot()`, `get_library_robots()` |
| Add, delete, duplicate, rename, move to another body, change an object | `edit_scene()` with the [scene builder](scene_builder.md#changing-objects) |
| Drop a body on another one, Add > Joint, Add > Actuator, and their properties | `edit_scene()` with [`attach_body()`, `add_joint()`, `add_actuator()`, `set_joint_axis()`, `set_actuator_gains()`, ...](scene_builder.md#making-a-robot) |
| Add > Geometry of a body, Add > Connection, and the properties of a geometry | `edit_scene()` with [`add_geometry()`, `set_geometry_shape()`, `set_geometry_pose()`, `remove_geometry()`](scene_builder.md#links-with-several-shapes) and [`add_connection()`](scene_builder.md#closed-chains) |
| Gizmo and Pose fields: free and kinematic bodies | `set_base_pose()`, `set_body_pose()`; before the simulation starts, `set_initial_pose()` |
| Gizmo and Pose fields: fixed bodies, and links in the editor | `set_initial_pose()` |
| Set as home, only in an editor | `edit_scene()` with `set_home_positions()` |
| Pose and values of a site, a camera or a light | `set_site_properties()`, `set_camera_properties()`, `set_light_properties()`, `set_light_intensity()` |
| Ctrl + drag while the simulation runs | `set_external_wrench()`, with the force that you compute, expressed in the body frame |
| Joints panel, position of a joint in Properties | `set_joint_positions()` |
| Physics panel, only in an editor | `set_integrator()`, `set_timestep()` |
| Harness | `set_harness()` |
| Trails and trajectories | `add_trail_trajectory()`, `set_trajectory_style()`, `set_trail_length()`, `set_trail_style()`, `set_trajectory_visible()`, `clear_trails()` |
| Smoke, flames, lasers | `set_smoke_enabled()`, `set_smoke_intensity()`, `set_flame_enabled()`, `set_flame_intensity()`, `set_laser_enabled()`, `set_laser_intensity()` |
| Pens | `set_pen_enabled()`, `clear_pen()` |
| Arrows | `set_arrow_visible()` |
| Texts | `set_text_visible()` |
| Callouts, Screen texts | `set_callout_visible()`, `set_screen_text_visible()` |
| Add > Text, and the properties of a callout or a text | `add_callout()`, `add_screen_text()`, `set_callout_text()`, `set_callout_position()`, `set_callout_style()`, `set_callout_font()`, ... |
| Ruler, Measurements | `add_measurement()`, `set_measurement_scopes()`, `set_measurement_type()`, `set_measurement_color()`, `set_measurement_visible()`, `remove_measurement()` |
| Zones | `set_zone_visible()` |
| Ghosts | `set_ghost_visible()` |
| Point clouds | `set_point_cloud_visible()` |
| Eyes of the Scene panel, H, Shift + H, Alt + H | `set_body_visible()`, `set_isolated_body()`, `show_all_bodies()` |
| View > Local View (/) | `set_local_view()` |
| Visualization > Floor | `set_floor_mode()` |
| Layers panel | `set_layer()`, `set_layer_visible()`, `add_layer()`, `remove_layer()` |
| Camera menu, mouse, navigation gizmo and its buttons | `set_camera_view()`, `fit_view()`, `set_camera_tracking()`, `set_view_camera()`, `set_orthographic_view()` |
| Visualization panel, view modes | `set_headlight_intensity()`, `set_view_option()`, `set_view_frames()`, `set_view_labels()`, `set_view_group()`, `set_view_mode()` |
| Cappy, the assistant | `set_panel_visible()`, `show_assistant_tip()`, `close_assistant_tip()`, `get_assistant_tip()` |
| Plugins panel | `set_plugin_setting()`, `press_plugin_button()` |
| Plugins menu (editor) | `load_plugin()`, `load_mujoco_plugins()`, `remove_plugin()`, `get_recent_plugins()`, `clear_recent_plugins()` |
| Help, in the submenus of Add | `show_help()` |
| View menu, selection | `set_panel_visible()`, `reset_panels()`, `set_view_layout()`, `set_camera_window()`, `select()` |
| Windows of the cameras | `set_camera_window()`, `set_camera_window_resolution()`, `set_camera_renderer()` |
| Plots | `plot_joint()`, `plot_sensor()`, `remove_plot()`, `set_plot_time()`, `set_plots_frozen()`, `save_plots()` |
| Messages | `log_message()`, `get_messages()`, `clear_messages()` |
| Capture | `save_screenshot()`, `start_recording()`, `stop_recording()`, `set_image_renderer()` |
| Capture, of the simulation | `start_state_recording()`, `stop_state_recording()`, `load_state_recording()`, `export_state_recording()` |
| Bar of the replay | `set_replay_time()`, `set_replay_speed()`, `end_replay()` |

The functions find things by their names, so the camera cannot follow a body without a name, nor look from a camera without
one. What only changes how the window is used (the handles of the gizmo, the search box, what the Scene panel lists) has no
function.

## Messages

The **Messages** panel, below the 3D view, lists what the status bar shows only for some seconds, and what is otherwise only in
the terminal:

- the results of the actions of the window, e.g., why a model was not opened;
- the warnings of MuJoCo, e.g., that the simulation is [unstable](https://mujoco.readthedocs.io/en/stable/overview.html#divergence) (MuJoCo still writes them in the terminal and in
  `MUJOCO_LOG.TXT`), except that its classic renderer skips the `.ktx` textures, if Filament can use them;
- the messages of your program:

```cpp
sim.log_message("The target was reached");
sim.log_message("Close to a singularity", Simulator::MESSAGE::WARNING);   // or FAILURE
```

A program that does not need the panel can close it, after `load_model()`:

```cpp
sim.set_panel_visible(Simulator::PANEL::MESSAGES, false);
```

**View > Messages** opens it again. While it is closed, the status bar counts the warnings and errors that you did not see yet:
click there to open the panel. Each message has the clock and the simulated time. **Copy** copies those that are listed, e.g., to report a problem.

`log_message()` can be called from any thread and in each iteration of a controller, since a message that is repeated is
counted (x34) instead of added. For that, do not write numbers that change in it: [plot](#plots) them. `get_messages()` returns the
messages, also in `HEADLESS` mode, e.g., for a test to check that MuJoCo gave no warnings. The last 500 are kept.

With several simulators in a program, a warning of MuJoCo goes to the one that was running. If it cannot be known, e.g., while the
program builds a scene, it goes to all of them.

## Editor

`mujoco_stage_editor` is the same window as a program, to edit models. It is installed with the library:

```shell
mujoco_stage_editor model.xml          # or without a file, to start with a new scene
mujoco_stage_editor experiment.mjrec   # to replay a recording
```

On Linux and macOS, it is also in the menu of applications, as **mujoco_stage editor** (macOS: `mujoco_stage_editor`, in the folder of
applications). A double click on a recording (`.mjrec`) opens it with the editor. For a model, right-click its XML file and choose the
editor in **Open with**: the program that opens your XML files does not change.
See [The editor as an application](installation.md#the-editor-as-an-application). Its window opens maximized; `sim.set_window_maximized(true)` does
the same in your programs.

The simulation is paused, so the model is edited as it starts. Add what you need (see [above](#adding-and-changing-objects)), place it with the
gizmo or in the Properties panel, and save it with **File > Save** (Ctrl+S). The first time, it asks for the name of a new
file, so that the original is not replaced by accident. Play the simulation to try the model, and reset it to go on.

In the editor, the sites, cameras and lights of the model can also be changed, moved to another body and deleted, and the bodies (e.g., an object, a link or a whole
robot) and their joints too, and the floor deleted. The shape, the friction, etc. can be changed only in the objects and the links with
one geometry, and the mass also in those with several. The material can be changed in any body with a name, also in those of a robot,
and in the floor: select the world in the Scene panel, and then the floor in the Properties panel. The **File** menu can also open another model or make a
new scene, and the window asks before it loses changes that are not saved. You can also drop an XML file on the
window, which asks whether to add it to the scene or to open it, or a mesh to add it, or use **File > Open recent**.

The dialog to open and save files has at its left the recent files, some folders and your favorites: the star adds the folder
that it shows, and a right click removes a favorite. Click a part of the path to go there, or next to it to write one. When a
file is opened, what you type searches in the folder.

To save in a folder of the list, click it once to select it, or double-click to go into it: the line below the name says where the
file is saved. **New folder...** makes one in the folder that the dialog shows, and goes to it. The keys:

| Key | What it does |
|---|---|
| Up, Down, Enter | Select a file or a folder, and open it |
| Alt+Up, Alt+Left, Alt+Right | The folder above, back, forward |
| Ctrl+F, Ctrl+L | Search, write the path |
| Ctrl+Shift+N | Make a folder, when saving |
| Esc | Clear the search, or close the dialog |

The **Plugins** menu loads [plugins](plugins.md#plugins-in-a-library), which add something to the editor, e.g., the connection to the driver of a
robot. They run their code in the editor: load only those that you trust. Their settings are in the **Plugins** panel, and are saved with the scene.

`mujoco_stage_editor` keeps the recent files, the recent plugins, the favorites and the folders of the library for the next time, in
`~/.config/mujoco_stage_editor/files.txt` (Linux). Your own programs write nothing, unless they call `sim.set_file_history(file)`.

How bright a light is depends on its color, and the lights add up. **Intensity**, in the Properties panel of a light, makes its
color brighter or darker. **Visualization > Headlight** does it with the light that moves with the camera, and turns it off at 0.
Both are saved with the model (see [Lights](visualization.md#lights)).

The **Physics** panel has the [integrator](simulation.md#integrator) and the [timestep](simulation.md#timestep), which are also saved
with the model. Drag the timestep, or double-click to type it. Both changes can be undone.

The [layers](#layers), the [callouts and texts](#callouts-and-texts), the [measurements](#measuring-distances) and the view (its mode, what it shows and its camera) are
saved too, and a simulation that loads the file shows them: see [what is saved](visualization.md#what-is-saved-with-the-scene). Any program that uses MuJoCo can open the
file: it ignores them. If only the view changed, the window does not ask to save it.

`mujoco_stage_editor` opens with a gray metric grid as the floor, also with the models that have their own one. To see that one, choose
**Floor > MuJoCo** in **Visualization > Rendering**. The editor remembers this choice separately from the XML, for all the models.

- **MuJoCo** keeps the model floor or adds preview tiles when the model has no plane or height field.
- **Grid** (the default of `mujoco_stage_editor`) draws a metric grid at z = 0 against a gray background. It replaces horizontal,
  upward-facing world planes at that height in the view. Walls, raised platforms and terrain remain visible.
- **Off** removes the preview floor and keeps the model floor.

**Preview light** controls the extra light and background for models that need them. Realistic has its own
environment. The grid and preview tiles have no collisions. A robot with a floating base needs a physical floor.
See [Choosing the floor from C++](visualization.md#models-without-a-light-or-a-floor).

Your own programs with the GUI have **File > Save** too, e.g., to place a site by hand while the robot moves, and keep it.
`sim.save_model("scene.xml")` does the same from the code, and `sim.set_editor_enabled(true)` makes the window an editor.

- The meshes and textures are copied next to the saved file, in the folder `assets`, except those that are already in
  its folder. The folder can be moved to another computer.
- What is saved is the model as it starts, not its state: the positions of the joints are not saved, nor are the poses
  that the program gave to bodies and sites.
- It is written again by MuJoCo: the simulation is the same, but the comments, the format and the `<include>` files of
  the original are not kept.

### Cappy, the assistant

![A capybara in the corner of the 3D view, dressed as Newton, says that the simulation became unstable, and what to do](images/assistant.jpg)

Cappy is a capybara in the bottom-left corner of the 3D view of the editor:

- It gives a tip about what you are doing, e.g., that an object does not fall because it is fixed. It gives each one only once,
  and not while you drag something, write or record a video.
- It tells how to move the camera, since each program does it in its own way, unless you already did it.
- If they are not in [your folders](#your-folders), it recommends [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie),
  for more robots, and [mujoco_stage_assets](https://github.com/juanjqo/mujoco_stage_assets), for more objects and environments. It also has a
  link to this documentation.
- It explains some errors of MuJoCo in other words, e.g., a body without mass or an unstable simulation.
- It dresses as Newton when it speaks about physics. When it has nothing to say, it drinks its coffee, and from time to time it dresses as
  Newton, Mozart, Gauss or Beethoven.
- What it says shrinks to a small cloud when there was time to read it: with a **1** if it is a tip, or a **!** if it explains an
  error. A click on the cloud opens it again, and then it is closed on its own.
- A click on Cappy gives another tip, which is also closed on its own. While the mouse is over the text, it stays.
- It falls asleep when the mouse has not been near it for a minute, also if you go on working, but not while it says something. Bring the
  mouse near to wake it up. A tip, an error or a message of your program also does. It gives no tips when the mouse and the keyboard are
  not used in the window for two minutes.

It is not shown while the 3D view is too small for it.

**Hide Cappy** hides it for good, and **View > Cappy, the assistant** shows it again. `mujoco_stage_editor` remembers it, and which tips it
gave, in the same file as the recent files.

Your own programs do not have it, unless they ask for it after `load_model()`:

```cpp
sim.set_panel_visible(Simulator::PANEL::ASSISTANT, true);
sim.show_assistant_tip();   // as a click on it
```

Cappy can also say what happens in your program:

```cpp
if (distance < 0.05)
    sim.show_assistant_message("The robot is very close to the wall", Simulator::MESSAGE::WARNING);   // or INFO, or FAILURE
```

The type chooses the capybara: with a notebook for `INFO`, and with a warning sign for the others. You can also choose it, among `COFFEE`,
`TIPS`, `NOTES`, `WARNING`, `NEWTON`, `GAUSS`, `MOZART`, `BEETHOVEN` and `CELEBRATING`, with its arms up and confetti, for good news:

```cpp
sim.show_assistant_message("The energy is conserved", Simulator::MESSAGE::INFO, Simulator::CAPPY::NEWTON);
sim.show_assistant_message("The robot reached the target", Simulator::MESSAGE::INFO, Simulator::CAPPY::CELEBRATING);
```

![Cappy celebrates, with its arms up and confetti, that the robot reached the target, and sleeps](images/assistant_poses.jpg)

![Cappy dressed as Gauss, as Mozart, and as Beethoven, with his red cravat and a musical note](images/assistant_composers.jpg)

Among the [examples](examples.md), `solar_system`, `sun_earth_moon`, `tennis_racket`, `free_flying_robot` and `gui` use it.

The message is also in the [Messages](#messages) panel, so it is not lost if Cappy is hidden. As `log_message()`, it can be called from any
thread and in each iteration of a controller: Cappy says it once, and again only if it stops for some seconds.

## Plots

The **Plots** panel of the GUI draws signals against the simulation time. Add the values of your program with `plot()`,
e.g., in the control loop. Each name has its own plot, which appears with its first value:

```cpp
sim.plot("error", vec8(x - xd).norm());   // a number
sim.plot("q_dot", q_dot);                 // a vector: a line per element
```

To plot the position, the velocity or the actuator force of a joint, right-click it in the **Joints** panel, and to plot
a sensor, in the **Sensors** panel (or use the **Add** button). They are sampled at every simulation step. The position and
the velocity are drawn with their command, if the actuator has one, and the red lines are the limits.

From the code, `sim.plot_joint("joint1", Simulator::JOINT_SIGNAL::VELOCITY)` and `sim.plot_sensor("touch")` do the
same, and `sim.save_plots("error.csv")` saves what the plots show.

Place the mouse over a plot to read the values. **Freeze** stops the plots, not the simulation, to move and zoom them with
the mouse. **Save CSV** saves the values of the times shown in the folder `captures` of the working directory.

The plots keep the last 60 s. `reset_simulation()` empties them, and `load_model()` removes them. Without the GUI,
`plot()` does nothing, so the same program works in headless mode.

## Screenshots and videos

```cpp
using CAPTURE_AREA = Simulator::CAPTURE_AREA;

sim.save_screenshot("robot.png");                                 // the whole window
sim.save_screenshot("robot.png", CAPTURE_AREA::VIEW_3D);          // without the panels and the gizmos

sim.start_recording("robot.mp4");                                 // 30 frames per second
sim.start_recording("robot.gif", 20, CAPTURE_AREA::VIEW_3D);      // or a GIF, at most 960 pixels wide
// ... the control loop ...
sim.stop_recording();
```

In the GUI, the last two buttons of the menu bar save a screenshot (F12) and start and stop a video (F10). The **Capture** menu can
also record a GIF, and leave out the panels. The files are saved in the folder `captures` of the working directory, with
the name of the model and the time.

Videos need [ffmpeg](https://ffmpeg.org), which compresses them in another process, so the simulation does not wait for
it. A video plays at the speed of the window, also while the simulation is paused. If the computer cannot keep up,
the video has fewer images, but its speed is right. A GIF has only 256 colors, taken from its first image: record an MP4 if
other colors appear later.

The images are read as they are drawn, not from the screen: other windows are not seen, and macOS asks for no permission.
There is no window to record in headless mode: use the [cameras](sensors_and_cameras.md#cameras) there.

### Realistic images

The screenshots, the videos and the cameras can be rendered with [Filament](https://github.com/google/filament), a physically
based renderer included in MuJoCo: metals reflect what is around them, and the shadows are finer. The window does it with the
[view mode](visualization.md#view-modes) `REALISTIC`, the last button of the top-right corner of its 3D view; both are independent.

```cpp
using RENDERER = Simulator::RENDERER;

scene.set_material("gold_ball", 1.0, 0.2);  // SceneBuilder: a metal, polished
scene.set_material("arm_link1", 0.0, 0.3);  // plastic or paint, glossy
scene.set_material("wheel", SceneBuilder::MATERIAL::RUBBER);  // or one of a list
...
if (Simulator::is_renderer_available(RENDERER::FILAMENT))
    sim.set_image_renderer(RENDERER::FILAMENT);
sim.save_screenshot("robot.png");
```

In the GUI: **Capture > Realistic images (Filament)**, or the ball below the image in the [window of a camera](sensors_and_cameras.md#cameras),
only for that camera (`set_camera_renderer()`). It needs Linux with Vulkan, or macOS (Apple silicon), and a library
[built with Filament](installation.md#realistic-images-filament), as it is by default.

- **Glass** (`MATERIAL::CRYSTAL`, or a transparent material with `metallic="0"` and `roughness="0.05"` in an XML file) distorts
  what is behind it, more the thicker it is: a cup less than a ball. Other transparent objects are not seen through it, and its shadow
  is that of an opaque object. The other transparent materials reflect the light, without distortion.
- **Materials** make most of the difference. `set_material()` sets those of an object, a body of a robot, a site or the floor. The
  [generic robots](robots.md) have theirs: glossy white covers and metallic joints. An XML file can also have the attributes
  `metallic` and `roughness` in its [`<material>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#asset-material), normal maps (of the OpenGL kind), and lights with [`intensity`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-light-intensity).
- **Relief and roughness maps:** `set_normal_map()` and `set_roughness_map()` give the detail of bricks, wood or fabric (see
  [Scene builder](scene_builder.md)). A box or a plane with relief is not a mirror.
- **Lights:** those without `intensity` get one, also those that you add to an environment, whose lights have theirs. The headlight is dimmed so that they cast shadows. The light around the
  scene is that of a photo studio, with some soft boxes that the materials reflect (they are not in the background). The elements
  `filament.*` of the `<custom>` of a model replace those values (see [MuJoCo's documentation](https://mujoco.readthedocs.io/en/stable/programming/rendering.html#rendering-options)).
- **What they show:** only the 3D view, without the GUI (to record the GUI too, use the view mode `REALISTIC` and the classic
  images), with the reference frames, trajectories and harnesses, but without the
  labels, the centers of mass, the support polygons and the [preview light and floor](visualization.md#models-without-a-light-or-a-floor).
  The view modes `DYNAMIC` and `COLLISION` are as `NORMAL`.
- **Performance:** they are rendered in another thread, so neither the simulation nor the window wait for them. Without a GPU,
  they are much slower than those of the classic renderer.
- **Editing the scene** takes some tenths of a second more while Filament is used, since the scene is loaded in it again.

## Replay

**Capture > Record the simulation** records its state at each step, instead of a video, in a `.mjrec` file of the folder `captures`. The
status bar shows a red dot meanwhile. **Replay the last recording** shows it again, with a bar below the 3D view:

- the slider goes to any instant. With the simulation paused, Left and Right move one step;
- the button with the speed makes it slower or faster, or plays it backwards. For a speed that is not in its list, write it below, from
  0.01 to 100 (negative: backwards), and press Enter;
- **Continue from here** leaves the recording, and simulates from that instant.

The 3D view, the plots, the sensors and the profiler work as in a simulation, but nothing can be moved. **Save the replay as .csv**
writes its signals in the same folder. `mujoco_stage_editor experiment.mjrec` replays a recording without a program; you can also open
it with **File > Open**, or drop it on the window of the editor.

What is recorded, and the same from the code, is in [Record and replay a simulation](simulation.md#record-and-replay-a-simulation).

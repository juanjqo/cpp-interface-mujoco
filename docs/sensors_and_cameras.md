# Sensors and cameras

## Sensors

MuJoCo computes the [sensors](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor) of a model at every
step. Any sensor can be read by its name, and the common ones, as DQ Robotics types, by their site (like a real
sensor, mounted somewhere), whatever the names of their MuJoCo sensors. Like the other getters, they read the
latest step, also while the simulation runs.

```cpp
VectorXd v = sim.get_sensor_data("hinge_angle");               // any sensor, by name (get_sensor_names())
DQ r      = sim.get_imu_orientation("dog_imu");                // unit quaternion (framequat), in the world
DQ w      = sim.get_imu_angular_velocity("dog_imu");           // pure quaternion (gyro), in the IMU frame
DQ a      = sim.get_imu_linear_acceleration("dog_imu");        // pure quaternion (accelerometer), in the IMU frame
DQ wrench = sim.get_wrench("wrist");                           // f + E_*tau (force and torque sensors)
double f  = sim.get_touch("FL_touch");                         // normal force, in N (touch)
double d  = sim.get_range("height");                           // distance along the z axis of the site, in m, or -1
```

| Sensor | Measures | Conventions |
|---|---|---|
| IMU | orientation ([`framequat`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-framequat)), angular velocity ([`gyro`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-gyro)), linear acceleration ([`accelerometer`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-accelerometer)) | The acceleration includes gravity, as a real accelerometer: at rest it is 9.81 m/s² upwards, in free fall zero. On a `FIXED` or `KINEMATIC` body it measures only gravity |
| Force/torque ([`force`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-force), [`torque`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-torque)) | the wrench that the parent body exerts on the body of the site | In the frame of the site, about its origin: a sensor at a wrist measures the weight of what hangs from it, upwards |
| Touch ([`touch`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-touch)) | the normal force of the contacts inside the volume of the site | Only the contacts of the geometries of the body of the site |
| Rangefinder ([`rangefinder`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#sensor-rangefinder)) | the distance to the first geometry along the z axis of the site | -1 if there is none. It does not see the geometries of its own body |

The scene builder adds them, on any body of the scene (e.g., of a robot, with its prefixed name) or in the world,
also while the simulation runs (`edit_scene()`). Each one is a site, named as the sensor, with its MuJoCo sensors
(named after it, e.g., `wrist_force` and `wrist_torque`):

```cpp
scene.add_imu("trunk_imu", DQ(1), "dog_trunk");                                // pose relative to the body
scene.add_force_torque_sensor("wrist", DQ(1), "arm_link6");                    // on the measured body
scene.add_touch_sensor("FL_touch", 1 + 0.5*E_*(-0.15*k_), {0.04, 0.04, 0.04}, "dog_FL_calf");  // a box
scene.add_rangefinder("height", x_down, "dog_trunk");                          // along its z axis
scene.remove("trunk_imu");                                                     // with its MuJoCo sensors
```

Robots can have sensors in their models: the IMU of a robot is in `imu_site` of its description (e.g., the generic
quadruped has one, prefixed by `add_robot()`: `"dog_imu"`).

## Cameras

Cameras (MuJoCo [`<camera>`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera) elements, or added
with the scene builder) are rendered offscreen by a camera thread, each at its own rate, while the simulation runs or
not, in WINDOW and HEADLESS mode:

```cpp
scene.add_camera("head", SceneBuilder::look_at(0.2*i_ + 0.05*k_, 1.0*i_), "dog_trunk",
                 60, 640, 480);                              // pose, parent body, fovy (degrees), resolution
...
sim.start_camera("head", 30.0, true);                         // 30 images per second, with depth
Simulator::CameraImage image = sim.get_camera_image("head");
// image.width, image.height
// image.rgb:   3*width*height bytes (R, G, B), rows from top to bottom
// image.depth: width*height distances in meters along the optical axis (if started with depth)
// image.time:  simulation time of the state in the image
// image.count: images rendered so far (read the image again when it changes). It is 0 until the first one is
//              ready, which can take more than a second: the image is empty then
sim.stop_camera("head");
```

With the GUI, a floating window shows what a camera sees, as a vision sensor in CoppeliaSim:

```cpp
sim.load_model(scene.build());
sim.set_camera_window("head", true);  // or in the GUI: View > Camera windows, or the Properties of the body
```

It shows the colors or the depth (white: near, black: far; place the mouse over a point to see its distance), and it can
be moved, resized, docked in a panel and closed. It does not need `start_camera()`: the camera is rendered for the
window while it is open, 30 times per second. If the program started the camera, the window shows the images of the
program, and they are rendered only once.

Below the image, the window has its controls: the colors (**RGB**) or the depth, the renderer (the ball: the normal one, or
[Filament](gui.md#realistic-images)) and the resolution, with the proportions of the camera. The eye hides them, so that the image has more
room: they are then seen while the mouse is over the window. While the program uses the images of the camera, it chooses the renderer
and the resolution. The same in a program:

```cpp
sim.set_camera_renderer("head", RENDERER::FILAMENT);      // only the images of this camera
sim.set_camera_window_resolution("head", 1280, 960);      // only in the window: the camera of the model does not change
sim.set_camera_window("head", true, false, false);        // colors (not the depth), and without the controls
```

[Several views](gui.md#several-views) of the cameras can also be shown beside the 3D view, without windows over it.

- **Layout:** the images have the layout of a ROS `sensor_msgs/Image` (encoding `rgb8`, and `32FC1` for the depth), so
  a ROS driver can publish them as they are, stamped with their simulation time, when their count changes.
- **Frame:** a camera looks along the -z axis of its pose, with x to the right of the image and y up ([MuJoCo's
  convention](https://mujoco.readthedocs.io/en/stable/modeling.html#cameras)). `SceneBuilder::look_at(position, target, up)` gives such a pose. The ROS optical frame
  (z forward, x right, y down) is `pose*i_`. The resolution is that of the camera (`add_camera()`, or the [`resolution`](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera-resolution)
  attribute of a `<camera>`), or 640x480 if it has none.
- **Quality:** `CAMERA_QUALITY::FULL` (default) renders as the viewer, with shadows, reflections and the skybox;
  `CAMERA_QUALITY::FAST` renders without them, about 2 times faster on a GPU and 3 times faster with software
  rendering.
- **Point clouds:** `get_camera_point_cloud(name, stride)` gives the points in the world that a camera with depth sees, and their
  colors. They can be [drawn](visualization.md#point-clouds).
- **Realistic images:** `set_image_renderer(RENDERER::FILAMENT)` renders the colors with [Filament](gui.md#realistic-images),
  also in HEADLESS mode, and `set_camera_renderer(name, renderer)` changes only one camera. The depth is the same.
- **Smoke, flames, sparks, confetti, lasers and the ink of the pens:** the colors have [them](visualization.md#smoke-and-sparks), but the depth does not.
  `set_particles_in_cameras(false)` removes them from the images. Filament does not render them.
- **Arrows, texts, zones, ghosts and point clouds:** the colors have the [arrows](visualization.md#arrows), the [texts](visualization.md#texts), the
  [zones](visualization.md#zones), the [ghosts](visualization.md#ghosts) and the [point clouds](visualization.md#point-clouds) of the program too,
  although a real camera would not see them.
  `set_annotations_in_cameras(false)` removes them from the images.
- **Performance:** the camera thread holds the physics lock only to copy the state (a few microseconds), so cameras
  do not delay the simulation. On a GPU an image takes about 1 ms (640x480, with depth), almost whatever its
  resolution; with software rendering, tens of milliseconds. If an image is not ready in time, it is skipped (the
  count tells how many were rendered).
- **OpenGL context:** the camera thread has its own: a hidden window in WINDOW mode, and EGL in HEADLESS mode (on a GPU,
  or with Mesa's software rendering; no display needed). HEADLESS cameras need a library built with EGL.
- Start and stop cameras from the main thread; read their images from any thread. Cameras keep running across
  `edit_scene()`, and a camera removed from the scene is stopped. Loading another model stops all the cameras.

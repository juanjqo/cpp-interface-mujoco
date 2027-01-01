=============
First program
=============

With the library :doc:`installed <installation>`, copy these two files to an empty folder. The first one is ``main.cpp``:

.. code-block:: cpp

   #include <mujoco_stage/Simulator.h>
   #include <mujoco_stage/robots/GenericManipulatorRobot.h>

   int main()
   {
       const auto robot = mujoco_stage::robots::GenericManipulatorRobot::description();

       mujoco_stage::Simulator sim;
       sim.load_model(robot.model);  // or your own file: sim.load_model("robot.xml")
       sim.run(500, [] {});          // your control loop, at 500 Hz
   }

And this is ``CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.22)
   project(my_program CXX)

   find_package(mujoco_stage REQUIRED)
   add_executable(my_program main.cpp)
   target_link_libraries(my_program PRIVATE mujoco_stage::generic_robots)

Then build it, and run it:

.. code-block:: shell

   cmake -B build
   cmake --build build
   ./build/my_program

It opens a window with a robot arm and a GUI to inspect it, and simulates it in real time until you close the window. The arm is in the
library, so you do not need any model. ``run()`` calls your function, which is still empty, at 500 Hz.

Move a robot arm
----------------

The function is now the control loop, which moves the joints around their initial positions:

.. literalinclude:: ../examples/basics/robot_arm.cpp
   :language: cpp
   :start-at: #include

.. figure:: images/first_program.jpg
   :alt: The window of the program: a white and blue robot arm on a blue checkered floor, with the panels of the GUI around it

   The window of the program. All the joints of the arm follow a sinusoidal reference.

The physics runs in its own thread, and the window draws itself: your program is only the control loop.

With your own loop
------------------

``run()`` is the shortest way. You can also write the loop, e.g., to end it with another condition. This one does the same:

.. code-block:: cpp

   sim.start_simulation();
   sim.set_control_period(0.002);      // in seconds: 500 Hz
   while (!sim.should_close_window())  // it also processes the events of the window
   {
       const double offset = 0.2*std::sin(sim.get_simulation_time());
       const VectorXd q = q_home + VectorXd::Constant(q_home.size(), offset);
       sim.set_joint_target_positions(robot.joint_names, q);
       sim.wait_for_next_cycle();      // it waits for what is left of the 2 ms
   }
   sim.stop_simulation();

To advance the simulation one step at a time, see :ref:`step by step <basic-step-by-step>`.

Next, the :doc:`basic examples <basic_examples>`.

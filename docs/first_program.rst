=============
First program
=============

With a few lines of code, you have a robot arm that moves in real time, and a GUI to inspect it:

.. figure:: images/first_program.jpg
   :alt: The window of the program: a white and blue robot arm on a blue checkered floor, with the panels of the GUI around it

   The window of the program below. All the joints of the arm follow a sinusoidal reference, with a control loop at 500 Hz.

Add these lines to the ``CMakeLists.txt`` of your project, with the name of your program instead of
``${YOUR_LIBRARY}``. The code of the program comes after them.

.. include:: ../README.md
   :parser: repository_links
   :start-after: ## Usage
   :end-before: ## Guides

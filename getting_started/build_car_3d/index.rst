.. _doc_build_3d:

Building the RoboRacer 3D
=========================

The RoboRacer 3D is a new version of the :ref:`RoboRacer car <doc_build_car>`. It replaces the NVIDIA Jetson Xavier NX and the 2D lidar with two parts from Stereolabs:

* the **ZED Box Mini**, a compact computer with an NVIDIA Jetson Orin module inside
* the **ZED X Mini**, a stereo depth camera. It connects to the ZED Box Mini through a GMSL cable (Gigabit Multimedia Serial Link, a high-speed serial link for cameras).

The chassis, the VESC (the motor controller), the power board and the platform deck stay. At the end of this guide, you have a car with a ZED camera on the front of the platform deck.

.. figure:: img/car_complete.jpg
   :align: center
   :width: 600

   The completed RoboRacer 3D.

The build has four parts:

#. :ref:`Lower-level chassis <doc_3d_lower_level>`: the same as in the standard build.
#. :ref:`Autonomy elements <doc_3d_autonomy_elements>`: the camera mount, the cooler for the ZED Box Mini and the 12 V power cable.
#. :ref:`Upper-level chassis <doc_3d_upper_level>`: the VESC, the ZED Box Mini and the camera on the platform deck.
#. :ref:`Putting it all together <doc_3d_all_together>`: the platform deck on the chassis, the power board, the cables and the battery.

.. toctree::
   :maxdepth: 1
   :caption: Building the RoboRacer 3D
   :name: sec-build-3d
   :hidden:

   lower_level_chassis
   autonomy_elements
   upper_level_chassis
   all_together

Parts
-----

In addition to the parts of the lower-level chassis, you need these parts:

* ZED Box Mini
* ZED X Mini, with a GMSL cable
* 3D-printed parts: camera mount, fan mount and fan guard
* 80 mm fan, 12 V
* VESC 6
* power board
* DC-DC converter with a 12 V output
* barrel jack cable, or a pigtail cable (a cable with a barrel jack on one end and bare wires on the other end)
* red and black 18 AWG wire
* heat-shrink tubing, large enough to go over the DC-DC converter
* right-angle micro USB cable
* balance lead extension cable for the battery
* 3 M3 standoffs
* (optional) Wi-Fi antennas for the ZED Box Mini

Hardware:

.. list-table::
   :header-rows: 1
   :widths: 40 10 50

   * - Part
     - Quantity
     - Used for
   * - M3 heat-set insert
     - 6
     - camera mount (2), fan mount (4)
   * - M3x8 mm screw
     - 2
     - camera to camera mount
   * - M3x30 mm screw
     - 4
     - fan guard, fan and fan mount
   * - M2x8 mm screw
     - 2
     - cooler to ZED Box Mini
   * - M5x8 mm screw
     - 2
     - VESC to platform deck
   * - M3x10 mm screw
     - 13
     - ZED Box Mini (4), standoffs (3), camera (2), platform deck to chassis (4)
   * - M3 flat washer
     - 13
     - with each M3x10 mm screw
   * - M3 spring washer
     - 4
     - ZED Box Mini
   * - M3 nut
     - 4
     - ZED Box Mini
   * - M3x6 mm screw
     - 3
     - power board to standoffs

Tools:

* hex keys or hex drivers for M2, M3 and M5 screws
* soldering iron, for the solder joints and the heat-set inserts
* multimeter
* heat gun, for the heat-shrink tubing
* wire cutter and wire stripper
* (optional) nut driver for M3 nuts

.. todo::
   Add links to the files of the 3D-printed parts and the platform deck, and the part numbers of the fan, the DC-DC converter and the standoffs.

.. danger::
   **LIPO (LITHIUM POLYMER) BATTERY SAFETY WARNING**

   The car uses a LiPo battery. A LiPo battery keeps a large quantity of energy in a small volume. If you use it incorrectly, it can cause a fire.

   * Charge the battery only while you monitor it. Put it in a fireproof bag on a surface that does not burn.
   * Disconnect the battery from the car when you do not use the car.
   * If the battery makes popping sounds, swells, smells of burning or makes smoke, disconnect it immediately.
   * Do not short-circuit the battery leads.
   * Do not connect the battery with the polarity reversed. This damages the VESC and the power board, and possibly the ZED Box Mini.

.. note::
   If you have build or setup questions, post to the `RoboRacer Slack <https://join.slack.com/t/robo-racer/shared_invite/zt-42lsbf50y-_3YPNLl_d3s~wPylAOMg0g>`_.

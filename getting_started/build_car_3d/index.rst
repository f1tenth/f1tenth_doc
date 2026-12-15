.. _doc_build_3d:

Building the RoboRacer 3D car
=============================

The RoboRacer 3D is a retrofit of the :ref:`RoboRacer car <doc_build_car>`. It replaces the NVIDIA Jetson Xavier NX and the 2D lidar with two parts from Stereolabs:

* the **ZED Box Mini**, a compact computer with an NVIDIA Jetson Orin module inside
* the **ZED X Mini**, a stereo depth camera. It connects to the ZED Box Mini through a GMSL cable (Gigabit Multimedia Serial Link, a high-speed serial link for cameras).

The chassis, the VESC (the motor controller) and the power board stay. The platform deck is new. At the end of this guide, you have a car with a ZED X Mini camera on the front of the platform deck.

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
   :caption: Building the RoboRacer 3D car
   :name: sec-build-3d
   :hidden:

   lower_level_chassis
   autonomy_elements
   upper_level_chassis
   all_together

Parts
-----

In addition to the parts of the lower-level chassis, you need these parts:

* `ZED Box Mini <https://www.stereolabs.com/store/products/zed-box-mini?variant=44776655421596>`__, Orin NX 16GB version with Wi-Fi
* `ZED X Mini <https://www.stereolabs.com/store/products/zed-x-mini-stereo-camera?variant=42720409649308>`__, wide lens (2.2 mm) version with no polarizer, with a GMSL cable
* `80 mm fan, 12 V <https://www.amazon.com/dp/B0C18FDMY2>`__
* `VESC 6 <https://trampaboards.com/vesc-6-mkv-in-cnc-t6-silicone-sealed-aluminium-box-with-genuine-xt90-connectors--vedder-electronic-speed-controller-trampa-special-p-27536.html>`__
* `power board <https://orders.ambimat.com/product/roboracer-power-board-1-qty-rohs-compliant-high-current/>`__, "High Current" version
* `DC-DC converter with a 12 V output <https://www.amazon.com/dp/B0G3FJ9CP8>`__
* `barrel jack cable <https://www.amazon.com/dp/B0BZ3YT59F>`__, 5.5 × 2.5 mm, or a pigtail cable (a cable with a barrel jack on one end and bare wires on the other end)
* `red and black 18 AWG wire <https://www.amazon.com/dp/B07FMRDP87>`__
* `heat-shrink tubing <https://www.amazon.com/dp/B07FPKVMTW>`__, 25 mm (1 in), large enough to go over the DC-DC converter
* `right-angle micro USB cable <https://www.amazon.com/dp/B0FY5S7SHD>`__
* `balance lead extension cable <https://www.amazon.com/dp/B07PX37XX5>`__ for the battery
* platform deck, laser-cut (see :ref:`doc_3d_platform_deck`)
* 3D-printed parts: camera mount, fan mount and fan guard (see :ref:`doc_3d_printed_parts`)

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
   * - M3x25 mm standoff
     - 3
     - power board

Tools:

* hex keys or hex drivers for M2, M3 and M5 screws
* soldering iron, for the solder joints and the heat-set inserts
* multimeter
* heat gun, for the heat-shrink tubing
* wire cutter and wire stripper
* (optional) nut driver for M3 nuts

.. _doc_3d_platform_deck:

Platform deck
-------------

Cut the platform deck from 6 mm (1/4 in) acrylic with a laser cutter: :download:`roboracer_3d_platform_deck_v4.0.dwg <files/roboracer_3d_platform_deck_v4.0.dwg>`.

The file is an AutoCAD 2000 DWG file. Most laser-cutting services accept this format. If your service needs a DXF file, convert the file in a CAD program.

.. _doc_3d_printed_parts:

3D-printed parts
----------------

Print the parts in PLA, with a layer height of 0.2 mm. Print each part in the orientation of its STL file. The STEP files are for changes to the parts in a CAD program.

.. list-table::
   :header-rows: 1
   :widths: 25 35 40

   * - Part
     - Files
     - Image
   * - Camera mount
     - :download:`zed_spacer.stl <files/zed_spacer.stl>`, :download:`zed_spacer.step <files/zed_spacer.step>`
     - .. image:: img/parts/zed_spacer.png
          :width: 200
   * - Fan mount
     - :download:`zed_box_mini_fan_mount.stl <files/zed_box_mini_fan_mount.stl>`, :download:`zed_box_mini_fan_mount.step <files/zed_box_mini_fan_mount.step>`
     - .. image:: img/parts/zed_box_mini_fan_mount.png
          :width: 200
   * - Fan guard
     - :download:`fan_guard.stl <files/fan_guard.stl>`, :download:`fan_guard.step <files/fan_guard.step>`
     - .. image:: img/parts/fan_guard.png
          :width: 200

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

.. _doc_3d_parts:

Parts and tools
===============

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

Print the parts in PLA with a 0.4 mm nozzle and a layer height of 0.2 mm. Use settings for strong parts: 6 walls (perimeters), 5 top layers, 3 bottom layers and 25 % infill. The STEP files are for changes to the parts in a CAD program.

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

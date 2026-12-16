Finding plugin problems
=======================

When pluginlib can't load a plugin, the error usually only says that the class
doesn't exist.
``ros2 plugin list`` shows what was actually installed, which tells you on
which side the problem is.
This page goes through the usual mistakes with a small example.

.. contents::
   :local:

The example packages
--------------------

The examples use two packages, like the
`pluginlib tutorial
<https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Pluginlib.html>`_:

* ``polygon_base`` has the base class ``polygon_base::RegularPolygon`` and a
  small program, ``area_node``, that loads a plugin with
  ``pluginlib::ClassLoader<polygon_base::RegularPolygon>("polygon_base",
  "polygon_base::RegularPolygon")`` and prints its area.
* ``polygon_plugins`` has two plugins, ``polygon_plugins::Square`` and
  ``polygon_plugins::Triangle``, in a library called ``polygon_plugins``.

The parts of ``polygon_plugins`` that matter here are its plugin description
file, ``plugins.xml``:

.. code-block:: xml

   <library path="polygon_plugins">
     <class type="polygon_plugins::Square" base_class_type="polygon_base::RegularPolygon">
       <description>A square.</description>
     </class>
     <class type="polygon_plugins::Triangle" base_class_type="polygon_base::RegularPolygon">
       <description>An equilateral triangle.</description>
     </class>
   </library>

and the line of its ``CMakeLists.txt`` that exports it:

.. code-block:: cmake

   pluginlib_export_plugin_description_file(polygon_base plugins.xml)

When everything is right, both tools agree:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   polygon_plugins:
   	polygon_plugins::Square [polygon_plugins::Square] (base: polygon_base::RegularPolygon)
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon)
   $ ros2 run polygon_base area_node
   polygon_plugins::Square area: 100.00

Each section below changes one thing in ``polygon_plugins``, rebuilds it, and
shows what both commands print.
In the outputs, ``<ws>`` is the workspace directory.

The package is not in the list
------------------------------

If the package doesn't appear in ``ros2 plugin list --packages``, its plugins
were never exported.
For example, without the ``pluginlib_export_plugin_description_file()`` line:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   $ ros2 plugin list --packages | grep polygon
   $ ros2 run polygon_base area_node
   Failed to load polygon_plugins::Square: According to the loaded plugin descriptions the class polygon_plugins::Square with base class type polygon_base::RegularPolygon does not exist. Declared types are

Check that:

* the ``CMakeLists.txt`` calls ``pluginlib_export_plugin_description_file()``
  before ``ament_package()``;
* the package was rebuilt, and the workspace was sourced again in this
  terminal.

A wrong path in that call is caught when the package is built, not later:

.. code-block:: console

   CMake Error at <prefix>/share/pluginlib/cmake/pluginlib_export_plugin_description_file.cmake:84 (message):
     Given plugin description file
     '<ws>/src/polygon_plugins/plugin.xml'
     does not exist

The plugin is listed but can't be found
---------------------------------------

The first argument of ``pluginlib_export_plugin_description_file()`` must be
the package of the base class, because a ``ClassLoader`` only reads the
plugins registered for its own package.
With the package of the plugins instead:

.. code-block:: cmake

   pluginlib_export_plugin_description_file(polygon_plugins plugins.xml)

By default, ``ros2 plugin list`` still shows both plugins, because it reads
every pluginlib entry, but the loader can't see them:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   polygon_plugins:
   	polygon_plugins::Square [polygon_plugins::Square] (base: polygon_base::RegularPolygon)
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon)
   $ ros2 run polygon_base area_node
   Failed to load polygon_plugins::Square: According to the loaded plugin descriptions the class polygon_plugins::Square with base class type polygon_base::RegularPolygon does not exist. Declared types are

``--show-base-package`` shows the problem: the plugins are registered for
``polygon_plugins``, while the loader is created for ``polygon_base``:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins --show-base-package
   polygon_plugins:
   	polygon_plugins::Square [polygon_plugins::Square] (base: polygon_base::RegularPolygon) (base package: polygon_plugins)
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon) (base package: polygon_plugins)

Asking for the plugins of the loader's package gives the same answer from the
other side, because the package is not in the list:

.. code-block:: console

   $ ros2 plugin list --packages --base-package polygon_base

With the right call, the base package is ``polygon_base``:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins --show-base-package
   polygon_plugins:
   	polygon_plugins::Square [polygon_plugins::Square] (base: polygon_base::RegularPolygon) (base package: polygon_base)
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon) (base package: polygon_base)

The base package is the name of the ament index entry the package installed,
before ``__pluginlib__plugin``, so it can also be checked there:

.. code-block:: console

   $ ls $(ros2 pkg prefix polygon_plugins)/share/ament_index/resource_index | grep pluginlib
   polygon_base__pluginlib__plugin

The plugin has the wrong base class
-----------------------------------

The loader only accepts classes whose ``base_class_type`` matches its own base
class exactly.
With a typo in the first class:

.. code-block:: xml

   <class type="polygon_plugins::Square" base_class_type="polygon_base::RegularPolygn">

``ros2 plugin list`` shows the typo, and the loader lists only the classes it
accepted:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   polygon_plugins:
   	polygon_plugins::Square [polygon_plugins::Square] (base: polygon_base::RegularPolygn)
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon)
   $ ros2 run polygon_base area_node
   Failed to load polygon_plugins::Square: According to the loaded plugin descriptions the class polygon_plugins::Square with base class type polygon_base::RegularPolygon does not exist. Declared types are  polygon_plugins::Triangle

The library can't be found
--------------------------

``ros2 plugin list`` doesn't open the library, so a wrong ``path`` in
``<library>`` looks fine there:

.. code-block:: xml

   <library path="polygon_plugin">

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   polygon_plugins:
   	polygon_plugins::Square [polygon_plugins::Square] (base: polygon_base::RegularPolygon)
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon)
   $ ros2 run polygon_base area_node
   Failed to load polygon_plugins::Square: Could not find library corresponding to plugin polygon_plugins::Square. Make sure that the library 'polygon_plugin' actually exists.

If the classes are listed correctly, check the ``path`` attribute against the
name of the library target in ``CMakeLists.txt``, and that the library is
installed.

The description file is broken
------------------------------

If the description file is not valid XML, ``ros2 plugin list`` prints the
parse error with the file and the position:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   polygon_plugins:
   Failed to parse plugin XML file: <ws>/install/polygon_plugins/share/polygon_plugins/plugins.xml
   XML error: mismatched tag: line 8, column 2

If the ament index points to a description file that is not installed, for
example because it was deleted from the install directory, it prints:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   polygon_plugins:
   XML manifest plugins.xml not found.

A ``<class>`` without ``type`` or ``base_class_type`` is skipped, and the
other classes are still listed:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins
   polygon_plugins:
   Skipping class without 'type' or 'base_class_type' in <ws>/install/polygon_plugins/share/polygon_plugins/plugins.xml.
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon)

Summary
-------

=====================================  ==============================  =============================
What ``ros2 plugin list`` shows        Likely cause                    What to check
=====================================  ==============================  =============================
Package missing                        Plugins not exported            ``CMakeLists.txt``, rebuild
Plugin listed, loader can't find it    Wrong base package in export    ``--show-base-package``
Wrong ``base``                         Typo in ``base_class_type``     ``plugins.xml``
Everything right, library error        Wrong ``<library path>``        ``plugins.xml``, install
Parse error or file not found          Broken or missing file          ``plugins.xml``, install
=====================================  ==============================  =============================

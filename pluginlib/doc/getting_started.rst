Getting started
===============

pluginlib lets a C++ program load classes from shared libraries at run time, without linking
against those libraries or even knowing about them when it is built.
The program only knows a base class; other packages provide classes that derive from it, the
*plugins*, and pluginlib finds and loads them by name.

Plugins are how many ROS 2 tools are extended: RViz displays, image transports, controllers and
Nav2 planners are all loaded with pluginlib.

This guide builds a complete example: a base class for regular polygons, a package with two
plugins, a square and a triangle, and a program that loads them.

.. image:: images/packages.png
   :alt: polygon_plugins installs a plugin description file and registers it in the ament index;
         area_node finds it there and loads the library it names.

The pieces are:

* **The base class**, ``polygon_base::RegularPolygon``, in the ``polygon_base`` package.
  Plugins derive from it, and the program uses plugins only through it.
* **The plugins**, ``Square`` and ``Triangle``, compiled into a shared library in the
  ``polygon_plugins`` package, and registered with the ``PLUGINLIB_EXPORT_CLASS`` macro.
* **A plugin description file**, ``plugins.xml``, which says which classes the library contains
  and which base class they derive from.
* **The** ``pluginlib_export_plugin_description_file`` **CMake macro**, which installs the
  description file and registers it in the ament index so pluginlib can find it.
* **A** :cpp:class:`pluginlib::ClassLoader`, which looks up the registered description files and
  creates the plugins by name.

The example uses two packages in a workspace at ``~/ws``.
You need a sourced ROS 2 installation.

The base class package
----------------------

Create the package:

.. code-block:: console

   $ cd ~/ws/src
   $ ros2 pkg create --build-type ament_cmake --license Apache-2.0 --dependencies pluginlib --node-name area_node polygon_base

The base class is an abstract class.
Plugins are created through their default constructor, so the base class has an ``initialize``
method to configure them after they are created (see :doc:`tutorials` to pass constructor
arguments instead).

``polygon_base/include/polygon_base/regular_polygon.hpp``:

.. code-block:: c++

   #ifndef POLYGON_BASE__REGULAR_POLYGON_HPP_
   #define POLYGON_BASE__REGULAR_POLYGON_HPP_

   namespace polygon_base
   {
   class RegularPolygon
   {
   public:
     virtual void initialize(double side_length) = 0;
     virtual double area() = 0;
     virtual ~RegularPolygon() {}

   protected:
     RegularPolygon() {}
   };
   }  // namespace polygon_base

   #endif  // POLYGON_BASE__REGULAR_POLYGON_HPP_

The program creates a :cpp:class:`pluginlib::ClassLoader` for the base class and asks it for
plugins by name.
The two constructor arguments are the name of the package that defines the base class and the
fully qualified name of the base class.

``polygon_base/src/area_node.cpp``:

.. code-block:: c++

   #include <cstdio>
   #include <memory>

   #include <pluginlib/class_loader.hpp>
   #include <polygon_base/regular_polygon.hpp>

   int main()
   {
     pluginlib::ClassLoader<polygon_base::RegularPolygon> poly_loader(
       "polygon_base", "polygon_base::RegularPolygon");

     try {
       std::shared_ptr<polygon_base::RegularPolygon> triangle =
         poly_loader.createSharedInstance("polygon_plugins::Triangle");
       triangle->initialize(10.0);

       std::shared_ptr<polygon_base::RegularPolygon> square =
         poly_loader.createSharedInstance("polygon_plugins::Square");
       square->initialize(10.0);

       printf("Triangle area: %.2f\n", triangle->area());
       printf("Square area: %.2f\n", square->area());
     } catch (const pluginlib::PluginlibException & ex) {
       printf("The plugin failed to load for some reason. Error: %s\n", ex.what());
       return 1;
     }

     return 0;
   }

Create the ``ClassLoader`` before the plugins and destroy it after them; :doc:`tutorials`
explains what the loader does with the library while plugins exist.

The base class is header-only, so the package exports an interface library with the include
directory, which the plugin package links against.

``polygon_base/CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(polygon_base)

   find_package(ament_cmake REQUIRED)
   find_package(pluginlib REQUIRED)

   add_library(polygon_base INTERFACE)
   target_include_directories(polygon_base INTERFACE
     "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
     "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

   add_executable(area_node src/area_node.cpp)
   target_link_libraries(area_node polygon_base pluginlib::pluginlib)

   install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
   install(TARGETS polygon_base EXPORT export_${PROJECT_NAME})
   install(TARGETS area_node DESTINATION lib/${PROJECT_NAME})

   ament_export_targets(export_${PROJECT_NAME})
   ament_export_dependencies(pluginlib)
   ament_package()

The plugin package
------------------

Create a second package, which depends on ``polygon_base`` and ``pluginlib``:

.. code-block:: console

   $ ros2 pkg create --build-type ament_cmake --license Apache-2.0 --dependencies polygon_base pluginlib --library-name polygon_plugins polygon_plugins

The plugins implement the base class.
``PLUGINLIB_EXPORT_CLASS(class, base class)`` registers each one, so pluginlib can create it once
the library is loaded.
Both arguments must be fully qualified names.

``polygon_plugins/src/polygon_plugins.cpp``:

.. code-block:: c++

   #include <cmath>

   #include <pluginlib/class_list_macros.hpp>
   #include <polygon_base/regular_polygon.hpp>

   namespace polygon_plugins
   {
   class Square : public polygon_base::RegularPolygon
   {
   public:
     void initialize(double side_length) override
     {
       side_length_ = side_length;
     }

     double area() override
     {
       return side_length_ * side_length_;
     }

   protected:
     double side_length_;
   };

   class Triangle : public polygon_base::RegularPolygon
   {
   public:
     void initialize(double side_length) override
     {
       side_length_ = side_length;
     }

     double area() override
     {
       return 0.5 * side_length_ * getHeight();
     }

     double getHeight()
     {
       return std::sqrt((side_length_ * side_length_) - ((side_length_ / 2) * (side_length_ / 2)));
     }

   protected:
     double side_length_;
   };
   }  // namespace polygon_plugins

   PLUGINLIB_EXPORT_CLASS(polygon_plugins::Square, polygon_base::RegularPolygon)
   PLUGINLIB_EXPORT_CLASS(polygon_plugins::Triangle, polygon_base::RegularPolygon)

The plugin description file tells pluginlib what the library provides.
``path`` is the name of the library without the ``lib`` prefix and the extension: it becomes
``libpolygon_plugins.so`` on Linux.
Each ``class`` gives the plugin type and its base class.
Without a ``name`` attribute, the type is also the name used to load the plugin.

``polygon_plugins/plugins.xml``:

.. code-block:: xml

   <library path="polygon_plugins">
     <class type="polygon_plugins::Square" base_class_type="polygon_base::RegularPolygon">
       <description>This is a square plugin.</description>
     </class>
     <class type="polygon_plugins::Triangle" base_class_type="polygon_base::RegularPolygon">
       <description>This is a triangle plugin.</description>
     </class>
   </library>

``pluginlib_export_plugin_description_file`` takes the *plugin category* and the path of the
description file, relative to the ``CMakeLists.txt``.
The plugin category is the name of the package that loads the plugins, the first argument of the
``ClassLoader``: here, ``polygon_base``.

``polygon_plugins/CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(polygon_plugins)

   find_package(ament_cmake REQUIRED)
   find_package(pluginlib REQUIRED)
   find_package(polygon_base REQUIRED)

   add_library(polygon_plugins SHARED src/polygon_plugins.cpp)
   target_link_libraries(polygon_plugins polygon_base::polygon_base pluginlib::pluginlib)

   pluginlib_export_plugin_description_file(polygon_base plugins.xml)

   install(TARGETS polygon_plugins
     LIBRARY DESTINATION lib
     ARCHIVE DESTINATION lib
     RUNTIME DESTINATION bin)

   ament_package()

Build and run
-------------

.. code-block:: console

   $ cd ~/ws
   $ colcon build --packages-select polygon_base polygon_plugins
   $ source install/setup.bash
   $ ros2 run polygon_base area_node

.. code-block:: text

   Triangle area: 43.30
   Square area: 100.00

``area_node`` was built without knowing about ``polygon_plugins``.
It found the plugins through the files that the plugin package installed:

.. code-block:: text

   polygon_plugins/lib/libpolygon_plugins.so
   polygon_plugins/share/ament_index/resource_index/polygon_base__pluginlib__plugin/polygon_plugins
   polygon_plugins/share/polygon_plugins/package.xml
   polygon_plugins/share/polygon_plugins/plugins.xml

The file under ``ament_index/resource_index/polygon_base__pluginlib__plugin`` is named after the
package that provides plugins, and contains the path of its description file,
``share/polygon_plugins/plugins.xml``.
Every package that registers plugins for the ``polygon_base`` category adds one of these files,
and the ``ClassLoader`` reads them all.
See :doc:`tutorials` for the details of how plugins are found and loaded.

Listing the plugins
-------------------

``pluginlib`` installs a small ``list_plugins`` program, which prints the plugins declared for a
plugin category and base class:

.. code-block:: console

   $ ros2 run pluginlib list_plugins polygon_base polygon_base::RegularPolygon

.. code-block:: text

   polygon_more_plugins/hexagon
   polygon_more_plugins/octagon
   polygon_more_plugins/pentagon
   polygon_plugins::Square
   polygon_plugins::Triangle

The ``ros2 plugin`` command lists the plugins of every package, or of one package, with their
type and base class:

.. code-block:: console

   $ ros2 plugin list --package polygon_plugins

.. code-block:: text

   polygon_plugins:
   	polygon_plugins::Square [polygon_plugins::Square] (base: polygon_base::RegularPolygon)
   	polygon_plugins::Triangle [polygon_plugins::Triangle] (base: polygon_base::RegularPolygon)

See the `ros2plugin documentation <https://docs.ros.org/en/rolling/p/ros2plugin/>`__ for the
command's options.

Coming from ROS 1
-----------------

The ROS 1 version of pluginlib, and its tutorials on the ROS wiki, register plugins differently.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - ROS 1
     - ROS 2
   * - ``<polygon_base plugin="${prefix}/plugins.xml"/>`` in the ``<export>`` of
       ``package.xml``
     - ``pluginlib_export_plugin_description_file(polygon_base plugins.xml)`` in
       ``CMakeLists.txt``
   * - ``#include <pluginlib/class_list_macros.h>``
     - ``#include <pluginlib/class_list_macros.hpp>``
   * - ``boost::shared_ptr`` from ``createInstance()``
     - ``std::shared_ptr`` from ``createSharedInstance()``
   * - ``rospack plugins --attrib=plugin polygon_base``
     - ``ros2 plugin list`` or ``ros2 run pluginlib list_plugins``
   * - ``<library path="lib/libpolygon_plugins">``
     - ``<library path="polygon_plugins">``

Where to go next
----------------

* :doc:`tutorials`: the plugin description file in detail, the ``ClassLoader`` API, instance
  lifetime, constructor arguments, testing plugins and handling errors.
* :doc:`reference`: the CMake macros, the description file format and the C++ API at a glance.

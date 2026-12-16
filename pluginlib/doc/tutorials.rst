Tutorials
=========

These tutorials build on the ``polygon_base`` and ``polygon_plugins`` packages from
:doc:`getting_started`.
All the programs are in a workspace at ``~/ws``; build and source it after adding each package:

.. code-block:: console

   $ cd ~/ws
   $ colcon build
   $ source install/setup.bash

.. contents:: Contents
   :local:
   :depth: 1

How plugins are found and loaded
--------------------------------

.. image:: images/loading.png
   :alt: The ClassLoader reads the ament index, parses the plugin description files, and loads the
         library of a class when the first instance is created.

When a :cpp:class:`pluginlib::ClassLoader` is constructed with a plugin category (the package
name) and a base class:

#. It finds every ament index resource named ``<category>__pluginlib__plugin``.
   ``pluginlib_export_plugin_description_file`` creates one per package and category.
#. Each resource lists one or more plugin description files, relative to the install prefix of the
   package that registered it.
#. It parses those files and keeps the ``<class>`` elements whose ``base_class_type`` is the base
   class it was given.
   Classes for other base classes are ignored, so one category can hold plugins for several base
   classes.
#. These classes become the *declared classes*, by lookup name.

Nothing is loaded yet.
The first time you create an instance of a class, the loader looks for its library, loads it, and
creates the object with the factory that ``PLUGINLIB_EXPORT_CLASS`` registered.

The library named in ``<library path="NAME">`` is searched in these directories of the install
prefix of the package that exports the plugin, in this order: ``lib``, ``lib64``, ``bin``,
``lib/<package>``, ``lib64/<package>`` and ``bin/<package>``.
In each directory pluginlib tries the platform's file name for ``NAME``
(``libNAME.so`` on Linux, ``libNAME.dylib`` on macOS, ``NAME.dll`` on Windows), with and without
the ``lib`` prefix, and the debug variant.
Write ``path`` without ``lib`` and without the extension: with a ``lib`` prefix pluginlib still
finds the library, but warns that the name isn't portable.

The package of a plugin is the ``<name>`` in the ``package.xml`` closest to the description file,
going up from the directory that contains it.
For installed files this is ``share/<package>/package.xml``.

Plugin description files
------------------------

A plugin description file has one ``<library>`` element per shared library, each with one
``<class>`` element per plugin:

.. code-block:: xml

   <library path="polygon_plugins">
     <class type="polygon_plugins::Square" base_class_type="polygon_base::RegularPolygon">
       <description>This is a square plugin.</description>
     </class>
     <class type="polygon_plugins::Triangle" base_class_type="polygon_base::RegularPolygon">
       <description>This is a triangle plugin.</description>
     </class>
   </library>

``<library>``
   ``path`` (required): the library name, as explained above.
``<class>``
   ``type`` (required): the fully qualified C++ class, as given to ``PLUGINLIB_EXPORT_CLASS``.

   ``base_class_type`` (required): the fully qualified base class, as given to
   ``PLUGINLIB_EXPORT_CLASS`` and to the ``ClassLoader``.

   ``name`` (optional): the lookup name used to create the plugin.
   Without it, the lookup name is ``type``.
   A common convention is ``<package>/<plugin>``, as in ``image_transport/compressed_pub``.
``<description>`` (optional, inside ``<class>``)
   Free text returned by ``getClassDescription()``.

To describe more than one library in the same file, wrap the ``<library>`` elements in a
``<class_libraries>`` element.
Any other root element makes the loader skip the file and log an error.

A package can register as many description files as it wants, with one call to
``pluginlib_export_plugin_description_file`` per file.
The calls can use different categories, if the package provides plugins for several programs.

The ``polygon_more_plugins`` package below builds three libraries, describes them in two files,
and gives its plugins lookup names.

``polygon_more_plugins/plugins/hexagon.xml``:

.. code-block:: xml

   <library path="hexagon_plugin">
     <class name="polygon_more_plugins/hexagon"
            type="polygon_more_plugins::Hexagon"
            base_class_type="polygon_base::RegularPolygon">
       <description>A regular hexagon.</description>
     </class>
   </library>

``polygon_more_plugins/plugins/shapes.xml`` (two libraries in one file; the octagon has no
description):

.. code-block:: xml

   <class_libraries>
     <library path="pentagon_plugin">
       <class name="polygon_more_plugins/pentagon"
              type="polygon_more_plugins::Pentagon"
              base_class_type="polygon_base::RegularPolygon">
         <description>A regular pentagon.</description>
       </class>
     </library>
     <library path="octagon_plugin">
       <class name="polygon_more_plugins/octagon"
              type="polygon_more_plugins::Octagon"
              base_class_type="polygon_base::RegularPolygon"/>
     </library>
   </class_libraries>

``polygon_more_plugins/src/hexagon.cpp`` (the pentagon and octagon are the same, with 5 and 8
sides):

.. code-block:: c++

   #include <cmath>

   #include <pluginlib/class_list_macros.hpp>
   #include <polygon_base/regular_polygon.hpp>

   namespace polygon_more_plugins
   {
   class Hexagon : public polygon_base::RegularPolygon
   {
   public:
     void initialize(double side_length) override
     {
       side_length_ = side_length;
     }

     double area() override
     {
       // Area of a regular polygon with 6 sides
       return 6 * side_length_ * side_length_ / (4.0 * std::tan(M_PI / 6));
     }

   private:
     double side_length_;
   };
   }  // namespace polygon_more_plugins

   PLUGINLIB_EXPORT_CLASS(polygon_more_plugins::Hexagon, polygon_base::RegularPolygon)

``polygon_more_plugins/CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(polygon_more_plugins)

   find_package(ament_cmake REQUIRED)
   find_package(pluginlib REQUIRED)
   find_package(polygon_base REQUIRED)

   foreach(shape pentagon hexagon octagon)
     add_library(${shape}_plugin SHARED src/${shape}.cpp)
     target_link_libraries(${shape}_plugin polygon_base::polygon_base pluginlib::pluginlib)
     install(TARGETS ${shape}_plugin
       LIBRARY DESTINATION lib
       ARCHIVE DESTINATION lib
       RUNTIME DESTINATION bin)
   endforeach()

   pluginlib_export_plugin_description_file(polygon_base plugins/hexagon.xml)
   pluginlib_export_plugin_description_file(polygon_base plugins/shapes.xml)

   ament_package()

``polygon_more_plugins/package.xml`` depends on ``pluginlib`` and ``polygon_base``, like
``polygon_plugins``.
The ament index resource of the package lists both files, one per line:

.. code-block:: console

   $ cat install/polygon_more_plugins/share/ament_index/resource_index/polygon_base__pluginlib__plugin/polygon_more_plugins

.. code-block:: text

   share/polygon_more_plugins/plugins/hexagon.xml
   share/polygon_more_plugins/plugins/shapes.xml

Querying the declared plugins
-----------------------------

The ``ClassLoader`` can tell you everything it read from the description files, before loading any
library.
This program, in a new ``polygon_examples`` package, prints it for every declared class.

``polygon_examples/src/plugin_info.cpp``:

.. code-block:: c++

   #include <iostream>

   #include <pluginlib/class_loader.hpp>
   #include <polygon_base/regular_polygon.hpp>

   int main()
   {
     pluginlib::ClassLoader<polygon_base::RegularPolygon> loader(
       "polygon_base", "polygon_base::RegularPolygon");

     std::cout << "Base class: " << loader.getBaseClassType() << "\n";
     std::cout << "Plugin description files:\n";
     for (const auto & path : loader.getPluginXmlPaths()) {
       std::cout << "  " << path << "\n";
     }

     for (const auto & name : loader.getDeclaredClasses()) {
       std::cout << "\n" << name << "\n";
       std::cout << "  getName:             " << loader.getName(name) << "\n";
       std::cout << "  getClassType:        " << loader.getClassType(name) << "\n";
       std::cout << "  getClassPackage:     " << loader.getClassPackage(name) << "\n";
       std::cout << "  getClassDescription: " << loader.getClassDescription(name) << "\n";
       std::cout << "  getClassLibraryPath: " << loader.getClassLibraryPath(name) << "\n";
       std::cout << "  isClassLoaded:       " << std::boolalpha << loader.isClassLoaded(name) << "\n";
     }

     std::cout << "\nisClassAvailable(\"polygon_plugins::Square\"): " <<
       loader.isClassAvailable("polygon_plugins::Square") << "\n";
     std::cout << "isClassAvailable(\"polygon_plugins::Circle\"): " <<
       loader.isClassAvailable("polygon_plugins::Circle") << "\n";
     return 0;
   }

``polygon_examples/package.xml`` depends on ``pluginlib``, ``polygon_base`` and
``ament_index_cpp``, with ``exec_depend`` on both plugin packages so they are installed with it.
Its ``CMakeLists.txt`` builds all the programs of these tutorials:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(polygon_examples)

   find_package(ament_cmake REQUIRED)
   find_package(pluginlib REQUIRED)
   find_package(polygon_base REQUIRED)

   find_package(ament_index_cpp REQUIRED)

   foreach(program plugin_info instances errors)
     add_executable(${program} src/${program}.cpp)
     target_link_libraries(${program} polygon_base::polygon_base pluginlib::pluginlib)
     install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
   endforeach()
   target_link_libraries(errors ament_index_cpp::ament_index_cpp)

   # A plugin library that forgets PLUGINLIB_EXPORT_CLASS, used by the errors program.
   add_library(not_exported_plugin SHARED src/not_exported.cpp)
   target_link_libraries(not_exported_plugin polygon_base::polygon_base)
   install(TARGETS not_exported_plugin LIBRARY DESTINATION lib)
   install(DIRECTORY errors DESTINATION share/${PROJECT_NAME})

   ament_package()

.. code-block:: console

   $ ros2 run polygon_examples plugin_info

.. code-block:: text

   Base class: polygon_base::RegularPolygon
   Plugin description files:
     ~/ws/install/polygon_more_plugins/share/polygon_more_plugins/plugins/hexagon.xml
     ~/ws/install/polygon_more_plugins/share/polygon_more_plugins/plugins/shapes.xml
     ~/ws/install/polygon_plugins/share/polygon_plugins/plugins.xml

   polygon_more_plugins/hexagon
     getName:             hexagon
     getClassType:        polygon_more_plugins::Hexagon
     getClassPackage:     polygon_more_plugins
     getClassDescription: A regular hexagon.
     getClassLibraryPath: ~/ws/install/polygon_more_plugins/lib/libhexagon_plugin.so
     isClassLoaded:       false

   polygon_more_plugins/octagon
     getName:             octagon
     getClassType:        polygon_more_plugins::Octagon
     getClassPackage:     polygon_more_plugins
     getClassDescription: No 'description' tag for this plugin in plugin description file.
     getClassLibraryPath: ~/ws/install/polygon_more_plugins/lib/liboctagon_plugin.so
     isClassLoaded:       false

   polygon_more_plugins/pentagon
     getName:             pentagon
     getClassType:        polygon_more_plugins::Pentagon
     getClassPackage:     polygon_more_plugins
     getClassDescription: A regular pentagon.
     getClassLibraryPath: ~/ws/install/polygon_more_plugins/lib/libpentagon_plugin.so
     isClassLoaded:       false

   polygon_plugins::Square
     getName:             Square
     getClassType:        polygon_plugins::Square
     getClassPackage:     polygon_plugins
     getClassDescription: This is a square plugin.
     getClassLibraryPath: ~/ws/install/polygon_plugins/lib/libpolygon_plugins.so
     isClassLoaded:       false

   polygon_plugins::Triangle
     getName:             Triangle
     getClassType:        polygon_plugins::Triangle
     getClassPackage:     polygon_plugins
     getClassDescription: This is a triangle plugin.
     getClassLibraryPath: ~/ws/install/polygon_plugins/lib/libpolygon_plugins.so
     isClassLoaded:       false

   isClassAvailable("polygon_plugins::Square"): true
   isClassAvailable("polygon_plugins::Circle"): false

* The declared classes are sorted by lookup name, and include the plugins of both packages.
* ``getName()`` removes everything up to the last ``/`` or ``:``, so it works with both naming
  styles.
* ``getClassLibraryPath()`` searches for the library file, and throws
  :cpp:class:`pluginlib::LibraryLoadException` if it isn't there.
* ``isClassLoaded()`` is ``false``: no library has been loaded yet.
* ``isClassAvailable()`` tells whether a lookup name is declared, so you can check a name, for
  example one from a parameter, before creating it.

If plugin packages are installed while your program runs, ``refreshDeclaredClasses()`` reads the
ament index and the description files again.

Creating instances and their lifetime
-------------------------------------

There are three ways to create a plugin:

* ``createSharedInstance(name)`` returns a ``std::shared_ptr<Base>``.
* ``createUniqueInstance(name)`` returns a ``pluginlib::UniquePtr<Base>``, a ``std::unique_ptr``
  with a deleter that tells the loader when the object is destroyed.
* ``createUnmanagedInstance(name)`` returns a raw ``Base *``, which you must ``delete``.

This program creates a square in each way and prints, after each step, whether the class is
loaded and how many libraries the loader has open.

``polygon_examples/src/instances.cpp``:

.. code-block:: c++

   #include <iostream>
   #include <memory>
   #include <string>

   #include <pluginlib/class_loader.hpp>
   #include <polygon_base/regular_polygon.hpp>

   using polygon_base::RegularPolygon;

   void print_state(pluginlib::ClassLoader<RegularPolygon> & loader, const std::string & when)
   {
     std::cout << when << ": isClassLoaded(Square) = " << std::boolalpha <<
       loader.isClassLoaded("polygon_plugins::Square") << ", libraries loaded = " <<
       loader.getRegisteredLibraries().size() << "\n";
   }

   int main()
   {
     pluginlib::ClassLoader<RegularPolygon> loader("polygon_base", "polygon_base::RegularPolygon");
     print_state(loader, "start");

     {
       // std::shared_ptr: can be copied and shared.
       std::shared_ptr<RegularPolygon> shared = loader.createSharedInstance("polygon_plugins::Square");
       shared->initialize(2.0);
       std::cout << "shared area: " << shared->area() << "\n";
       print_state(loader, "shared instance alive");
     }
     print_state(loader, "shared instance destroyed");

     {
       // pluginlib::UniquePtr: a std::unique_ptr with a deleter that tells the loader.
       pluginlib::UniquePtr<RegularPolygon> unique =
         loader.createUniqueInstance("polygon_plugins::Square");
       unique->initialize(3.0);
       std::cout << "unique area: " << unique->area() << "\n";
     }
     print_state(loader, "unique instance destroyed");

     // Raw pointer: you delete it and release the library yourself.
     RegularPolygon * raw = loader.createUnmanagedInstance("polygon_plugins::Square");
     raw->initialize(4.0);
     std::cout << "unmanaged area: " << raw->area() << "\n";
     delete raw;

     // Each load increments a counter for the library; unloading decrements it.
     int pending = loader.unloadLibraryForClass("polygon_plugins::Square");
     std::cout << "unloadLibraryForClass returned " << pending << "\n";
     print_state(loader, "after unloadLibraryForClass");
     return 0;
   }

.. code-block:: console

   $ ros2 run polygon_examples instances

.. code-block:: text

   start: isClassLoaded(Square) = false, libraries loaded = 0
   shared area: 4
   shared instance alive: isClassLoaded(Square) = true, libraries loaded = 1
   shared instance destroyed: isClassLoaded(Square) = true, libraries loaded = 1
   unique area: 9
   unique instance destroyed: isClassLoaded(Square) = true, libraries loaded = 1
   unmanaged area: 16
   unloadLibraryForClass returned 0
   after unloadLibraryForClass: isClassLoaded(Square) = false, libraries loaded = 0

* The library is loaded by the first instance, and stays loaded when its instances are destroyed.
  Creating more instances doesn't load it again.
* ``unloadLibraryForClass()`` unloads it, and returns how many more calls are needed before it is
  actually unloaded: ``0`` here.
* It is only unloaded if no instance created by the loader is alive.
  Otherwise class_loader prints a warning and keeps the library, and ``unloadLibraryForClass()``
  returns ``1``:

  .. code-block:: text

     Warning: class_loader.ClassLoader: SEVERE WARNING!!! Attempting to unload library while objects created by this loader exist in the heap! You should delete your objects before attempting to unload the library or destroying the ClassLoader. The library will NOT be unloaded.

* The code of a plugin lives in its library, so an object can't be used after its library is
  unloaded.
  Destroy every instance before you unload its library, and create the ``ClassLoader`` before its
  instances and destroy it after them.
  The class_loader in Rolling keeps the library loaded for managed instances that outlive their
  loader, but in older versions, such as the one in Jazzy, destroying such an instance calls into
  the destroyed loader.
* An unmanaged instance can't be tracked, so class_loader keeps its library loaded until the
  process exits, even after ``unloadLibraryForClass()``.
  Prefer ``createSharedInstance()`` or ``createUniqueInstance()``.

``loadLibraryForClass(name)`` loads the library of a class without creating an instance, and
``getRegisteredLibraries()`` lists the libraries the loader has open.

Plugins with constructor arguments
----------------------------------

By default plugins are created with their default constructor.
If every plugin of a base class needs the same arguments, declare them with
``class_loader::InterfaceTraits``, and pass them after the lookup name to ``createSharedInstance()``,
``createUniqueInstance()`` or ``createUnmanagedInstance()``.

This example also shows a package that contains the base class, its plugins and the program that
loads them.
The plugin category is then the package itself.

``greeter/include/greeter/greeter.hpp``:

.. code-block:: c++

   #ifndef GREETER__GREETER_HPP_
   #define GREETER__GREETER_HPP_

   #include <string>

   #include <class_loader/interface_traits.hpp>

   namespace greeter
   {
   class Greeter
   {
   public:
     virtual std::string greet() = 0;
     virtual ~Greeter() = default;
   };
   }  // namespace greeter

   // Every Greeter plugin is constructed with one std::string argument.
   template<>
   struct class_loader::InterfaceTraits<greeter::Greeter>
   {
     using constructor_parameters = class_loader::ConstructorParameters<std::string>;
   };

   #endif  // GREETER__GREETER_HPP_

``greeter/src/english.cpp`` (``spanish.cpp`` is the same with ``Spanish`` and ``"Hola, "``):

.. code-block:: c++

   #include <string>

   #include <greeter/greeter.hpp>
   #include <pluginlib/class_list_macros.hpp>

   namespace greeter
   {
   class English : public Greeter
   {
   public:
     explicit English(std::string name)
     : name_(std::move(name)) {}

     std::string greet() override
     {
       return "Hello, " + name_ + "!";
     }

   private:
     std::string name_;
   };
   }  // namespace greeter

   PLUGINLIB_EXPORT_CLASS(greeter::English, greeter::Greeter)

``greeter/plugins.xml``:

.. code-block:: xml

   <library path="greeter_plugins">
     <class name="greeter/english" type="greeter::English" base_class_type="greeter::Greeter">
       <description>Greets in English.</description>
     </class>
     <class name="greeter/spanish" type="greeter::Spanish" base_class_type="greeter::Greeter">
       <description>Greets in Spanish.</description>
     </class>
   </library>

``greeter/src/greet.cpp``:

.. code-block:: c++

   #include <iostream>
   #include <string>

   #include <greeter/greeter.hpp>
   #include <pluginlib/class_loader.hpp>

   int main(int argc, char ** argv)
   {
     std::string name = argc > 1 ? argv[1] : "world";
     pluginlib::ClassLoader<greeter::Greeter> loader("greeter", "greeter::Greeter");
     for (const auto & lookup_name : loader.getDeclaredClasses()) {
       // The extra arguments are passed to the plugin's constructor.
       auto greeter = loader.createSharedInstance(lookup_name, name);
       std::cout << lookup_name << ": " << greeter->greet() << "\n";
     }
     return 0;
   }

``greeter/CMakeLists.txt``:

.. code-block:: cmake

   cmake_minimum_required(VERSION 3.20)
   project(greeter)

   find_package(ament_cmake REQUIRED)
   find_package(pluginlib REQUIRED)

   add_library(greeter INTERFACE)
   target_include_directories(greeter INTERFACE
     "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
     "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
   target_link_libraries(greeter INTERFACE pluginlib::pluginlib)

   add_library(greeter_plugins SHARED src/english.cpp src/spanish.cpp)
   target_link_libraries(greeter_plugins greeter)
   install(TARGETS greeter_plugins
     LIBRARY DESTINATION lib
     ARCHIVE DESTINATION lib
     RUNTIME DESTINATION bin)

   # The plugin category is this package's name, the first argument of the ClassLoader.
   pluginlib_export_plugin_description_file(greeter plugins.xml)

   add_executable(greet src/greet.cpp)
   target_link_libraries(greet greeter)

   install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
   install(TARGETS greeter EXPORT export_${PROJECT_NAME})
   install(TARGETS greet DESTINATION lib/${PROJECT_NAME})

   if(BUILD_TESTING)
     find_package(ament_cmake_gtest REQUIRED)

     # The plugins aren't installed yet when the tests run, so create a mock install
     # in the build directory and add it to AMENT_PREFIX_PATH for the test.
     pluginlib_enable_plugin_testing(
       CMAKE_TARGET_VAR mock_install_target
       AMENT_PREFIX_PATH_VAR mock_install_path
       PLUGIN_CATEGORY greeter
       PLUGIN_DESCRIPTIONS plugins.xml
       PLUGIN_LIBRARIES greeter_plugins
     )

     ament_add_gtest(test_greeter test/test_greeter.cpp
       APPEND_ENV AMENT_PREFIX_PATH=${mock_install_path})
     target_link_libraries(test_greeter greeter)
     add_dependencies(test_greeter "${mock_install_target}")
   endif()

   ament_export_targets(export_${PROJECT_NAME})
   ament_export_dependencies(pluginlib)
   ament_package()

``greeter/package.xml`` depends on ``pluginlib``, with a ``test_depend`` on ``ament_cmake_gtest``.

.. code-block:: console

   $ ros2 run greeter greet Ada

.. code-block:: text

   greeter/english: Hello, Ada!
   greeter/spanish: Hola, Ada!

The arguments must match the declared ``constructor_parameters``; anything else is a compile error.
``pluginlib::ClassLoader<void>``, as used by ``list_plugins``, can list plugins but can't create
them.

Testing plugins before they are installed
-----------------------------------------

The ``ClassLoader`` finds plugins through the ament index of the install space.
A test that runs from the build directory, before the package is installed, finds nothing:

.. code-block:: text

   C++ exception with description "package 'greeter' not found, searching: [/opt/ros/rolling]" thrown in the test body.

``pluginlib_enable_plugin_testing`` creates a mock install in the build directory with the
package's ``package.xml``, the description files, the plugin libraries and the ament index
resources.
It sets two variables: the path to add to ``AMENT_PREFIX_PATH`` for the test, and a target that
creates the mock install, which the test must depend on.
The ``if(BUILD_TESTING)`` block of ``greeter/CMakeLists.txt`` above uses it for this test.

``greeter/test/test_greeter.cpp``:

.. code-block:: c++

   #include <gtest/gtest.h>

   #include <greeter/greeter.hpp>
   #include <pluginlib/class_loader.hpp>

   TEST(Greeter, LoadsBothPlugins)
   {
     pluginlib::ClassLoader<greeter::Greeter> loader("greeter", "greeter::Greeter");
     EXPECT_EQ(loader.createSharedInstance("greeter/english", "Ada")->greet(), "Hello, Ada!");
     EXPECT_EQ(loader.createSharedInstance("greeter/spanish", "Ada")->greet(), "Hola, Ada!");
   }

.. code-block:: console

   $ colcon test --packages-select greeter
   $ colcon test-result --test-result-base build/greeter

.. code-block:: text

   Summary: 2 tests, 0 errors, 0 failures, 0 skipped

``PLUGIN_DESCRIPTIONS`` and ``PLUGIN_LIBRARIES`` take several values when a package has more
than one description file or plugin library.
For example, with the English and Spanish plugins in their own libraries and description files:

.. code-block:: cmake

   pluginlib_enable_plugin_testing(
     CMAKE_TARGET_VAR mock_install_target
     AMENT_PREFIX_PATH_VAR mock_install_path
     PLUGIN_CATEGORY greeter
     PLUGIN_DESCRIPTIONS english.xml spanish.xml
     PLUGIN_LIBRARIES greeter_english greeter_spanish
   )

See :doc:`reference` for all the arguments.

Handling errors
---------------

Every pluginlib exception derives from :cpp:class:`pluginlib::PluginlibException`, which derives
from ``std::runtime_error``.
This program triggers the common errors.
All but the first two use the fourth argument of the ``ClassLoader``, a list of description files to
read instead of the ament index; the files are installed by ``polygon_examples``:

``polygon_examples/errors/missing_library.xml``:

.. code-block:: xml

   <library path="does_not_exist">
     <class name="errors/missing_library" type="polygon_examples::Missing"
            base_class_type="polygon_base::RegularPolygon"/>
   </library>

``polygon_examples/errors/not_exported.xml`` (the library is built from a class without
``PLUGINLIB_EXPORT_CLASS``):

.. code-block:: xml

   <library path="not_exported_plugin">
     <class name="errors/not_exported" type="polygon_examples::NotExported"
            base_class_type="polygon_base::RegularPolygon"/>
   </library>

``polygon_examples/errors/wrong_base.xml``:

.. code-block:: xml

   <library path="polygon_plugins">
     <class name="errors/wrong_base" type="polygon_plugins::Square"
            base_class_type="polygon_base::Polygon"/>
   </library>

``polygon_examples/errors/malformed.xml`` (the ``<class>`` tag isn't closed):

.. code-block:: text

   <library path="polygon_plugins">
     <class name="errors/malformed"
   </library>

``polygon_examples/errors/missing_type.xml``:

.. code-block:: xml

   <library path="polygon_plugins">
     <class name="errors/missing_type" base_class_type="polygon_base::RegularPolygon"/>
   </library>

``polygon_examples/src/errors.cpp``:

.. code-block:: c++

   #include <iostream>
   #include <string>
   #include <vector>

   #include <ament_index_cpp/get_package_share_path.hpp>
   #include <pluginlib/class_loader.hpp>
   #include <polygon_base/regular_polygon.hpp>

   using Loader = pluginlib::ClassLoader<polygon_base::RegularPolygon>;

   std::vector<std::string> errors_file(const std::string & name)
   {
     return {(ament_index_cpp::get_package_share_path("polygon_examples") / "errors" / name).string()};
   }

   template<typename F>
   void attempt(const std::string & title, F && f)
   {
     std::cout << "== " << title << "\n";
     try {
       f();
       std::cout << "no exception\n";
     } catch (const pluginlib::ClassLoaderException & e) {
       std::cout << "ClassLoaderException: " << e.what() << "\n";
     } catch (const pluginlib::LibraryLoadException & e) {
       std::cout << "LibraryLoadException: " << e.what() << "\n";
     } catch (const pluginlib::CreateClassException & e) {
       std::cout << "CreateClassException: " << e.what() << "\n";
     } catch (const pluginlib::PluginlibException & e) {
       std::cout << "PluginlibException: " << e.what() << "\n";
     }
   }

   int main()
   {
     attempt("unknown package", [] {
         Loader loader("no_such_package", "polygon_base::RegularPolygon");
       });
     attempt("unknown lookup name", [] {
         Loader loader("polygon_base", "polygon_base::RegularPolygon");
         loader.createSharedInstance("polygon_plugins::Circle");
       });
     attempt("library not found", [] {
         Loader loader("polygon_base", "polygon_base::RegularPolygon", "plugin",
         errors_file("missing_library.xml"));
         loader.createSharedInstance("errors/missing_library");
       });
     attempt("class not exported", [] {
         Loader loader("polygon_base", "polygon_base::RegularPolygon", "plugin",
         errors_file("not_exported.xml"));
         loader.createSharedInstance("errors/not_exported");
       });
     attempt("different base class", [] {
         Loader loader("polygon_base", "polygon_base::RegularPolygon", "plugin",
         errors_file("wrong_base.xml"));
         std::cout << "declared classes: " << loader.getDeclaredClasses().size() << "\n";
       });
     attempt("malformed XML", [] {
         Loader loader("polygon_base", "polygon_base::RegularPolygon", "plugin",
         errors_file("malformed.xml"));
         std::cout << "declared classes: " << loader.getDeclaredClasses().size() << "\n";
       });
     attempt("missing type attribute", [] {
         Loader loader("polygon_base", "polygon_base::RegularPolygon", "plugin",
         errors_file("missing_type.xml"));
       });
     return 0;
   }

.. code-block:: console

   $ ros2 run polygon_examples errors

.. code-block:: text

   == unknown package
   ClassLoaderException: package 'no_such_package' not found, searching: [~/ws/install/polygon_examples, ..., /opt/ros/rolling]
   == unknown lookup name
   LibraryLoadException: According to the loaded plugin descriptions the class polygon_plugins::Circle with base class type polygon_base::RegularPolygon does not exist. Declared types are  polygon_more_plugins/hexagon polygon_more_plugins/octagon polygon_more_plugins/pentagon polygon_plugins::Square polygon_plugins::Triangle
   == library not found
   LibraryLoadException: Could not find library corresponding to plugin errors/missing_library. Make sure that the library 'does_not_exist' actually exists.
   == class not exported
   CreateClassException: MultiLibraryClassLoader: Could not create object of class type polygon_examples::NotExported as no factory exists for it. Make sure that the library exists and was explicitly loaded through MultiLibraryClassLoader::loadLibrary()
   == different base class
   declared classes: 0
   no exception
   == malformed XML
   [ERROR] [<time>] [pluginlib.ClassLoader]: Skipped loading plugin with error: XML Document '~/ws/install/polygon_examples/share/polygon_examples/errors/malformed.xml' has no Root Element. This likely means the XML is malformed or missing..
   declared classes: 0
   no exception
   == missing type attribute
   ClassLoaderException: Class could not be loaded. Attribute 'type' in class tag is missing.

What happens in each case:

The package doesn't exist
   The ``ClassLoader`` constructor throws :cpp:class:`pluginlib::ClassLoaderException`.
The lookup name isn't declared
   ``create*Instance()`` throws :cpp:class:`pluginlib::LibraryLoadException`, which lists the
   declared names.
The library file isn't found
   ``create*Instance()`` throws :cpp:class:`pluginlib::LibraryLoadException`.
The class isn't exported
   ``create*Instance()`` throws :cpp:class:`pluginlib::CreateClassException`.
   Check ``PLUGINLIB_EXPORT_CLASS``, and that ``type`` matches its first argument.
The ``base_class_type`` is another class
   The class is ignored by this loader.
The XML is malformed, or has another root element
   The file is skipped and an error is logged.
``type`` or ``base_class_type`` is missing
   The ``ClassLoader`` constructor throws :cpp:class:`pluginlib::ClassLoaderException`.

A description file with a missing ``type`` or ``base_class_type`` makes the constructor throw even
when it is one of many installed files, so check that ``ClassLoader`` construction is inside your
``try`` block.

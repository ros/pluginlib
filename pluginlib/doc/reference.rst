Reference
=========

.. contents:: Contents
   :local:
   :depth: 1

CMake
-----

``find_package(pluginlib REQUIRED)`` provides the ``pluginlib::pluginlib`` target and these
macros.

pluginlib_export_plugin_description_file
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: cmake

   pluginlib_export_plugin_description_file(<plugin_category> <relative_filename>)

Installs a plugin description file to ``share/<package>/<relative_filename>`` and registers it in
the ament index resource ``<plugin_category>__pluginlib__plugin``, so that a
``ClassLoader`` created with ``<plugin_category>`` as its package finds it.

``plugin_category``
   The name of the package that loads the plugins, the first argument of its ``ClassLoader``.
``relative_filename``
   The description file, relative to the current ``CMakeLists.txt``.
   Its directories are kept when it is installed.
   CMake fails if the file doesn't exist.

Call it once per file, as many times as needed, before ``ament_package()``, which writes the
ament index resources.
It uses ``PROJECT_NAME`` as the package name.

pluginlib_enable_plugin_testing
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

.. code-block:: cmake

   pluginlib_enable_plugin_testing(
     CMAKE_TARGET_VAR <variable>
     AMENT_PREFIX_PATH_VAR <variable>
     PLUGIN_CATEGORY <category>
     PLUGIN_DESCRIPTIONS <file> [<file> ...]
     PLUGIN_LIBRARIES <target> [<target> ...]
     [PACKAGE_NAME <name>]
     [PACKAGE_XML <file>])

Creates a mock install of the package in the build directory, so tests can load its plugins
before it is installed.
See :doc:`tutorials` for an example.

``CMAKE_TARGET_VAR``
   Variable set to the target that creates the mock install.
   Make the test depend on it with ``add_dependencies()``.
``AMENT_PREFIX_PATH_VAR``
   Variable set to the mock install prefix.
   Add it to the test with ``APPEND_ENV AMENT_PREFIX_PATH=${var}``, without quotes.
``PLUGIN_CATEGORY``
   The plugin category, as in ``pluginlib_export_plugin_description_file``.
``PLUGIN_DESCRIPTIONS``
   One or more plugin description files.
``PLUGIN_LIBRARIES``
   One or more plugin library targets.
   They are copied to the mock install after each build.
``PACKAGE_NAME``
   Name of the mock package.
   Default: ``PROJECT_NAME``.
``PACKAGE_XML``
   The ``package.xml`` to install.
   Default: the project's ``package.xml``.

It can only be called once per ``PACKAGE_NAME`` and ``PLUGIN_CATEGORY``.

C++
---

Exporting plugins
^^^^^^^^^^^^^^^^^

.. code-block:: c++

   #include <pluginlib/class_list_macros.hpp>

   PLUGINLIB_EXPORT_CLASS(class_type, base_class_type)

Registers ``class_type`` as a plugin for ``base_class_type``, both fully qualified.
Use it once per class, in a source file of the plugin library.

Loading plugins
^^^^^^^^^^^^^^^

.. code-block:: c++

   #include <pluginlib/class_loader.hpp>

   pluginlib::ClassLoader<Base> loader(package, base_class);

:cpp:class:`pluginlib::ClassLoader` takes the plugin category (``package``), the fully
qualified name of ``Base`` (``base_class``), and two optional arguments: the attribute name, which
must stay ``"plugin"`` (the default) for files registered with
``pluginlib_export_plugin_description_file``, and a list of description files to read instead of
the ament index.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Method
     - Returns
   * - ``createSharedInstance(name, args...)``
     - A new instance as ``std::shared_ptr<Base>``.
   * - ``createUniqueInstance(name, args...)``
     - A new instance as ``pluginlib::UniquePtr<Base>``.
   * - ``createUnmanagedInstance(name, args...)``
     - A new instance as ``Base *``; you delete it.
   * - ``getDeclaredClasses()``
     - The lookup names of all declared classes.
   * - ``isClassAvailable(name)``
     - Whether ``name`` is declared.
   * - ``isClassLoaded(name)``
     - Whether the library of ``name`` is loaded.
   * - ``getName(name)``
     - ``name`` without its package or namespace prefix.
   * - ``getClassType(name)``
     - The C++ type of the plugin.
   * - ``getClassDescription(name)``
     - The ``<description>`` text.
   * - ``getClassPackage(name)``
     - The package that exports the plugin.
   * - ``getClassLibraryPath(name)``
     - The full path of its library file.
   * - ``getPluginManifestPath(name)``
     - The description file that declares it.
   * - ``getBaseClassType()``
     - The ``base_class`` given to the constructor.
   * - ``getPluginXmlPaths()``
     - All the description files read.
   * - ``getRegisteredLibraries()``
     - The libraries the loader has open.
   * - ``loadLibraryForClass(name)``
     - Loads the library of ``name``.
   * - ``unloadLibraryForClass(name)``
     - Unloads it; returns the pending unload count.
   * - ``refreshDeclaredClasses()``
     - Reads the description files again.

The ``args...`` are passed to the plugin's constructor; see
:doc:`tutorials` for how to declare them with ``class_loader::InterfaceTraits``.
For a name that isn't declared, the ``getClass...()`` methods and ``getPluginManifestPath()``
return an empty string, except ``getClassLibraryPath()``, which throws; ``create...Instance()`` and
``loadLibraryForClass()`` throw too.

Exceptions
^^^^^^^^^^

All are in ``<pluginlib/exceptions.hpp>`` and derive from
:cpp:class:`pluginlib::PluginlibException`, a ``std::runtime_error``.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Exception
     - Thrown when
   * - :cpp:class:`pluginlib::ClassLoaderException`
     - The package isn't found, or a ``<class>`` lacks ``type`` or ``base_class_type``.
   * - :cpp:class:`pluginlib::LibraryLoadException`
     - The class isn't declared, or its library can't be found or loaded.
   * - :cpp:class:`pluginlib::CreateClassException`
     - The library has no factory for the class.
   * - :cpp:class:`pluginlib::LibraryUnloadException`
     - ``unloadLibraryForClass()`` gets a class that isn't declared or was never loaded.
   * - :cpp:class:`pluginlib::InvalidXMLException`
     - A description file is malformed (caught and logged).

Plugin description file
-----------------------

.. code-block:: xml

   <!-- Optional root, to describe several libraries in one file -->
   <class_libraries>
     <!-- Library name, without the lib prefix and the extension -->
     <library path="LIBRARY">
       <!-- name is optional and defaults to type -->
       <class name="LOOKUP_NAME" type="NAMESPACE::Class" base_class_type="NAMESPACE::Base">
         <!-- Optional -->
         <description>TEXT</description>
       </class>
     </library>
   </class_libraries>

See :doc:`tutorials` for how each element is used and how the library is found.

Command line
------------

``ros2 run pluginlib list_plugins <package> <base_class>`` prints the lookup names declared for a
plugin category and base class, one per line.
It exits with ``1`` if it doesn't get two arguments, or prints the error and exits with ``1`` if
the ``ClassLoader`` can't be created:

.. code-block:: console

   $ ros2 run pluginlib list_plugins

.. code-block:: text

   Requires two arguments!
   Usage: /opt/ros/rolling/lib/pluginlib/list_plugins [package] [base_class]
   [ros2run]: Process exited with failure 1

The ``ros2 plugin`` command, in the
`ros2plugin <https://docs.ros.org/en/rolling/p/ros2plugin/>`__ package, lists plugins of all
packages.

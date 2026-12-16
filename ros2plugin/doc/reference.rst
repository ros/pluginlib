Reference
=========

.. contents::
   :local:

ros2 plugin
-----------

.. code-block:: text

   usage: ros2 plugin [-h]
                      Call `ros2 plugin <command> -h` for more detailed usage. ...

Without a verb, ``ros2 plugin`` prints its help and exits with code 0.
The only verb is ``list``.

ros2 plugin list
----------------

.. code-block:: text

   usage: ros2 plugin list [-h] [--packages] [--package PACKAGE]
                           [--base-package BASE_PACKAGE] [--show-base-package]

Prints the plugins declared by every installed package that exports plugins
with pluginlib, sorted by package name.

``--packages``
   Print only the names of the packages that export plugins, one per line.
   If given, ``--package`` is ignored.

``--package PACKAGE``
   Print only the plugins of ``PACKAGE``.
   Nothing is printed if the package doesn't exist or exports no plugins.

``--base-package BASE_PACKAGE``
   Only consider the plugins registered for ``BASE_PACKAGE``, the package a
   ``pluginlib::ClassLoader`` must be created with to find them.
   Works with ``--packages`` and ``--package``.
   Packages with no plugin registered for it are not printed.

``--show-base-package``
   Add ``(base package: <base package>)`` to every plugin line.

Output
~~~~~~

For each package, a line with the package name and a colon, then one line per
plugin, indented with a tab:

.. code-block:: text

   <package>:
   	<lookup name> [<class type>] (base: <base class type>)

``<lookup name>``
   The ``name`` attribute of the ``<class>`` element, or its ``type`` if it has
   no ``name``.
   This is the name to pass to ``pluginlib::ClassLoader``.

``<class type>``
   The ``type`` attribute: the C++ type of the plugin.

``<base class type>``
   The ``base_class_type`` attribute: the C++ base class it implements.

With ``--show-base-package``, each line ends with the base package the plugin
is registered for:

.. code-block:: text

   	<lookup name> [<class type>] (base: <base class type>) (base package: <base package>)

``<base package>``
   The first argument of ``pluginlib_export_plugin_description_file()``.
   It must be the package a ``pluginlib::ClassLoader`` is created with, usually
   the package of the base class.

Messages
~~~~~~~~

These messages are printed instead of the plugins of a package, or between
them.
They go to standard output, and the exit code is still 0.

``XML manifest <file> not found.``
   The ament index points to a description file that doesn't exist.

``Failed to parse plugin XML file: <path>`` followed by ``XML error: <error>``
   The description file is not valid XML.

``Skipping class without 'type' or 'base_class_type' in <path>.``
   A ``<class>`` element lacks one of the two required attributes.
   The other classes of the file are still printed.

``Package <package> not found.``
   The package is in the ament index but its prefix can't be found.

Where the data comes from
-------------------------

``ros2 plugin list`` reads the
`ament index <https://github.com/ament/ament_cmake/blob/rolling/ament_cmake_core/doc/resource_index.md>`_
of every prefix in ``AMENT_PREFIX_PATH``:

* Every resource type whose name contains ``__pluginlib__plugin`` is a set of
  plugin registrations.
  The part before it is the package of the base class:
  ``image_transport__pluginlib__plugin`` holds the plugins that
  ``pluginlib::ClassLoader`` finds for ``image_transport``.
* Each resource in it is named after the package that exports the plugins.
  Its content is one path per line, relative to the package prefix, of a
  plugin description file, for example
  ``share/compressed_image_transport/compressed_plugins.xml``.
* Every ``<class>`` element in those files is printed, wherever it is in the
  file.

These entries are written by ``pluginlib_export_plugin_description_file()``,
from the ``pluginlib`` CMake package.
No library is loaded.

Python API
----------

The functions in :mod:`ros2plugin.api` return the same data for use in
scripts:

.. code-block:: python

   from ros2plugin.api import get_registered_plugin_resources

   for package, files in get_registered_plugin_resources():
       print(package, files)

.. code-block:: text

   urdf ['share/urdf/urdf_parser_description.xml']
   polygon_plugins ['share/polygon_plugins/plugins.xml']
   ...

``get_registered_plugin_resource_list()``
   The resource types that hold plugin registrations, such as
   ``image_transport__pluginlib__plugin``.

``get_package_names_with_plugin_resource_types()``
   The packages that export plugins, each listed once.

``get_package_plugin_resource(package_name=...)``
   The description file paths of one package, relative to its prefix.

``get_registered_plugin_resources()``
   A list of ``(package name, description file paths)`` tuples for every
   package that exports plugins.

``get_package_plugin_resources_by_base_package(package_name=...)``
   Like ``get_package_plugin_resource()``, but returns
   ``(base package, description file path)`` tuples.

``get_base_package(resource_type)``
   The base package of a resource type:
   ``image_transport__pluginlib__plugin`` gives ``image_transport``.

To find which packages export plugins for one base package from Python, ask
the ament index directly (on the command line, use
``ros2 plugin list --packages --base-package <base package>``):

.. code-block:: python

   from ament_index_python import get_resources

   print(sorted(get_resources('image_transport__pluginlib__plugin')))

.. code-block:: text

   ['compressed_depth_image_transport', 'compressed_image_transport', 'image_transport', 'resize_image_transport', 'theora_image_transport', 'zstd_image_transport']

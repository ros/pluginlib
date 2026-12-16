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

Prints the plugins declared by every installed package that exports plugins
with pluginlib, sorted by package name.

``--packages``
   Print only the names of the packages that export plugins, one per line.
   If given, ``--package`` is ignored.

``--package PACKAGE``
   Print only the plugins of ``PACKAGE``.
   If the package doesn't exist, prints ``Package <package> not found.`` on
   standard error and exits with code 1.
   If it exists but exports no plugins, prints
   ``Package <package> does not export any plugins.`` on standard error and
   exits with code 0.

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

Messages
~~~~~~~~

These messages are printed instead of the plugins of a package, or between
them.
They go to standard error, so standard output only has the package names and
plugins.
The other packages are still listed, and at the end the command exits with
code 1.

``XML manifest <path> not found.``
   The ament index points to a description file that doesn't exist.
   ``<path>`` is the full path that was checked.

``Failed to parse plugin XML file: <path>`` followed by ``XML error: <error>``
   The description file is not valid XML.

``Skipping class without 'type' or 'base_class_type' in <path>.``
   A ``<class>`` element lacks one of the two required attributes.
   The other classes of the file are still printed.
   This is reported as an error because ``pluginlib::ClassLoader`` can't
   read that file either.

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

To find which packages export plugins for one base package, ask the ament
index directly:

.. code-block:: python

   from ament_index_python import get_resources

   print(sorted(get_resources('image_transport__pluginlib__plugin')))

.. code-block:: text

   ['compressed_depth_image_transport', 'compressed_image_transport', 'image_transport', 'resize_image_transport', 'theora_image_transport', 'zstd_image_transport']

Getting started
===============

``ros2plugin`` adds the ``ros2 plugin`` command to the ROS 2 command line.
It lists the plugins that installed packages export with
`pluginlib <https://docs.ros.org/en/rolling/p/pluginlib/>`_, so you can see
what is available and check that your own plugins were installed correctly.

To write a plugin, see the pluginlib documentation and the
`Creating and using plugins (C++)
<https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Pluginlib.html>`_
tutorial.

.. contents::
   :local:

Listing the plugins
-------------------

``ros2 plugin list`` prints every package that exports plugins, followed by
its plugins, one per line:

.. code-block:: console

   $ ros2 plugin list
   compressed_depth_image_transport:
   	image_transport/compressedDepth_pub [compressed_depth_image_transport::CompressedDepthPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/compressedDepth_sub [compressed_depth_image_transport::CompressedDepthSubscriber] (base: image_transport::SubscriberPlugin)
   compressed_image_transport:
   	image_transport/compressed_pub [compressed_image_transport::CompressedPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/compressed_sub [compressed_image_transport::CompressedSubscriber] (base: image_transport::SubscriberPlugin)
   ...
   rosbag2_storage_mcap:
   	mcap [rosbag2_storage_plugins::MCAPStorage] (base: rosbag2_storage::storage_interfaces::ReadWriteInterface)
   ...
   urdf:
   	urdf_xml_parser/URDFXMLParser [urdf::URDFXMLParser] (base: urdf::URDFParser)
   ...

The output above is shortened; the list depends on what is installed.
Packages are sorted by name.
Each plugin line has three parts:

``image_transport/compressed_pub``
   The lookup name: the name you pass to pluginlib to load the plugin.
   It is the ``name`` attribute of the class in the plugin description file
   or, if there is none, the class type.

``[compressed_image_transport::CompressedPublisher]``
   The C++ type of the plugin class.

``(base: image_transport::PublisherPlugin)``
   The base class the plugin implements.

Listing the packages
--------------------

To see only which packages export plugins, use ``--packages``:

.. code-block:: console

   $ ros2 plugin list --packages
   compressed_depth_image_transport
   compressed_image_transport
   draco_point_cloud_transport
   image_transport
   point_cloud_transport
   resize_image_transport
   rosbag2_compression_zstd
   rosbag2_storage_mcap
   rosbag2_storage_sqlite3
   rqt_gui_cpp
   rviz_default_plugins
   test_rosidl_buffer
   theora_image_transport
   urdf
   zlib_point_cloud_transport
   zstd_image_transport
   zstd_point_cloud_transport

Plugins of one package
----------------------

To see the plugins of a single package, give its name with ``--package``:

.. code-block:: console

   $ ros2 plugin list --package image_transport
   image_transport:
   	image_transport/raw_pub [image_transport::RawPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/raw_sub [image_transport::RawSubscriber] (base: image_transport::SubscriberPlugin)

If the package doesn't exist, or exports no plugins, nothing is printed.

Plugins of one base package
---------------------------

Every plugin is registered for a *base package*: the package of its base
class, given as the first argument of
``pluginlib_export_plugin_description_file()``.
A ``pluginlib::ClassLoader`` created for that package is the one that finds
it.
``--base-package`` keeps only the plugins registered for one base package, and
works together with ``--packages`` and ``--package``.
For example, the packages that provide transports for ``image_transport``:

.. code-block:: console

   $ ros2 plugin list --packages --base-package image_transport
   compressed_depth_image_transport
   compressed_image_transport
   image_transport
   resize_image_transport
   theora_image_transport
   zstd_image_transport

``--show-base-package`` adds the base package to every plugin line:

.. code-block:: console

   $ ros2 plugin list --package image_transport --show-base-package
   image_transport:
   	image_transport/raw_pub [image_transport::RawPublisher] (base: image_transport::PublisherPlugin) (base package: image_transport)
   	image_transport/raw_sub [image_transport::RawSubscriber] (base: image_transport::SubscriberPlugin) (base package: image_transport)

Plugins of one base class
-------------------------

There is no option to filter by base class, but the base class is on every
plugin line, so ``grep`` works.
For example, the plugins that can publish images with ``image_transport``:

.. code-block:: console

   $ ros2 plugin list | grep "base: image_transport::PublisherPlugin"
   	image_transport/compressedDepth_pub [compressed_depth_image_transport::CompressedDepthPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/compressed_pub [compressed_image_transport::CompressedPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/raw_pub [image_transport::RawPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/resized_pub [resize_image_transport::ResizedPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/theora_pub [theora_image_transport::TheoraPublisher] (base: image_transport::PublisherPlugin)
   	image_transport/zstd_pub [zstd_image_transport::ZstdPublisher] (base: image_transport::PublisherPlugin)

Where the information comes from
--------------------------------

``ros2 plugin list`` doesn't load any library.
It only reads what the packages installed:

.. image:: images/data_flow.png
   :alt: pluginlib_export_plugin_description_file in CMakeLists.txt installs
         plugins.xml and writes an ament index entry named after the base
         package. ros2 plugin list reads every pluginlib entry and each
         plugins.xml. A pluginlib ClassLoader reads only the entry of its base
         package and then loads the library.

#. In its ``CMakeLists.txt``, a package that exports plugins calls

   .. code-block:: cmake

      pluginlib_export_plugin_description_file(polygon_base plugins.xml)

   The first argument is the package of the base class.
   The second one is the plugin description file, which lists the plugin
   classes and the library that contains them.

#. When the package is installed, the description file goes to
   ``share/<package>/plugins.xml``, and an entry is added to the
   `ament index <https://github.com/ament/ament_cmake/blob/rolling/ament_cmake_core/doc/resource_index.md>`_:
   a file named ``<package>`` in the resource type
   ``<base package>__pluginlib__plugin``, whose content is the path of the
   description file.

#. ``ros2 plugin list`` finds every resource type that ends in
   ``__pluginlib__plugin``, reads the description files they point to and
   prints the ``<class>`` elements.

Because of this, ``ros2 plugin list`` shows what is declared, not what can be
loaded: it doesn't check that the library exists or that the class is really
in it.
:doc:`tutorials` shows how to use it to find the usual mistakes.

Shell completion
----------------

``ros2 plugin`` uses the same completion as the rest of the ``ros2`` command.
Once completion is set up for ``ros2``, the command, the ``list`` verb and its
options complete with :kbd:`Tab`.
Package names after ``--package`` don't complete.

# Copyright 2025 Canonical Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from ament_index_python.resources import get_resource
from ament_index_python.resources import get_resource_types
from ament_index_python.resources import get_resources
from ament_index_python.resources import has_resource

PLUGIN_RESOURCE_TYPE = '__pluginlib__plugin'


def is_plugin_resource_type(resource_type):
    """
    Check if resource_type has the plugin extension.

    :param str resource_type: the resource type name to be evaluated.

    :return: a boolean, True if resource_type has the plugin extension.
    """
    assert resource_type, 'The resource type must not be empty'
    return PLUGIN_RESOURCE_TYPE in resource_type


def get_registered_plugin_resource_list():
    """
    Get all plugin resources registered in the ament index.

    :return: a filtered list containing the plugin resource types.
    """
    return list(filter(is_plugin_resource_type, get_resource_types()))


def get_package_names_with_plugin_resource_types():
    """
    Get the names of all packages that register a plugin resource in the ament index.

    :return: a list of packages exporting plugins.
    """
    # A package exporting plugins for several base classes is listed only once.
    # A dict keeps the packages unique and in the order they were found.
    packages = {}
    for plugin in get_registered_plugin_resource_list():
        packages.update(dict.fromkeys(get_resources(plugin)))
    return list(packages)


def get_package_plugin_resource(*, package_name=None):
    """
    Get all plugin resources registered in the ament index for the given package.

    :param package_name: whose component types are to be retrieved.
    :return: a list of plugin resources relative path.
    """
    plugin_resources = get_registered_plugin_resource_list()
    package_plugins = []
    for plugin_resource in plugin_resources:
        if has_resource(plugin_resource, package_name):
            component_registry, _ = get_resource(plugin_resource, package_name)
            package_plugins += [line.split(';')[0] for line in component_registry.splitlines()]
    return package_plugins


def get_registered_plugin_resources():
    """
    Get all plugin resources registered in the ament index.

    :return: a list of (package name, plugin type names) tuples.
    """
    return [
        (package_name, get_package_plugin_resource(package_name=package_name))
        for package_name in get_package_names_with_plugin_resource_types()
    ]


def get_base_package(resource_type):
    """
    Get the base package of a plugin resource type.

    The base package is the first argument of ``pluginlib_export_plugin_description_file()``:
    a ``pluginlib::ClassLoader`` created for that package reads the plugins registered under it.

    :param str resource_type: a plugin resource type, such as
        ``image_transport__pluginlib__plugin``.
    :return: the base package, such as ``image_transport``.
    """
    return resource_type.split(PLUGIN_RESOURCE_TYPE)[0]


def get_package_plugin_resources_by_base_package(*, package_name=None):
    """
    Get the plugin resources registered in the ament index for the given package.

    Unlike :func:`get_package_plugin_resource`, it keeps the base package each
    description file is registered for.

    :param package_name: whose plugin resources are to be retrieved.
    :return: a list of (base package, plugin resource relative path) tuples.
    """
    package_plugins = []
    for plugin_resource in get_registered_plugin_resource_list():
        if has_resource(plugin_resource, package_name):
            component_registry, _ = get_resource(plugin_resource, package_name)
            base_package = get_base_package(plugin_resource)
            package_plugins += [
                (base_package, line.split(';')[0]) for line in component_registry.splitlines()]
    return package_plugins

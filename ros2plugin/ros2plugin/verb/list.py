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

from collections import namedtuple

import os
import xml.etree.ElementTree as ET

from ament_index_python import get_package_prefix
from ament_index_python import PackageNotFoundError

from ros2plugin.api import get_package_names_with_plugin_resource_types
from ros2plugin.api import get_package_plugin_resources_by_base_package
from ros2plugin.verb import VerbExtension


PluginInfo = namedtuple('PluginInfo', ('name', 'type', 'base', 'base_package'))


class ListVerb(VerbExtension):
    """Output a list of plugins."""

    def add_arguments(self, parser, cli_name):
        parser.add_argument(
            '--packages', action='store_true',
            help='List the packages that register plugins')
        parser.add_argument(
            '--package', type=str,
            help='Name of the package to list plugins from')
        parser.add_argument(
            '--base-package', type=str,
            help='Only list plugins registered for this base package, the one a '
                 'pluginlib::ClassLoader must be created with to find them')
        parser.add_argument(
            '--show-base-package', action='store_true',
            help='Show the base package each plugin is registered for')

    @staticmethod
    def _print_package_names(plugin_resources):
        """Print package names and their associated plugin resource paths."""
        for package_name, package_plugin_resources in sorted(plugin_resources):
            print(f'{package_name}')

    def main(self, *, args):
        # Use getattr so that callers that build the arguments themselves keep working.
        base_package_filter = getattr(args, 'base_package', None)
        show_base_package = getattr(args, 'show_base_package', False)

        plugin_resources = [
            (package_name, get_package_plugin_resources_by_base_package(
                package_name=package_name))
            for package_name in get_package_names_with_plugin_resource_types()
        ]
        if base_package_filter:
            plugin_resources = [
                (pkg, [(base, path) for base, path in res if base == base_package_filter])
                for pkg, res in plugin_resources
            ]
            plugin_resources = [(pkg, res) for pkg, res in plugin_resources if res]

        if args.packages:
            self._print_package_names(plugin_resources)
            return

        if args.package:
            plugin_resources = [
                (pkg, res) for pkg, res in plugin_resources
                if pkg == args.package
            ]

        for package_name, package_plugin_resources in sorted(plugin_resources):
            plugins = []
            print(f'{package_name}:')
            for base_package, package_plugin_resource in package_plugin_resources:
                try:
                    package_prefix = get_package_prefix(package_name)
                except PackageNotFoundError:
                    print(f'Package {package_name} not found.')
                    continue

                # The ament index stores the path with forward slashes, so normalize it
                # to get native separators on all platforms.
                plugin_xml = os.path.normpath(
                    os.path.join(package_prefix, package_plugin_resource))
                if not os.path.isfile(plugin_xml):
                    print(f'XML manifest {os.path.basename(plugin_xml)} not found.')
                    continue

                try:
                    tree = ET.parse(plugin_xml)
                except ET.ParseError as e:
                    print(
                        f'Failed to parse plugin XML file: {plugin_xml}\n'
                        f'XML error: {e}'
                    )
                    continue

                for elem in tree.iter('class'):
                    plugin_type = elem.get('type')
                    base_class_type = elem.get('base_class_type')
                    if plugin_type is None or base_class_type is None:
                        print(
                            f"Skipping class without 'type' or 'base_class_type' "
                            f'in {plugin_xml}.'
                        )
                        continue
                    plugins.append(PluginInfo(
                        elem.get('name', plugin_type), plugin_type, base_class_type,
                        base_package))

            for p in plugins:
                line = f'\t{p.name} [{p.type}] (base: {p.base})'
                if show_base_package:
                    line += f' (base package: {p.base_package})'
                print(line)

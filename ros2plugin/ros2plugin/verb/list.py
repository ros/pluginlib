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
import sys
import xml.etree.ElementTree as ET

from ament_index_python import get_package_prefix
from ament_index_python import PackageNotFoundError

from ros2plugin.api import get_registered_plugin_resources
from ros2plugin.verb import VerbExtension


PluginInfo = namedtuple('PluginInfo', ('name', 'type', 'base'))


def _print_error(message):
    """Print a message on stderr, after anything already printed on stdout."""
    sys.stdout.flush()
    print(message, file=sys.stderr)


class ListVerb(VerbExtension):
    """Output a list of plugins."""

    def add_arguments(self, parser, cli_name):
        parser.add_argument(
            '--packages', action='store_true',
            help='List the packages that register plugins')
        parser.add_argument(
            '--package', type=str,
            help='Name of the package to list plugins from')

    @staticmethod
    def _print_package_names(plugin_resources):
        """Print package names and their associated plugin resource paths."""
        for package_name, package_plugin_resources in sorted(plugin_resources):
            print(f'{package_name}')

    def main(self, *, args):
        plugin_resources = get_registered_plugin_resources()

        if args.packages:
            self._print_package_names(plugin_resources)
            return

        if args.package:
            plugin_resources = [
                (pkg, res) for pkg, res in plugin_resources
                if pkg == args.package
            ]
            if not plugin_resources:
                try:
                    get_package_prefix(args.package)
                except PackageNotFoundError:
                    return f'Package {args.package} not found.'
                _print_error(f'Package {args.package} does not export any plugins.')
                return

        errors = False
        for package_name, package_plugin_resources in sorted(plugin_resources):
            plugins = []
            print(f'{package_name}:')
            for package_plugin_resource in package_plugin_resources:
                try:
                    package_prefix = get_package_prefix(package_name)
                except PackageNotFoundError:
                    _print_error(f'Package {package_name} not found.')
                    errors = True
                    continue

                # The ament index stores the path with forward slashes, so normalize it
                # to get native separators on all platforms.
                plugin_xml = os.path.normpath(
                    os.path.join(package_prefix, package_plugin_resource))
                if not os.path.isfile(plugin_xml):
                    _print_error(f'XML manifest {plugin_xml} not found.')
                    errors = True
                    continue

                try:
                    tree = ET.parse(plugin_xml)
                except ET.ParseError as e:
                    _print_error(
                        f'Failed to parse plugin XML file: {plugin_xml}\n'
                        f'XML error: {e}')
                    errors = True
                    continue

                for elem in tree.iter('class'):
                    plugin_type = elem.get('type')
                    base_class_type = elem.get('base_class_type')
                    if plugin_type is None or base_class_type is None:
                        _print_error(
                            f"Skipping class without 'type' or 'base_class_type' "
                            f'in {plugin_xml}.')
                        errors = True
                        continue
                    plugins.append(PluginInfo(
                        elem.get('name', plugin_type), plugin_type, base_class_type))

            if any(plugins):
                print(*[f'\t{p.name} [{p.type}] (base: {p.base})' for p in plugins], sep='\n')

        # Problems are reported as they are found; the exit code tells scripts about them.
        return 1 if errors else None

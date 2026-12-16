# Copyright 2026 Open Source Robotics Foundation, Inc.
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

import argparse

from ros2plugin.api import get_base_package
from ros2plugin.api import get_package_plugin_resources_by_base_package
from ros2plugin.verb.list import ListVerb


def run_list(capsys, *args):
    parser = argparse.ArgumentParser()
    ListVerb().add_arguments(parser, 'ros2 plugin list')
    ListVerb().main(args=parser.parse_args(list(args)))
    return capsys.readouterr().out.splitlines()


def test_get_base_package():
    assert get_base_package('image_transport__pluginlib__plugin') == 'image_transport'


def test_get_package_plugin_resources_by_base_package(plugin_prefix):
    assert get_package_plugin_resources_by_base_package(package_name='pkg_a') == [
        ('base_pkg', 'share/pkg_a/plugins.xml')]
    # Extra ';' fields in the resource are ignored.
    assert get_package_plugin_resources_by_base_package(package_name='pkg_d') == [
        ('other_pkg', 'share/pkg_d/plugins.xml')]
    assert get_package_plugin_resources_by_base_package(package_name='unknown') == []


def test_default_output_is_unchanged(plugin_prefix, capsys):
    assert run_list(capsys, '--package', 'pkg_a') == [
        'pkg_a:',
        '\tpkg_a/foo [pkg_a::Foo] (base: base_pkg::Base)',
        '\tpkg_a::Bar [pkg_a::Bar] (base: base_pkg::Base)',
    ]


def test_show_base_package(plugin_prefix, capsys):
    assert run_list(capsys, '--package', 'pkg_a', '--show-base-package') == [
        'pkg_a:',
        '\tpkg_a/foo [pkg_a::Foo] (base: base_pkg::Base) (base package: base_pkg)',
        '\tpkg_a::Bar [pkg_a::Bar] (base: base_pkg::Base) (base package: base_pkg)',
    ]


def test_base_package_filter(plugin_prefix, capsys):
    assert run_list(capsys, '--base-package', 'other_pkg') == [
        'pkg_d:',
        '\tpkg_d/baz [pkg_d::Baz] (base: other_pkg::Other)',
    ]
    assert run_list(capsys, '--packages', '--base-package', 'base_pkg') == [
        'pkg_a', 'pkg_b', 'pkg_c', 'pkg_ghost']
    assert run_list(capsys, '--base-package', 'unknown_pkg') == []


def test_plugins_exported_for_the_wrong_base_package(plugin_prefix, capsys):
    # The plugin package registers its plugins under its own name instead of the
    # package of the base class: the mistake is now visible.
    index = plugin_prefix / 'share' / 'ament_index' / 'resource_index'
    (index / 'packages' / 'pkg_wrong').write_text('')
    (index / 'pkg_wrong__pluginlib__plugin').mkdir()
    (index / 'pkg_wrong__pluginlib__plugin' / 'pkg_wrong').write_text(
        'share/pkg_wrong/plugins.xml\n')
    (plugin_prefix / 'share' / 'pkg_wrong').mkdir()
    (plugin_prefix / 'share' / 'pkg_wrong' / 'plugins.xml').write_text(
        '<library path="pkg_wrong_plugins">'
        '<class type="pkg_wrong::Foo" base_class_type="base_pkg::Base"/>'
        '</library>')

    assert run_list(capsys, '--package', 'pkg_wrong', '--show-base-package') == [
        'pkg_wrong:',
        '\tpkg_wrong::Foo [pkg_wrong::Foo] (base: base_pkg::Base) (base package: pkg_wrong)',
    ]
    assert 'pkg_wrong' not in run_list(capsys, '--packages', '--base-package', 'base_pkg')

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

from ros2plugin.verb.list import ListVerb


def run_list(capsys, *, packages=False, package=None):
    return run_list_with_errors(capsys, packages=packages, package=package)[1]


def run_list_with_errors(capsys, *, packages=False, package=None):
    """Return the exit code, the stdout lines and the stderr lines of the list verb."""
    rc = ListVerb().main(args=argparse.Namespace(packages=packages, package=package))
    captured = capsys.readouterr()
    return rc, captured.out.splitlines(), captured.err.splitlines()


def test_add_arguments():
    parser = argparse.ArgumentParser()
    ListVerb().add_arguments(parser, 'ros2 plugin list')
    args = parser.parse_args(['--package', 'pkg_a'])
    assert not args.packages
    assert args.package == 'pkg_a'
    assert parser.parse_args(['--packages']).packages


def test_list_packages(plugin_prefix, capsys):
    assert run_list(capsys, packages=True) == [
        'pkg_a', 'pkg_b', 'pkg_c', 'pkg_d', 'pkg_ghost']


def test_list_single_package(plugin_prefix, capsys):
    # Plugins without a name are listed by their type.
    assert run_list(capsys, package='pkg_a') == [
        'pkg_a:',
        '\tpkg_a/foo [pkg_a::Foo] (base: base_pkg::Base)',
        '\tpkg_a::Bar [pkg_a::Bar] (base: base_pkg::Base)',
    ]


def test_list_unknown_package(plugin_prefix, capsys):
    rc, out, err = run_list_with_errors(capsys, package='unknown_pkg')
    assert rc == 'Package unknown_pkg not found.'
    assert out == []
    assert err == []


def test_list_package_without_plugins(plugin_prefix, capsys):
    # The package exists, so this is not an error, but it is reported.
    index = plugin_prefix / 'share' / 'ament_index' / 'resource_index'
    (index / 'packages' / 'pkg_empty').write_text('')
    rc, out, err = run_list_with_errors(capsys, package='pkg_empty')
    assert rc is None
    assert out == []
    assert err == ['Package pkg_empty does not export any plugins.']


def test_list_single_package_without_problems(plugin_prefix, capsys):
    rc, _, err = run_list_with_errors(capsys, package='pkg_a')
    assert rc is None
    assert err == []


def test_list_package_with_missing_manifest(plugin_prefix, capsys):
    rc, out, err = run_list_with_errors(capsys, package='pkg_b')
    assert rc == 1
    assert out == ['pkg_b:']
    # The full path that was checked is shown.
    assert err == [
        'XML manifest ' + str(plugin_prefix / 'share' / 'pkg_b' / 'missing.xml') +
        ' not found.']


def test_list_all(plugin_prefix, capsys):
    rc, output, errors = run_list_with_errors(capsys)

    # Problems with some packages make the exit code non-zero...
    assert rc == 1
    # ...but the other packages are still listed on stdout.
    assert output == [
        'pkg_a:',
        '\tpkg_a/foo [pkg_a::Foo] (base: base_pkg::Base)',
        '\tpkg_a::Bar [pkg_a::Bar] (base: base_pkg::Base)',
        'pkg_b:',
        'pkg_c:',
        'pkg_d:',
        '\tpkg_d/baz [pkg_d::Baz] (base: other_pkg::Other)',
        'pkg_ghost:',
    ]
    # The problems are reported on stderr.
    assert errors[0] == (
        'XML manifest ' + str(plugin_prefix / 'share' / 'pkg_b' / 'missing.xml') +
        ' not found.')
    assert errors[1] == (
        'Failed to parse plugin XML file: ' +
        str(plugin_prefix / 'share' / 'pkg_c' / 'broken.xml'))
    assert errors[2].startswith('XML error: ')
    assert errors[3:] == ['Package pkg_ghost not found.']

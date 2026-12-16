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

import pytest

from ros2plugin.verb.list import ListVerb


@pytest.fixture
def parser():
    parser = argparse.ArgumentParser(prog='ros2 plugin list')
    ListVerb().add_arguments(parser, 'ros2 plugin list')
    return parser


def test_packages_and_package_are_mutually_exclusive(parser, capsys):
    with pytest.raises(SystemExit) as e:
        parser.parse_args(['--packages', '--package', 'pkg_a'])
    assert e.value.code == 2
    assert 'not allowed with argument' in capsys.readouterr().err


def test_package_completes_packages_with_plugins(parser, plugin_prefix):
    action = next(a for a in parser._actions if a.dest == 'package')
    assert sorted(action.completer()) == ['pkg_a', 'pkg_b', 'pkg_c', 'pkg_d', 'pkg_ghost']

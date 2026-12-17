// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include <pluginlib/class_loader.hpp>  // NOLINT

#include <test_base.hpp>

// The mock install used by this test is made by pluginlib_enable_plugin_testing() with two
// plugin description files and two plugin libraries.

TEST(MultipleDescriptionsTest, classesFromEveryDescriptionAreDeclared) {
  pluginlib::ClassLoader<test_base::Fubar> loader("test_pluginlib_multi", "test_base::Fubar");
  std::vector<std::string> classes = loader.getDeclaredClasses();
  EXPECT_NE(classes.end(), std::find(classes.begin(), classes.end(), "test_pluginlib/foo"));
  EXPECT_NE(classes.end(), std::find(classes.begin(), classes.end(), "test_pluginlib/baz"));
  EXPECT_EQ(2u, loader.getPluginXmlPaths().size());
}

TEST(MultipleDescriptionsTest, pluginsFromEveryLibraryCanBeCreated) {
  pluginlib::ClassLoader<test_base::Fubar> loader("test_pluginlib_multi", "test_base::Fubar");

  std::shared_ptr<test_base::Fubar> foo = loader.createSharedInstance("test_pluginlib/foo");
  foo->initialize(3.0);
  EXPECT_DOUBLE_EQ(9.0, foo->result());

  std::shared_ptr<test_base::Fubar> baz = loader.createSharedInstance("test_pluginlib/baz");
  baz->initialize(3.0);
  EXPECT_DOUBLE_EQ(6.0, baz->result());
}

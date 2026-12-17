cmake_minimum_required(VERSION 3.20)
project(pluginlib)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(class_loader REQUIRED)
find_package(rcutils REQUIRED)
find_package(rcpputils REQUIRED)
find_package(TinyXML2 REQUIRED)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(${PROJECT_NAME} INTERFACE
  ament_cmake_ros_core::ament_ros_defaults
  ament_index_cpp::ament_index_cpp
  class_loader::class_loader
  rcutils::rcutils
  rcpputils::rcpputils
  tinyxml2::tinyxml2)

add_executable(list_plugins src/list_plugins.cpp)
target_include_directories(list_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(list_plugins
  ${PROJECT_NAME}
)
install(TARGETS list_plugins
        DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(
  ament_cmake_ros_core ament_index_cpp class_loader rcutils rcpputils TinyXML2)

# Export old-style CMake variables
ament_export_include_directories("include/${PROJECT_NAME}")

# Export modern CMake targets
ament_export_targets(export_${PROJECT_NAME})

install(
  TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
)

install(
  DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  add_library(test_plugins SHARED ./test/test_plugins.cpp)
  target_compile_definitions(test_plugins PRIVATE "TEST_PLUGINLIB_FIXTURE_BUILDING_LIBRARY")
  target_include_directories(test_plugins PRIVATE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>")
  target_link_libraries(test_plugins ${PROJECT_NAME})

  include("cmake/pluginlib_enable_plugin_testing.cmake")
  pluginlib_enable_plugin_testing(
    CMAKE_TARGET_VAR mock_install_target
    AMENT_PREFIX_PATH_VAR mock_install_path
    PACKAGE_NAME "test_pluginlib"
    PACKAGE_XML "test/test_package.xml"
    PLUGIN_CATEGORY "test_pluginlib"
    PLUGIN_DESCRIPTIONS "test/test_plugins.xml"
    PLUGIN_LIBRARIES test_plugins
  )

  # A second mock install with several plugin description files and libraries
  add_library(test_extra_plugins SHARED ./test/test_extra_plugins.cpp)
  target_compile_definitions(test_extra_plugins PRIVATE "TEST_PLUGINLIB_FIXTURE_BUILDING_LIBRARY")
  target_include_directories(test_extra_plugins PRIVATE
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>")
  target_link_libraries(test_extra_plugins ${PROJECT_NAME})

  pluginlib_enable_plugin_testing(
    CMAKE_TARGET_VAR mock_install_multi_target
    AMENT_PREFIX_PATH_VAR mock_install_multi_path
    PACKAGE_NAME "test_pluginlib_multi"
    PACKAGE_XML "test/test_package_multi.xml"
    PLUGIN_CATEGORY "test_pluginlib_multi"
    PLUGIN_DESCRIPTIONS "test/test_plugins.xml" "test/test_extra_plugins.xml"
    PLUGIN_LIBRARIES test_plugins test_extra_plugins
  )

  ament_add_gtest(${PROJECT_NAME}_unique_ptr_test
    test/unique_ptr_test.cpp
    APPEND_LIBRARY_DIRS "$<TARGET_FILE_DIR:test_plugins>"
    APPEND_ENV AMENT_PREFIX_PATH=${mock_install_path}
  )
  if(TARGET ${PROJECT_NAME}_unique_ptr_test)
    target_link_libraries(${PROJECT_NAME}_unique_ptr_test ${PROJECT_NAME})
    target_include_directories(${PROJECT_NAME}_unique_ptr_test PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>")
    add_dependencies(${PROJECT_NAME}_unique_ptr_test "${mock_install_target}")
  endif()

  ament_add_gtest(${PROJECT_NAME}_utest
    test/utest.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${mock_install_path}
  )
  if(TARGET ${PROJECT_NAME}_utest)
    # Used, but not linked to test ${PROJECT_NAME}'s exports:
    #   rcutils::rcutils
    target_link_libraries(${PROJECT_NAME}_utest ${PROJECT_NAME})
    add_dependencies(${PROJECT_NAME}_utest "${mock_install_target}")
    target_include_directories(${PROJECT_NAME}_utest PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>")
  endif()

  ament_add_gtest(${PROJECT_NAME}_list_plugins_test
    test/list_plugins_test.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${mock_install_path}
  )
  if(TARGET ${PROJECT_NAME}_list_plugins_test)
    target_compile_definitions(${PROJECT_NAME}_list_plugins_test PRIVATE
      "LIST_PLUGINS_EXECUTABLE=\"$<TARGET_FILE:list_plugins>\"")
    add_dependencies(${PROJECT_NAME}_list_plugins_test list_plugins "${mock_install_target}")
  endif()

  ament_add_gtest(${PROJECT_NAME}_multiple_descriptions_test
    test/multiple_descriptions_test.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${mock_install_multi_path}
  )
  if(TARGET ${PROJECT_NAME}_multiple_descriptions_test)
    target_link_libraries(${PROJECT_NAME}_multiple_descriptions_test ${PROJECT_NAME})
    add_dependencies(${PROJECT_NAME}_multiple_descriptions_test "${mock_install_multi_target}")
    target_include_directories(${PROJECT_NAME}_multiple_descriptions_test PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>")
  endif()

  ament_add_gtest(${PROJECT_NAME}_xml_parsing_test
    test/xml_parsing_test.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${mock_install_path}
  )
  if(TARGET ${PROJECT_NAME}_xml_parsing_test)
    target_link_libraries(${PROJECT_NAME}_xml_parsing_test ${PROJECT_NAME})
    add_dependencies(${PROJECT_NAME}_xml_parsing_test "${mock_install_target}")
    target_include_directories(${PROJECT_NAME}_xml_parsing_test PRIVATE
      "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/test/include>")
  endif()

endif()

ament_package(
  CONFIG_EXTRAS "pluginlib-extras.cmake"
)

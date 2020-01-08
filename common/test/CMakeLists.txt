find_gtest()

add_executable(tesseract_common_logging_unit logging_unit.cpp)
target_link_libraries(tesseract_common_logging_unit PRIVATE GTest::GTest GTest::Main tesseract::common)
target_compile_options(tesseract_common_logging_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                             ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_logging_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_cxx_version(tesseract_common_logging_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
add_gtest_discover_tests(tesseract_common_logging_unit)
add_dependencies(tesseract_common_logging_unit tesseract::common)
find_package(boost_plugin_loader REQUIRED)

add_executable(tesseract_common_serialization_unit tesseract_common_serialization_unit.cpp)
target_link_libraries(
  tesseract_common_serialization_unit
  PRIVATE GTest::GTest
          GTest::Main
          tesseract::common
          tesseract::common_test_suite)
target_compile_options(tesseract_common_serialization_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                   ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_serialization_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(tesseract_common_serialization_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_serialization_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_serialization_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_serialization_unit)
add_dependencies(tesseract_common_serialization_unit tesseract::common)

add_executable(tesseract_common_unit tesseract_common_unit.cpp)
target_link_libraries(
  tesseract_common_unit
  PRIVATE GTest::GTest
          GTest::Main
          tesseract::common
          tesseract::common_test_suite)
target_compile_options(tesseract_common_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                     ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(tesseract_common_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_unit)
add_dependencies(tesseract_common_unit tesseract::common)

add_executable(tesseract_common_clone_cache_unit clone_cache_unit.cpp)
target_link_libraries(tesseract_common_clone_cache_unit PRIVATE GTest::GTest GTest::Main tesseract::common)
target_compile_options(tesseract_common_clone_cache_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                 ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_clone_cache_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(tesseract_common_clone_cache_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_clone_cache_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_clone_cache_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_clone_cache_unit)
add_dependencies(tesseract_common_clone_cache_unit tesseract::common)

add_library(tesseract_common_test_plugins test_plugin_multiply.cpp test_profile_factory.cpp)
target_link_libraries(tesseract_common_test_plugins PUBLIC tesseract::common boost_plugin_loader::boost_plugin_loader)
target_compile_options(tesseract_common_test_plugins PUBLIC ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                            ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_test_plugins PUBLIC ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(tesseract_common_test_plugins ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_test_plugins PUBLIC VERSION ${TESSERACT_CXX_VERSION})

add_executable(tesseract_common_plugin_loader_unit plugin_loader_unit.cpp)
target_link_libraries(
  tesseract_common_plugin_loader_unit
  PRIVATE GTest::GTest
          GTest::Main
          tesseract::common
          boost_plugin_loader::boost_plugin_loader)
target_compile_options(tesseract_common_plugin_loader_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                   ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_plugin_loader_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_compile_definitions(tesseract_common_plugin_loader_unit PRIVATE TEST_PLUGIN_DIR="${CMAKE_CURRENT_BINARY_DIR}")
target_clang_tidy(tesseract_common_plugin_loader_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_plugin_loader_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_plugin_loader_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_plugin_loader_unit)
add_dependencies(tesseract_common_plugin_loader_unit tesseract::common)

add_executable(tesseract_common_profile_plugin_factory_unit profile_plugin_factory_unit.cpp)
target_link_libraries(
  tesseract_common_profile_plugin_factory_unit
  PRIVATE GTest::GTest
          GTest::Main
          tesseract::common
          boost_plugin_loader::boost_plugin_loader)
target_compile_options(tesseract_common_profile_plugin_factory_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                            ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_profile_plugin_factory_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_compile_definitions(tesseract_common_profile_plugin_factory_unit
                           PRIVATE TEST_PLUGIN_DIR="${CMAKE_CURRENT_BINARY_DIR}")
target_clang_tidy(tesseract_common_profile_plugin_factory_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_profile_plugin_factory_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_profile_plugin_factory_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_profile_plugin_factory_unit)
add_dependencies(tesseract_common_profile_plugin_factory_unit tesseract::common)

add_executable(tesseract_common_resource_unit resource_locator_unit.cpp)
target_link_libraries(tesseract_common_resource_unit PRIVATE GTest::GTest GTest::Main tesseract::common)
target_compile_options(tesseract_common_resource_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                              ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_resource_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_compile_definitions(tesseract_common_resource_unit PRIVATE TESSERACT_INSTALL_PREFIX="${CMAKE_INSTALL_PREFIX}")
target_clang_tidy(tesseract_common_resource_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_resource_unit PRIVATE VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_resource_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_resource_unit)
add_dependencies(tesseract_common_resource_unit tesseract::common)

add_executable(tesseract_common_utils_unit utils_unit.cpp)
target_link_libraries(tesseract_common_utils_unit PRIVATE GTest::GTest GTest::Main tesseract::common)
target_compile_options(tesseract_common_utils_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                           ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_clang_tidy(tesseract_common_utils_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_utils_unit PRIVATE VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_utils_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_utils_unit)
add_dependencies(tesseract_common_utils_unit tesseract::common)

add_executable(tesseract_common_name_id_unit name_id_unit.cpp)
target_link_libraries(
  tesseract_common_name_id_unit
  PRIVATE GTest::GTest
          GTest::Main
          tesseract::common
          tesseract::common_test_suite)
target_compile_options(tesseract_common_name_id_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                             ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_name_id_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(tesseract_common_name_id_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_name_id_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_name_id_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_name_id_unit)
add_dependencies(tesseract_common_name_id_unit tesseract::common)

add_executable(tesseract_common_property_tree_unit property_tree_unit.cpp)
target_link_libraries(tesseract_common_property_tree_unit PRIVATE GTest::GTest GTest::Main tesseract::common)
target_compile_options(tesseract_common_property_tree_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                   ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_property_tree_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_clang_tidy(tesseract_common_property_tree_unit ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
target_cxx_version(tesseract_common_property_tree_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
target_code_coverage(
  tesseract_common_property_tree_unit
  PRIVATE
  ALL
  EXCLUDE ${COVERAGE_EXCLUDE}
  ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
add_gtest_discover_tests(tesseract_common_property_tree_unit)
add_dependencies(tesseract_common_property_tree_unit tesseract::common)

if(TESSERACT_ENABLE_BENCHMARKING)
  add_subdirectory(benchmarks)
endif()

add_executable(tesseract_common_kinematic_limits_unit kinematic_limits_unit.cpp)
target_link_libraries(tesseract_common_kinematic_limits_unit PRIVATE GTest::GTest GTest::Main tesseract::common)
target_compile_options(tesseract_common_kinematic_limits_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                      ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_kinematic_limits_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_cxx_version(tesseract_common_kinematic_limits_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
add_gtest_discover_tests(tesseract_common_kinematic_limits_unit)

add_executable(tesseract_common_interpolators_unit interpolators_unit.cpp)
target_link_libraries(tesseract_common_interpolators_unit PRIVATE GTest::GTest GTest::Main tesseract::common)
target_compile_options(tesseract_common_interpolators_unit PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE}
                                                                   ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
target_compile_definitions(tesseract_common_interpolators_unit PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
target_cxx_version(tesseract_common_interpolators_unit PUBLIC VERSION ${TESSERACT_CXX_VERSION})
add_gtest_discover_tests(tesseract_common_interpolators_unit)

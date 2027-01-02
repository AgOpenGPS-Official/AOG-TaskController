# Unit and integration tests, on GoogleTest like AgIsoStack++. Each TEST shows
# up in CTest on its own, so a failure names the case that broke.

include(FetchContent)
FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG v1.17.0)
# Windows: use the same runtime library as the rest of the build.
set(gtest_force_shared_crt
    ON
    CACHE BOOL "" FORCE)
set(INSTALL_GTEST
    OFF
    CACHE BOOL "" FORCE)
set(BUILD_GMOCK
    OFF
    CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

include(GoogleTest)

set(AOG_TC_ROOT ${CMAKE_CURRENT_LIST_DIR}/..)
set(STACK_LIBS isobus::Isobus isobus::Utility)

# All test executables, so CI can build them with one target.
add_custom_target(aog_tc_tests COMMENT "Built every test executable")

# Adds a GoogleTest executable with the project's include path and registers
# each of its TESTs with CTest. Usage: aog_tc_add_test(name SOURCES ...
# [LIBRARIES ...] [INCLUDES ...] [DEFINITIONS ...] [PROPERTIES ...]) where
# PROPERTIES are set on every discovered test.
function(aog_tc_add_test name)
  cmake_parse_arguments(
    ARG "" "" "SOURCES;LIBRARIES;INCLUDES;DEFINITIONS;PROPERTIES" ${ARGN})
  add_executable(${name} ${ARG_SOURCES})
  target_compile_features(${name} PRIVATE cxx_std_20)
  set_target_properties(${name} PROPERTIES CXX_EXTENSIONS OFF)
  target_include_directories(${name} PRIVATE ${AOG_TC_ROOT}/include
                                             ${ARG_INCLUDES})
  target_compile_definitions(${name} PRIVATE ${ARG_DEFINITIONS})
  target_link_libraries(${name} PRIVATE GTest::gtest_main ${ARG_LIBRARIES})
  add_dependencies(aog_tc_tests ${name})
  # PRE_TEST lists the cases when CTest runs, so cross-compiled or slow-to-start
  # executables do not break the build.
  gtest_discover_tests(${name} DISCOVERY_MODE PRE_TEST
                       PROPERTIES ${ARG_PROPERTIES})
endfunction()

aog_tc_add_test(aog_packet_parser_tests SOURCES aog_packet_parser_tests.cpp)

aog_tc_add_test(tc_number_conflict_tests SOURCES tc_number_conflict_tests.cpp
                LIBRARIES ${STACK_LIBS})
aog_tc_add_test(aog_position_tests SOURCES aog_position_tests.cpp
                ${AOG_TC_ROOT}/src/aog_position.cpp)

aog_tc_add_test(distance_counter_tests SOURCES distance_counter_tests.cpp)

aog_tc_add_test(
  tc_address_settings_tests
  SOURCES
  tc_address_settings_tests.cpp
  ${AOG_TC_ROOT}/src/settings.cpp
  ${AOG_TC_ROOT}/src/config_file.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  Threads::Threads
  nlohmann_json::nlohmann_json
  DEFINITIONS
  PROJECT_VERSION="${PROJECT_VERSION}"
  PROJECT_NAME="${PROJECT_NAME}")

aog_tc_add_test(tc_number_choice_tests SOURCES tc_number_choice_tests.cpp
                LIBRARIES ${STACK_LIBS})

aog_tc_add_test(
  guidance_track_tests
  SOURCES
  guidance_track_tests.cpp
  ${AOG_TC_ROOT}/src/guidance_track_context.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  Threads::Threads)

aog_tc_add_test(async_log_tests SOURCES async_log_tests.cpp
                ${AOG_TC_ROOT}/src/async_log.cpp LIBRARIES Threads::Threads)

aog_tc_add_test(
  section_demand_tests
  SOURCES
  section_demand_tests.cpp
  ${AOG_TC_ROOT}/src/section_demand.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  Threads::Threads)

aog_tc_add_test(developer_mode_tests SOURCES developer_mode_tests.cpp
                ${AOG_TC_ROOT}/src/developer_mode.cpp)

aog_tc_add_test(
  tc_quiet_period_tests
  SOURCES
  tc_quiet_period_tests.cpp
  ${AOG_TC_ROOT}/src/tc_quiet_period.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  Threads::Threads)

aog_tc_add_test(
  task_store_tests
  SOURCES
  task_store_tests.cpp
  ${AOG_TC_ROOT}/tasks/src/task_store.cpp
  ${AOG_TC_ROOT}/src/config_file.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  Threads::Threads
  nlohmann_json::nlohmann_json
  INCLUDES
  ${AOG_TC_ROOT}/tasks/include)

aog_tc_add_test(
  office_file_tests
  SOURCES
  office_file_tests.cpp
  ${AOG_TC_ROOT}/tasks/src/office_file.cpp
  LIBRARIES
  Boost::property_tree
  INCLUDES
  ${AOG_TC_ROOT}/tasks/include)

aog_tc_add_test(
  office_import_tests
  SOURCES
  office_import_tests.cpp
  ${AOG_TC_ROOT}/tasks/src/office_import.cpp
  ${AOG_TC_ROOT}/tasks/src/office_file.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  Boost::property_tree
  Threads::Threads
  INCLUDES
  ${AOG_TC_ROOT}/tasks/include)

aog_tc_add_test(
  office_tasks_tests
  SOURCES
  office_tasks_tests.cpp
  ${AOG_TC_ROOT}/tasks/src/office_tasks.cpp
  ${AOG_TC_ROOT}/tasks/src/office_file.cpp
  LIBRARIES
  ${STACK_LIBS}
  Boost::property_tree
  INCLUDES
  ${AOG_TC_ROOT}/tasks/include)

aog_tc_add_test(
  task_totals_tests
  SOURCES
  task_totals_tests.cpp
  ${AOG_TC_ROOT}/tasks/src/task_totals.cpp
  ${AOG_TC_ROOT}/tasks/src/task_store.cpp
  ${AOG_TC_ROOT}/tasks/src/isoxml_export.cpp
  ${AOG_TC_ROOT}/src/config_file.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  ${STACK_LIBS}
  Boost::property_tree
  Threads::Threads
  nlohmann_json::nlohmann_json
  INCLUDES
  ${AOG_TC_ROOT}/tasks/include
  DEFINITIONS
  PROJECT_VERSION="${PROJECT_VERSION}")

aog_tc_add_test(element_hierarchy_tests SOURCES element_hierarchy_tests.cpp
                LIBRARIES ${STACK_LIBS})

aog_tc_add_test(
  tractor_facilities_tests
  SOURCES
  tractor_facilities_tests.cpp
  ${AOG_TC_ROOT}/src/tractor_facilities.cpp
  LIBRARIES
  ${STACK_LIBS}
  isobus::HardwareIntegration)

aog_tc_add_test(
  bus_identity_tests
  SOURCES
  bus_identity_tests.cpp
  timer_resolution.cpp
  ${AOG_TC_ROOT}/src/bus_identity.cpp
  ${AOG_TC_ROOT}/src/tractor_facilities.cpp
  LIBRARIES
  ${STACK_LIBS}
  isobus::HardwareIntegration
  Threads::Threads)
if(WIN32)
  target_link_libraries(bus_identity_tests PRIVATE winmm)
endif()

# Sharing the bus with other Tractor ECUs (ISO 11783-9 4.4.2.1)
aog_tc_add_test(
  tecu_coexistence_tests
  SOURCES
  tecu_coexistence_tests.cpp
  ${AOG_TC_ROOT}/src/tecu_coexistence.cpp
  ${AOG_TC_ROOT}/src/tractor_facilities.cpp
  LIBRARIES
  ${STACK_LIBS}
  isobus::HardwareIntegration)

aog_tc_add_test(
  nmea2000_position_tests SOURCES nmea2000_position_tests.cpp
  ${AOG_TC_ROOT}/src/nmea2000_position.cpp LIBRARIES ${STACK_LIBS})

# The VT text capacities come from the pool header.
aog_tc_add_test(
  ui_status_tests
  SOURCES
  ui_status_tests.cpp
  ${AOG_TC_ROOT}/vt/src/ui_status.cpp
  INCLUDES
  ${AOG_TC_ROOT}/vt/include
  ${AOG_TC_ROOT}/vt/pool)

aog_tc_add_test(
  device_details_tests
  SOURCES
  device_details_tests.cpp
  ${AOG_TC_ROOT}/vt/src/device_details.cpp
  ${AOG_TC_ROOT}/vt/src/ui_status.cpp
  INCLUDES
  ${AOG_TC_ROOT}/vt/include
  ${AOG_TC_ROOT}/vt/pool)

aog_tc_add_test(
  rate_page_tests
  SOURCES
  rate_page_tests.cpp
  ${AOG_TC_ROOT}/vt/src/ui_status.cpp
  ${AOG_TC_ROOT}/vt/src/rate_page.cpp
  LIBRARIES
  ${STACK_LIBS}
  INCLUDES
  ${AOG_TC_ROOT}/vt/include
  ${AOG_TC_ROOT}/tasks/include
  ${AOG_TC_ROOT}/vt/pool)

aog_tc_add_test(
  task_page_tests
  SOURCES
  task_page_tests.cpp
  ${AOG_TC_ROOT}/vt/src/ui_status.cpp
  ${AOG_TC_ROOT}/vt/src/task_page.cpp
  LIBRARIES
  ${STACK_LIBS}
  INCLUDES
  ${AOG_TC_ROOT}/vt/include
  ${AOG_TC_ROOT}/tasks/include
  ${AOG_TC_ROOT}/vt/pool)

aog_tc_add_test(
  task_list_tests
  SOURCES
  task_list_tests.cpp
  ${AOG_TC_ROOT}/vt/src/ui_status.cpp
  ${AOG_TC_ROOT}/vt/src/task_list.cpp
  LIBRARIES
  ${STACK_LIBS}
  INCLUDES
  ${AOG_TC_ROOT}/vt/include
  ${AOG_TC_ROOT}/tasks/include
  ${AOG_TC_ROOT}/vt/pool)

aog_tc_add_test(
  vt_command_cache_tests
  SOURCES
  vt_command_cache_tests.cpp
  LIBRARIES
  ${STACK_LIBS}
  INCLUDES
  ${AOG_TC_ROOT}/vt/include)

aog_tc_add_test(
  vt_keys_tests
  SOURCES
  vt_keys_tests.cpp
  LIBRARIES
  ${STACK_LIBS}
  INCLUDES
  ${AOG_TC_ROOT}/vt/include
  ${AOG_TC_ROOT}/vt/pool)

aog_tc_add_test(
  vt_language_tests
  SOURCES
  vt_language_tests.cpp
  ${AOG_TC_ROOT}/vt/src/vt_language.cpp
  LIBRARIES
  ${STACK_LIBS}
  isobus::HardwareIntegration
  INCLUDES
  ${AOG_TC_ROOT}/vt/include)

aog_tc_add_test(
  settings_tests
  SOURCES
  settings_tests.cpp
  ${AOG_TC_ROOT}/src/settings.cpp
  ${AOG_TC_ROOT}/src/config_file.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  Threads::Threads
  nlohmann_json::nlohmann_json
  DEFINITIONS
  PROJECT_VERSION="${PROJECT_VERSION}"
  PROJECT_NAME="${PROJECT_NAME}")

# A stack TaskControllerClient connected to MyTCServer over a virtual CAN bus on
# a fake clock, one parameterized case per pool shape. The TC reads its settings
# from the config directory, so it gets one of its own instead of the
# developer's, with a folder in it for each test process. The tests mostly wait,
# so ctest -j 12 is much faster than one at a time.
aog_tc_add_test(
  tc_virtual_implement_tests
  SOURCES
  tc_virtual_implement_tests.cpp
  timer_resolution.cpp
  ${AOG_TC_ROOT}/src/task_controller.cpp
  ${AOG_TC_ROOT}/src/settings.cpp
  ${AOG_TC_ROOT}/src/config_file.cpp
  ${AOG_TC_ROOT}/tasks/src/task_store.cpp
  ${AOG_TC_ROOT}/tasks/src/isoxml_export.cpp
  ${AOG_TC_ROOT}/tasks/src/task_totals.cpp
  ${AOG_TC_ROOT}/src/async_log.cpp
  LIBRARIES
  ${STACK_LIBS}
  Boost::property_tree
  isobus::HardwareIntegration
  Threads::Threads
  nlohmann_json::nlohmann_json
  INCLUDES
  ${AOG_TC_ROOT}/tasks/include
  DEFINITIONS
  PROJECT_VERSION="${PROJECT_VERSION}"
  PROJECT_NAME="${PROJECT_NAME}"
  PROPERTIES
  TIMEOUT
  60
  ENVIRONMENT
  "XDG_CONFIG_HOME=${CMAKE_CURRENT_BINARY_DIR}/tc_virtual_implement_config")
if(WIN32)
  # winmm: timeBeginPeriod (timer_resolution.cpp).
  target_link_libraries(tc_virtual_implement_tests PRIVATE winmm)
endif()

# The real pool must pass, and a deliberately broken one must be caught.
aog_tc_add_test(
  object_pool_tests
  SOURCES
  object_pool_tests.cpp
  LIBRARIES
  ${STACK_LIBS}
  DEFINITIONS
  AOG_TC_IOP_PATH="${AOG_TC_IOP_SOURCE}"
  MALFORMED_IOP_PATH="${CMAKE_CURRENT_LIST_DIR}/testdata/malformed_pool.iop")

aog_tc_add_test(
  isoxml_export_tests
  SOURCES
  isoxml_export_tests.cpp
  ${AOG_TC_ROOT}/tasks/src/isoxml_export.cpp
  LIBRARIES
  ${STACK_LIBS}
  Boost::property_tree
  INCLUDES
  ${AOG_TC_ROOT}/tasks/include
  DEFINITIONS
  PROJECT_VERSION="1.2.3")

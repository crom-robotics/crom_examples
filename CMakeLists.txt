cmake_minimum_required(VERSION 3.16)
project(crom_examples CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
# Brings CARGO_EXECUTABLE and crom_cargo_args(): cargo against the installed CROM crates
find_package(crom REQUIRED)
# The C++ API
find_package(crom_cpp REQUIRED)
# The types of the interfaces the programs use, generated once by their companion packages
# (C++ headers, and the crates crom_<package> for Rust, D-136)
find_package(crom_example_interfaces REQUIRED)
find_package(crom_std_msgs REQUIRED)
find_package(crom_sensor_msgs REQUIRED)

crom_cargo_args(CROM_EXAMPLES_CARGO_ARGS)
set(CROM_EXAMPLES_TARGET_DIR "${CMAKE_CURRENT_BINARY_DIR}/cargo")
# Where the programs are: another directory when built for another platform.
crom_cargo_output(CROM_EXAMPLES_OUT "${CROM_EXAMPLES_TARGET_DIR}")

add_custom_target(crom_examples_cargo_build ALL
  COMMAND ${CARGO_EXECUTABLE} build --quiet --release --bins ${CROM_EXAMPLES_CARGO_ARGS}
    --target-dir ${CROM_EXAMPLES_TARGET_DIR}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build (CROM examples)"
  VERBATIM
)

# `ros2 run crom_examples talker`, `ros2 run crom_examples listener`
install(PROGRAMS
  ${CROM_EXAMPLES_OUT}/talker
  ${CROM_EXAMPLES_OUT}/local_talker
  ${CROM_EXAMPLES_OUT}/checked_talker
  ${CROM_EXAMPLES_OUT}/guarded_listener
  ${CROM_EXAMPLES_OUT}/listener
  ${CROM_EXAMPLES_OUT}/relay
  ${CROM_EXAMPLES_OUT}/metronome
  ${CROM_EXAMPLES_OUT}/chain_pipeline
  ${CROM_EXAMPLES_OUT}/ordered
  ${CROM_EXAMPLES_OUT}/two_rates
  ${CROM_EXAMPLES_OUT}/run_trigger_between
  ${CROM_EXAMPLES_OUT}/run_calling_thread
  ${CROM_EXAMPLES_OUT}/run_own_loop
  ${CROM_EXAMPLES_OUT}/run_components
  ${CROM_EXAMPLES_OUT}/on_messages
  ${CROM_EXAMPLES_OUT}/chain_triggers
  ${CROM_EXAMPLES_OUT}/chain_on_data
  ${CROM_EXAMPLES_OUT}/run_reconfigure
  ${CROM_EXAMPLES_OUT}/lookout
  ${CROM_EXAMPLES_OUT}/activities
  ${CROM_EXAMPLES_OUT}/heater
  ${CROM_EXAMPLES_OUT}/group
  ${CROM_EXAMPLES_OUT}/add_two_ints_server
  ${CROM_EXAMPLES_OUT}/add_two_ints_client
  ${CROM_EXAMPLES_OUT}/cruise
  ${CROM_EXAMPLES_OUT}/fibonacci_action_server
  ${CROM_EXAMPLES_OUT}/fibonacci_action_client
  ${CROM_EXAMPLES_OUT}/tf_broadcaster
  ${CROM_EXAMPLES_OUT}/tf_listener
  ${CROM_EXAMPLES_OUT}/switchboard
  ${CROM_EXAMPLES_OUT}/console
  ${CROM_EXAMPLES_OUT}/usage_watch
  ${CROM_EXAMPLES_OUT}/watchdog
  ${CROM_EXAMPLES_OUT}/memory
  ${CROM_EXAMPLES_OUT}/camera
  ${CROM_EXAMPLES_OUT}/lockstep
  ${CROM_EXAMPLES_OUT}/rover
  ${CROM_EXAMPLES_OUT}/mode_manager
  ${CROM_EXAMPLES_OUT}/costmap_guard
  ${CROM_EXAMPLES_OUT}/supervisor
  ${CROM_EXAMPLES_OUT}/look_around
  ${CROM_EXAMPLES_OUT}/type_info
  ${CROM_EXAMPLES_OUT}/clock_pin
  ${CROM_EXAMPLES_OUT}/run_process
  ${CROM_EXAMPLES_OUT}/deadman
  ${CROM_EXAMPLES_OUT}/run_timer
  ${CROM_EXAMPLES_OUT}/inheritance_lifecycle
  ${CROM_EXAMPLES_OUT}/run_activities
  DESTINATION lib/${PROJECT_NAME}
)

# The same programs in C++: `ros2 run crom_examples talker_cpp`, `listener_cpp`...
foreach(program talker local_talker checked_talker guarded_listener listener relay metronome chain_pipeline ordered heater cruise
    memory activities rover run_process deadman run_timer inheritance_lifecycle run_activities chain_on_data
    on_messages run_trigger_between run_calling_thread run_own_loop run_components)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom::crom crom::example_interfaces)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()
# The allocations of its real-time steps are watched (D-139): one line.
crom_watch_allocations(metronome_cpp)

# A service has a type of its own: its request and its response come with it.
foreach(program add_two_ints_server add_two_ints_client)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom::crom crom::example_interfaces)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# And an action has its goal, its result and its news.
foreach(program fibonacci_action_server fibonacci_action_client)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom::crom crom::example_interfaces)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# Transforms need no message type of their own, and neither does a program that only counts.
foreach(program tf_broadcaster tf_listener two_rates chain_triggers run_reconfigure lookout group switchboard console usage_watch watchdog lockstep costmap_guard
    supervisor
    look_around type_info clock_pin)
  add_executable(${program}_cpp cpp/${program}.cpp)
  target_link_libraries(${program}_cpp crom::crom)
  install(TARGETS ${program}_cpp DESTINATION lib/${PROJECT_NAME})
endforeach()

# A program that manages the modes of the system: it reads them on /crom/mode (std_msgs).
add_executable(mode_manager_cpp cpp/mode_manager.cpp)
target_link_libraries(mode_manager_cpp crom::crom crom::std_msgs)
install(TARGETS mode_manager_cpp DESTINATION lib/${PROJECT_NAME})

# A camera: a large message (an image) on a topic of declared, fixed size.
add_executable(camera_cpp cpp/camera.cpp)
target_link_libraries(camera_cpp crom::crom crom::sensor_msgs)
install(TARGETS camera_cpp DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS py/camera.py DESTINATION lib/${PROJECT_NAME} RENAME camera_py)

# ROS 2 and CROM in one program: an rclcpp node with real-time activities of CROM.
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(crom_geometry_msgs REQUIRED)
add_executable(ros2_with_crom cpp/ros2_with_crom.cpp)
target_link_libraries(ros2_with_crom crom::crom crom::geometry_msgs rclcpp::rclcpp
  ${geometry_msgs_TARGETS})
install(TARGETS ros2_with_crom DESTINATION lib/${PROJECT_NAME})

# Topics with the message types of ROS 2, converted at the port (A-22): no rclcpp needed.
add_executable(ros_types_cpp cpp/ros_types.cpp)
target_link_libraries(ros_types_cpp crom::crom crom::geometry_msgs ${geometry_msgs_TARGETS})
install(TARGETS ros_types_cpp DESTINATION lib/${PROJECT_NAME})

# And in Python: `ros2 run crom_examples talker_py`, `listener_py`...
foreach(program talker local_talker checked_talker guarded_listener listener relay metronome chain_pipeline ordered heater
    add_two_ints_server add_two_ints_client
    cruise fibonacci_action_server fibonacci_action_client tf_broadcaster tf_listener two_rates group switchboard
    watchdog memory activities lockstep rover mode_manager supervisor ros2_with_crom run_process look_around raw_relay
    type_info clock_pin deadman chain_triggers chain_on_data run_reconfigure lookout console usage_watch run_timer
    inheritance_lifecycle run_activities on_messages run_trigger_between run_calling_thread run_own_loop
    run_components)
  install(PROGRAMS py/${program}.py DESTINATION lib/${PROJECT_NAME} RENAME ${program}_py)
endforeach()

# And in TypeScript, for Node (D-120): `ros2 run crom_examples talker_ts`, `listener_ts`.
find_package(crom_ts QUIET)
if(crom_ts_AVAILABLE)
  # Each with the static types of its messages (crom generate ts).
  set(types_talker example_interfaces/msg/String)
  set(types_listener example_interfaces/msg/String)
  set(types_cruise example_interfaces/msg/String)
  set(types_add_two_ints_server example_interfaces/srv/AddTwoInts)
  set(types_add_two_ints_client example_interfaces/srv/AddTwoInts)
  set(types_fibonacci_action_server example_interfaces/action/Fibonacci)
  set(types_fibonacci_action_client example_interfaces/action/Fibonacci)
  set(types_mode_manager std_msgs/msg/String)
  set(types_activities example_interfaces/msg/String)
  set(types_deadman example_interfaces/msg/String)
  set(types_checked_talker example_interfaces/msg/String)
  set(types_guarded_listener example_interfaces/msg/String)
  set(types_local_talker example_interfaces/msg/String)
  set(types_memory example_interfaces/msg/String)
  set(types_relay example_interfaces/msg/String)
  set(types_ordered example_interfaces/msg/String)
  set(types_rover example_interfaces/msg/String)
  set(types_camera sensor_msgs/msg/Image)
  set(types_run_own_loop example_interfaces/msg/String)
  set(types_run_components example_interfaces/msg/String)
  foreach(program talker listener add_two_ints_server add_two_ints_client
      fibonacci_action_server fibonacci_action_client cruise tf_broadcaster tf_listener switchboard mode_manager
      activities group supervisor run_process look_around type_info clock_pin deadman checked_talker guarded_listener watchdog
      local_talker memory metronome heater relay raw_relay camera lockstep ordered rover two_rates lookout console usage_watch
      run_timer inheritance_lifecycle run_activities run_own_loop run_components)
    if(types_${program})
      crom_ts_add_program(${program}_ts ts/${program}.ts TYPES ${types_${program}})
    else()
      crom_ts_add_program(${program}_ts ts/${program}.ts)
    endif()
    install(PROGRAMS ${${program}_ts_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  set(test_typescript 1)
else()
  set(test_typescript 0)
  message(STATUS "CROM for TypeScript is not available: the TypeScript examples are not built")
endif()

# An extension of crom: installed as `crom-hello`, it makes `crom hello` (D-107).
install(PROGRAMS py/crom_hello.py DESTINATION lib/${PROJECT_NAME} RENAME crom-hello)
# `crom topic list` written again with the public API only: `crom topics` (D-125).
install(PROGRAMS py/crom_topics.py DESTINATION lib/${PROJECT_NAME} RENAME crom-topics)

# The parameters of `cruise` in a file: `--ros-args --params-file <this>`
install(DIRECTORY params DESTINATION share/${PROJECT_NAME})

# Some of the examples as one system: `crom check --file <this>`
install(FILES crom.system.yaml ordered.system.yaml modes.system.yaml DESTINATION share/${PROJECT_NAME})

# And in Ada, where there is a compiler for it: `ros2 run crom_examples talker_ada`, `listener_ada`
find_package(crom_ada QUIET)
set(test_languages "rust:cpp:python")
if(crom_ada_AVAILABLE)
  foreach(program talker local_talker checked_talker guarded_listener listener relay memory activities ordered
      chain_pipeline rover run_process deadman chain_on_data on_messages run_trigger_between
      run_calling_thread run_own_loop run_components)
    crom_ada_add_executable(${program}_ada ada/${program}.adb TYPES example_interfaces/msg/String)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  # The allocations of its real-time steps are watched (D-139).
  crom_ada_add_executable(metronome_ada ada/metronome.adb WATCH_ALLOCATIONS)
  install(PROGRAMS ${metronome_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Without messages: components that live as one.
  crom_ada_add_executable(group_ada ada/group.adb)
  install(PROGRAMS ${group_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Without messages either: it looks at other components and asks them.
  crom_ada_add_executable(supervisor_ada ada/supervisor.adb)
  install(PROGRAMS ${supervisor_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Neither: it asks what the commands of crom say (D-125).
  crom_ada_add_executable(look_around_ada ada/look_around.adb)
  install(PROGRAMS ${look_around_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  crom_ada_add_executable(type_info_ada ada/type_info.adb)
  install(PROGRAMS ${type_info_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  crom_ada_add_executable(clock_pin_ada ada/clock_pin.adb)
  install(PROGRAMS ${clock_pin_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Neither: what it relays are bytes, of any type (D-94, D-125).
  crom_ada_add_executable(raw_relay_ada ada/raw_relay.adb)
  install(PROGRAMS ${raw_relay_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Without messages either: two activities that share a costmap in place.
  crom_ada_add_executable(costmap_guard_ada ada/costmap_guard.adb)
  install(PROGRAMS ${costmap_guard_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Without messages either: a loop and an activity that only count.
  crom_ada_add_executable(two_rates_ada ada/two_rates.adb)
  install(PROGRAMS ${two_rates_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Without messages either: components written as types derived from Crom.Component.
  foreach(program run_timer inheritance_lifecycle run_activities)
    crom_ada_add_executable(${program}_ada ada/${program}.adb)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  # Without messages either: a trigger, a robot that configures itself again, a view asked in a step.
  foreach(program chain_triggers run_reconfigure lookout)
    crom_ada_add_executable(${program}_ada ada/${program}.adb)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  # Without messages either: they rewire, manage and measure others from outside.
  foreach(program switchboard console usage_watch)
    crom_ada_add_executable(${program}_ada ada/${program}.adb)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  # A watchdog on the deadline, without messages too.
  crom_ada_add_executable(watchdog_ada ada/watchdog.adb)
  install(PROGRAMS ${watchdog_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # A program that manages the modes, reading them on /crom/mode.
  crom_ada_add_executable(mode_manager_ada ada/mode_manager.adb TYPES std_msgs/msg/String)
  install(PROGRAMS ${mode_manager_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # Services: the server and the client of the ROS 2 demos.
  foreach(program add_two_ints_server add_two_ints_client)
    crom_ada_add_executable(${program}_ada ada/${program}.adb
      TYPES example_interfaces/srv/AddTwoInts_Request example_interfaces/srv/AddTwoInts_Response)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  # An action: its goal, its result and its news.
  foreach(program fibonacci_action_server fibonacci_action_client)
    crom_ada_add_executable(${program}_ada ada/${program}.adb
      TYPES example_interfaces/action/Fibonacci_Goal example_interfaces/action/Fibonacci_Result
      example_interfaces/action/Fibonacci_Feedback)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  # Transforms between frames.
  foreach(program tf_broadcaster tf_listener)
    crom_ada_add_executable(${program}_ada ada/${program}.adb)
    install(PROGRAMS ${${program}_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  # Parameters, declared with their limits.
  crom_ada_add_executable(cruise_ada ada/cruise.adb TYPES example_interfaces/msg/String)
  install(PROGRAMS ${cruise_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  # A simulator that waits for the cycles, without messages too.
  crom_ada_add_executable(lockstep_ada ada/lockstep.adb)
  install(PROGRAMS ${lockstep_ada_PROGRAM} DESTINATION lib/${PROJECT_NAME})
  string(APPEND test_languages ":ada")
else()
  message(STATUS "CROM for Ada is not available: the Ada examples are not built")
endif()

if(BUILD_TESTING)
  # The examples are also the test that the languages, and ROS 2, understand each other.
  # They run from the installation: `colcon test` after `colcon build`.
  find_package(ament_cmake_pytest REQUIRED)
  # crom::to_ros / crom::from_ros against the types of rosidl, in one program.
  find_package(ament_cmake_gtest REQUIRED)
  foreach(package sensor_msgs nav_msgs crom_sensor_msgs crom_nav_msgs)
    find_package(${package} REQUIRED)
  endforeach()
  ament_add_gtest(test_ros_convert test/test_ros_convert.cpp)
  target_link_libraries(test_ros_convert crom::crom crom::geometry_msgs crom::sensor_msgs crom::nav_msgs
    crom::example_interfaces ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS}
    ${example_interfaces_TARGETS})
  # Where each program is, told explicitly so that the test does not depend on how the
  # environment is set up. The ROS 2 side is optional: without it that part is skipped.
  get_filename_component(crom_prefix "${crom_DIR}/../../.." ABSOLUTE)
  set(program_dirs "${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}" "${crom_prefix}/lib/crom" "${crom_prefix}/bin")
  foreach(package rmw_zenoh_cpp demo_nodes_cpp tf2_ros)
    find_package(${package} QUIET)
    if(${package}_FOUND)
      get_filename_component(prefix "${${package}_DIR}/../../.." ABSOLUTE)
      list(APPEND program_dirs "${prefix}/lib/${package}")
    endif()
  endforeach()
  list(JOIN program_dirs ":" program_dirs)
  ament_add_pytest_test(test_languages test/test_languages.py TIMEOUT 2400
    ENV "CROM_TEST_PROGRAM_DIRS=${program_dirs}" "CROM_TEST_LANGUAGES=${test_languages}"
    "CROM_TEST_TYPESCRIPT=${test_typescript}")
endif()

ament_package()

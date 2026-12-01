cmake_minimum_required(VERSION 3.21)
project(spectacularAI_unity)

if(MSVC)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} /MP")
else()
  set(CMAKE_CXX_STANDARD 14)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wl,--no-as-needed")
endif()

find_package(depthai REQUIRED)
find_package(spectacularAI_depthaiPlugin REQUIRED)

set(PLUGIN_SRC
  src/replay.cpp
  src/output.cpp
  src/util.cpp
  src/depthai.cpp
  src/mapping.cpp
  src/hand_tracking.cpp
  src/hand_tracker.cpp
  src/frame_dispatcher.cpp
  src/skeleton_tracking.cpp
  src/skeleton_tracker.cpp
)

set(PLUGIN_LIBS
  depthai::core
  spectacularAI::depthaiPlugin)

if(MSVC)
  # Depthai-core needs this and cmake can't find it otherwise
  find_package(usb-1.0 REQUIRED)
  list(APPEND PLUGIN_LIBS usb-1.0)
endif()

add_library(${CMAKE_PROJECT_NAME} SHARED ${PLUGIN_SRC})
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE ${PLUGIN_LIBS})

# enables searching for dynamic libraries from the relative path
if(NOT MSVC)
  set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES
    INSTALL_RPATH "$ORIGIN"
    BUILD_WITH_INSTALL_RPATH TRUE)
endif()

# C++ Replay example
add_executable(main_replay ${PLUGIN_SRC} examples/main_replay.cpp)
target_link_libraries(main_replay PRIVATE ${PLUGIN_LIBS})
target_include_directories(main_replay PRIVATE "include/spectacularAI/unity")

# C++ DepthAI example
add_executable(main_depthai ${PLUGIN_SRC} examples/main_depthai.cpp)
target_link_libraries(main_depthai PRIVATE ${PLUGIN_LIBS})
target_include_directories(main_depthai PRIVATE "include/spectacularAI/unity")

# Native hand-tracking decoder test
add_executable(main_hand_tracking ${PLUGIN_SRC} examples/main_hand_tracking.cpp)
target_link_libraries(main_hand_tracking PRIVATE ${PLUGIN_LIBS})
target_include_directories(main_hand_tracking PRIVATE "include/spectacularAI/unity")

# Frame hand-off between the dispatcher and the trackers
add_executable(main_tracking_frames ${PLUGIN_SRC} examples/main_tracking_frames.cpp)
target_link_libraries(main_tracking_frames PRIVATE ${PLUGIN_LIBS})
target_include_directories(main_tracking_frames PRIVATE "include/spectacularAI/unity")

# Native skeleton-tracking algorithm test
add_executable(main_skeleton_tracking ${PLUGIN_SRC} examples/main_skeleton_tracking.cpp)
target_link_libraries(main_skeleton_tracking PRIVATE ${PLUGIN_LIBS})
target_include_directories(main_skeleton_tracking PRIVATE "include/spectacularAI/unity")

if(MSVC)
  add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_RUNTIME_DLLS:${CMAKE_PROJECT_NAME}> $<TARGET_FILE_DIR:${CMAKE_PROJECT_NAME}>
    COMMAND_EXPAND_LISTS
  )
endif()

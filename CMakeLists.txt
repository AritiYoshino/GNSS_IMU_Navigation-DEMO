cmake_minimum_required(VERSION 3.16)
project(navsim CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(NAVSIM_BUILD_DESKTOP "Build the Qt desktop application" ON)
option(NAVSIM_BUILD_CORE "Build the command-line navigation core" ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Keep generated files and executables outside the source tree. Both desktop
# targets are placed in the same bin directory so navdesk can launch navsim.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
foreach(config Debug Release RelWithDebInfo MinSizeRel)
  string(TOUPPER "${config}" config_upper)
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_${config_upper}
      "${CMAKE_BINARY_DIR}/bin")
endforeach()

if(NAVSIM_BUILD_CORE)
  # Reusable navigation domain library.  It deliberately contains no CLI,
  # JSON configuration, or output-directory policy, so it can be used by a
  # desktop, service, ROS node, or test harness without linking an executable.
  add_library(navcore STATIC
    src/data_io.cpp
    src/align.cpp
    src/ins.cpp
    src/ekf.cpp
    src/engine.cpp
    src/experiment.cpp
    src/output.cpp
  )

  # Application layer adapts process concerns to the domain interfaces.
  add_library(navapp STATIC src/application.cpp)
  add_executable(navsim src/main.cpp)
  target_link_libraries(navapp PUBLIC navcore)
  target_link_libraries(navsim PRIVATE navapp)
endif()

# Native Windows desktop shell. It launches the same C++ computation binary,
# so the desktop UI and command line workflow share one source of truth.
if(WIN32 AND NAVSIM_BUILD_DESKTOP)
  find_package(Qt6 REQUIRED COMPONENTS Core Concurrent Widgets Charts WebEngineWidgets)
  qt_standard_project_setup()

  qt_add_executable(navdesk WIN32
    desktop/main.cpp
    desktop/mainwindow.cpp
    desktop/mainwindow.h
    desktop/cesium_map.html
    desktop/openlayers_map.html
  )
  target_compile_features(navdesk PRIVATE cxx_std_17)
  if(MSVC)
    target_compile_options(navdesk PRIVATE /utf-8)
  endif()
  target_link_libraries(navdesk PRIVATE Qt6::Core Qt6::Concurrent Qt6::Widgets Qt6::Charts Qt6::WebEngineWidgets)
endif()

if(NAVSIM_BUILD_CORE)
  target_include_directories(navcore PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/nlohmann
  )
  target_include_directories(navapp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

  if(MSVC)
    # Source files contain Chinese API documentation; force a stable source
    # encoding so MSVC parsing does not depend on the host code page.
    target_compile_options(navcore PRIVATE /utf-8 /W3 "$<$<CONFIG:Release>:/O2>" "$<$<CONFIG:Debug>:/Od>")
    target_compile_options(navapp PRIVATE /utf-8 /W3)
  else()
    target_compile_options(navcore PRIVATE -O2 -Wall -Wextra -Wpedantic)
    target_compile_options(navapp PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endif()

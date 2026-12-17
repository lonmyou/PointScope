cmake_minimum_required(VERSION 3.22)
project(PCViewer VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Use DT_RPATH instead of DT_RUNPATH so local Qt6/VTK/LASzip locations are inherited by
# transitive dependencies (e.g. libQt6OpenGLWidgets -> libQt6OpenGL) during development.
if(UNIX AND NOT APPLE)
  add_link_options(-Wl,--disable-new-dtags)
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# --- Local dependency prefixes (dev environment + packaged/source bootstrap output) ---
list(APPEND CMAKE_PREFIX_PATH
  "${CMAKE_SOURCE_DIR}/third_party/install/vtk"
  "${CMAKE_SOURCE_DIR}/third_party/install/qt"
  "$ENV{HOME}/Qt/6.8.3/gcc_64"
  "/usr/lib/x86_64-linux-gnu/cmake"
)

find_package(Qt6 6.2 REQUIRED COMPONENTS Core Gui Widgets OpenGLWidgets Svg Test)
find_package(VTK 9.3 REQUIRED COMPONENTS
  CommonCore CommonDataModel CommonExecutionModel CommonMath CommonMisc CommonSystem
  CommonTransforms FiltersCore InteractionStyle InteractionWidgets
  RenderingCore RenderingOpenGL2 RenderingFreeType GUISupportQt
)
find_package(PCL 1.12 REQUIRED COMPONENTS
  common filters features registration segmentation search kdtree octree sample_consensus
)

# --- LASzip (local source build under third_party/install/laszip) ---
find_path(LASZIP_INCLUDE_DIR laszip/laszip_api.h
  HINTS
    "${CMAKE_SOURCE_DIR}/third_party/install/laszip"
    "$ENV{HOME}/.local/pcv-deps/laszip"
  PATH_SUFFIXES include
)
find_library(LASZIP_API_LIBRARY laszip_api
  HINTS
    "${CMAKE_SOURCE_DIR}/third_party/install/laszip"
    "$ENV{HOME}/.local/pcv-deps/laszip"
  PATH_SUFFIXES lib
)
if(NOT LASZIP_INCLUDE_DIR OR NOT LASZIP_API_LIBRARY)
  message(FATAL_ERROR "LASzip not found. Run scripts/bootstrap_deps.sh or set LASZIP_INCLUDE_DIR/LASZIP_API_LIBRARY.")
endif()
add_library(pcv_laszip UNKNOWN IMPORTED)
set_target_properties(pcv_laszip PROPERTIES
  IMPORTED_LOCATION "${LASZIP_API_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${LASZIP_INCLUDE_DIR}"
)

message(STATUS "Qt6: ${Qt6_DIR}")
message(STATUS "VTK: ${VTK_DIR} (${VTK_VERSION})")
message(STATUS "PCL: ${PCL_DIR} (${PCL_VERSION})")
message(STATUS "LASzip: ${LASZIP_API_LIBRARY}")

set(PCV_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/include")
set(PCV_VTK_LIBS
  VTK::CommonCore VTK::CommonDataModel VTK::CommonExecutionModel VTK::CommonMath
  VTK::CommonMisc VTK::CommonSystem VTK::CommonTransforms VTK::FiltersCore
  VTK::InteractionStyle VTK::InteractionWidgets VTK::RenderingCore
  VTK::RenderingOpenGL2 VTK::RenderingFreeType VTK::GUISupportQt
)

# --- Module libraries (sources are globbed so module owners can add files freely) ---
function(pcv_glob_sources out)
  file(GLOB_RECURSE _sources CONFIGURE_DEPENDS ${ARGN})
  list(FILTER _sources EXCLUDE REGEX "/\\.#|/\\.[^/]+$|/\\.[^/]+/")
  set(${out} "${_sources}" PARENT_SCOPE)
endfunction()

# Platform (A0): theme, logging, settings.
pcv_glob_sources(PCV_PLATFORM_SOURCES
  "${CMAKE_SOURCE_DIR}/src/platform/*.cpp" "${CMAKE_SOURCE_DIR}/src/platform/*.h"
  "${CMAKE_SOURCE_DIR}/include/pcv/platform/*.h"
)
set(PCV_PLATFORM_RES "${CMAKE_SOURCE_DIR}/resources/theme/theme.qrc")
if(NOT EXISTS "${PCV_PLATFORM_RES}")
  set(PCV_PLATFORM_RES "")
endif()
add_library(pcv_platform STATIC ${PCV_PLATFORM_SOURCES} ${PCV_PLATFORM_RES})
target_include_directories(pcv_platform PUBLIC "${PCV_INCLUDE_DIR}")
target_link_libraries(pcv_platform PUBLIC Qt6::Core Qt6::Gui Qt6::Widgets Qt6::Svg)

# Core (A1): immutable cloud, layer, document, undo commands.
pcv_glob_sources(PCV_CORE_SOURCES
  "${CMAKE_SOURCE_DIR}/src/core/*.cpp" "${CMAKE_SOURCE_DIR}/src/core/*.h"
  "${CMAKE_SOURCE_DIR}/include/pcv/core/*.h"
)
add_library(pcv_core STATIC ${PCV_CORE_SOURCES})
target_include_directories(pcv_core PUBLIC "${PCV_INCLUDE_DIR}")
target_link_libraries(pcv_core PUBLIC Qt6::Core Qt6::Gui)

# IO (A2): PCD, PLY, CSV/XYZ, LAS/LAZ.
pcv_glob_sources(PCV_IO_SOURCES
  "${CMAKE_SOURCE_DIR}/src/io/*.cpp" "${CMAKE_SOURCE_DIR}/src/io/*.h"
  "${CMAKE_SOURCE_DIR}/include/pcv/io/*.h"
)
add_library(pcv_io STATIC ${PCV_IO_SOURCES})
target_include_directories(pcv_io PUBLIC "${PCV_INCLUDE_DIR}")
target_link_libraries(pcv_io PUBLIC pcv_core PRIVATE pcv_laszip)

# Algorithms (A5): normals/filters/segmentation + registry + worker runner.
# A6 registration sources live in src/algorithms/registration and are excluded here.
file(GLOB_RECURSE PCV_ALGO_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_SOURCE_DIR}/src/algorithms/*.cpp" "${CMAKE_SOURCE_DIR}/src/algorithms/*.h"
  "${CMAKE_SOURCE_DIR}/src/workers/*.cpp" "${CMAKE_SOURCE_DIR}/src/workers/*.h"
  "${CMAKE_SOURCE_DIR}/include/pcv/algorithms/*.h"
)
list(FILTER PCV_ALGO_SOURCES EXCLUDE REGEX "/src/algorithms/registration/")
add_library(pcv_algorithms STATIC ${PCV_ALGO_SOURCES})
target_include_directories(pcv_algorithms
  PUBLIC "${PCV_INCLUDE_DIR}"
  PRIVATE "${PCL_INCLUDE_DIRS}" "/usr/include/eigen3"
)
target_link_libraries(pcv_algorithms
  PUBLIC pcv_core Qt6::Core
  PRIVATE ${PCL_LIBRARIES}
)

# Registration (A6).
pcv_glob_sources(PCV_REG_SOURCES
  "${CMAKE_SOURCE_DIR}/src/algorithms/registration/*.cpp"
  "${CMAKE_SOURCE_DIR}/src/algorithms/registration/*.h"
)
add_library(pcv_registration STATIC ${PCV_REG_SOURCES})
target_include_directories(pcv_registration
  PUBLIC "${PCV_INCLUDE_DIR}"
  PRIVATE "${PCL_INCLUDE_DIRS}" "/usr/include/eigen3"
)
target_link_libraries(pcv_registration
  PUBLIC pcv_algorithms pcv_core Qt6::Core
  PRIVATE ${PCL_LIBRARIES}
)

# Render/viewport (A3).
pcv_glob_sources(PCV_RENDER_SOURCES
  "${CMAKE_SOURCE_DIR}/src/render/*.cpp" "${CMAKE_SOURCE_DIR}/src/render/*.h"
  "${CMAKE_SOURCE_DIR}/include/pcv/render/*.h"
)
add_library(pcv_render STATIC ${PCV_RENDER_SOURCES})
target_include_directories(pcv_render PUBLIC "${PCV_INCLUDE_DIR}")
target_link_libraries(pcv_render
  PUBLIC pcv_core pcv_platform Qt6::Core Qt6::Gui Qt6::Widgets
  PRIVATE Qt6::OpenGLWidgets ${PCV_VTK_LIBS}
)

# UI panels/dialogs/main window (A4). main.cpp is compiled into the executable only.
file(GLOB_RECURSE PCV_UI_SOURCES CONFIGURE_DEPENDS
  "${CMAKE_SOURCE_DIR}/src/app/*.cpp" "${CMAKE_SOURCE_DIR}/src/app/*.h"
  "${CMAKE_SOURCE_DIR}/src/panels/*.cpp" "${CMAKE_SOURCE_DIR}/src/panels/*.h"
  "${CMAKE_SOURCE_DIR}/src/widgets/*.cpp" "${CMAKE_SOURCE_DIR}/src/widgets/*.h"
  "${CMAKE_SOURCE_DIR}/src/dialogs/*.cpp" "${CMAKE_SOURCE_DIR}/src/dialogs/*.h"
)
list(FILTER PCV_UI_SOURCES EXCLUDE REGEX "/src/app/main\\.cpp$")
set(PCV_UI_RES "${CMAKE_SOURCE_DIR}/resources/icons/icons.qrc")
if(NOT EXISTS "${PCV_UI_RES}")
  set(PCV_UI_RES "")
endif()
add_library(pcv_ui STATIC ${PCV_UI_SOURCES} ${PCV_UI_RES})
target_include_directories(pcv_ui PUBLIC "${PCV_INCLUDE_DIR}")
target_link_libraries(pcv_ui
  PUBLIC pcv_core pcv_io pcv_algorithms pcv_registration pcv_render pcv_platform
         Qt6::Widgets Qt6::Svg
)

if(EXISTS "${CMAKE_SOURCE_DIR}/src/app/main.cpp")
  add_executable(PCViewer "${CMAKE_SOURCE_DIR}/src/app/main.cpp")
  target_link_libraries(PCViewer PRIVATE pcv_ui)
  set_target_properties(PCViewer PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
  )
endif()

# --- Tests ---
include(CTest)
function(pcv_add_tests prefix dir)
  if(NOT EXISTS "${dir}")
    return()
  endif()
  file(GLOB _tests CONFIGURE_DEPENDS "${dir}/*.cpp")
  foreach(_test_src ${_tests})
    get_filename_component(_test_name "${_test_src}" NAME_WE)
    add_executable("${prefix}_${_test_name}" "${_test_src}")
    target_include_directories("${prefix}_${_test_name}" PRIVATE
      "${PCV_INCLUDE_DIR}" "${CMAKE_SOURCE_DIR}" "${CMAKE_SOURCE_DIR}/tests"
    )
    target_link_libraries("${prefix}_${_test_name}" PRIVATE ${ARGN} Qt6::Test)
    add_test(NAME "${prefix}.${_test_name}" COMMAND "${prefix}_${_test_name}")
    set_tests_properties("${prefix}.${_test_name}" PROPERTIES
      ENVIRONMENT "QT_QPA_PLATFORM=offscreen;PCV_SOURCE_DIR=${CMAKE_SOURCE_DIR}"
      TIMEOUT 300
    )
  endforeach()
endfunction()

pcv_add_tests(pcv_test_platform "${CMAKE_SOURCE_DIR}/tests/platform" pcv_platform)
pcv_add_tests(pcv_test_core "${CMAKE_SOURCE_DIR}/tests/core" pcv_core)
pcv_add_tests(pcv_test_io "${CMAKE_SOURCE_DIR}/tests/io" pcv_io)
pcv_add_tests(pcv_test_algorithms "${CMAKE_SOURCE_DIR}/tests/algorithms" pcv_algorithms)
pcv_add_tests(pcv_test_registration "${CMAKE_SOURCE_DIR}/tests/registration" pcv_registration)
pcv_add_tests(pcv_test_render "${CMAKE_SOURCE_DIR}/tests/render" pcv_render)
pcv_add_tests(pcv_test_ui "${CMAKE_SOURCE_DIR}/tests/ui" pcv_ui)
pcv_add_tests(pcv_acceptance "${CMAKE_SOURCE_DIR}/tests/acceptance"
  pcv_ui pcv_registration pcv_algorithms pcv_io pcv_render pcv_platform pcv_core)

# Convenience: run every unit/integration/acceptance test with ctest.

cmake_minimum_required(VERSION 3.15)

# Enable Hot Reload for MSVC compilers if supported.
if (POLICY CMP0141)
  cmake_policy(SET CMP0141 NEW)
  set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "$<IF:$<AND:$<C_COMPILER_ID:MSVC>,$<CXX_COMPILER_ID:MSVC>>,$<$<CONFIG:Debug,RelWithDebInfo>:EditAndContinue>,$<$<CONFIG:Debug,RelWithDebInfo>:ProgramDatabase>>")
endif()

project("FirstRobots" LANGUAGES C CXX)

include(FetchContent)

# 1. Locate Python + installed mujoco package
find_package(Python3 COMPONENTS Interpreter REQUIRED)

execute_process(
  COMMAND "${Python3_EXECUTABLE}" -c "import mujoco, pathlib; print(pathlib.Path(mujoco.__file__).parent.as_posix())"
  OUTPUT_VARIABLE MUJOCO_PY_DIR
  OUTPUT_STRIP_TRAILING_WHITESPACE
  RESULT_VARIABLE MUJOCO_FIND_RESULT
)

if (NOT MUJOCO_FIND_RESULT EQUAL 0 OR NOT EXISTS "${MUJOCO_PY_DIR}/mujoco.dll")
  message(FATAL_ERROR "Не знайдено встановлений пакет mujoco (pip install mujoco).")
endif()

message(STATUS "Found MuJoCo package at: ${MUJOCO_PY_DIR}")

# 2. Generate MSVC import library (mujoco.lib) from mujoco.dll
set(MUJOCO_DLL "${MUJOCO_PY_DIR}/mujoco.dll")
set(MUJOCO_DEF "${CMAKE_CURRENT_BINARY_DIR}/mujoco.def")
set(MUJOCO_LIB "${CMAKE_CURRENT_BINARY_DIR}/mujoco.lib")

if (MINGW)
  set(MUJOCO_LIB "${MUJOCO_DLL}")
elseif (MSVC AND NOT EXISTS "${MUJOCO_LIB}")
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/generate_mujoco_def.py" "${MUJOCO_DLL}" "${MUJOCO_DEF}"
    RESULT_VARIABLE DEF_RES
  )
  if (NOT DEF_RES EQUAL 0)
    message(FATAL_ERROR "Failed to generate mujoco.def from ${MUJOCO_DLL}")
  endif()

  execute_process(
    COMMAND "${CMAKE_AR}" /NOLOGO "/DEF:${MUJOCO_DEF}" "/OUT:${MUJOCO_LIB}" /MACHINE:X64
    RESULT_VARIABLE LIB_RES
  )
  if (NOT LIB_RES EQUAL 0)
    message(FATAL_ERROR "Failed to generate mujoco.lib using ${CMAKE_AR}")
  endif()
endif()

# 3. Fetch GLFW for the 3D window + find OpenGL
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
  glfw
  GIT_REPOSITORY https://github.com/glfw/glfw.git
  GIT_TAG 3.4
  GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(glfw)

find_package(OpenGL REQUIRED)

# Fetch Dear ImGui for UI panels
FetchContent_Declare(
  imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.91.8
  GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(imgui)

add_library(imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
target_include_directories(imgui PUBLIC
  ${imgui_SOURCE_DIR}
  ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(imgui PUBLIC glfw OpenGL::GL)

# 4. Build FirstRobots executable
add_executable(FirstRobots
  "FirstRobots.cpp"
  "FirstRobots.h"
  "scene/Scene.cpp"
  "scene/Scene.h"
  "controlle/Drone.cpp"
  "controlle/DroneActions.cpp"
  "include/drone/Drone.h"
  "include/drone/DroneActions.h"
  "include/scene/Camera.h" 
  "controlle/scene/Camera.cpp")
set_property(TARGET FirstRobots PROPERTY CXX_STANDARD 20)
set_property(TARGET FirstRobots PROPERTY CXX_STANDARD_REQUIRED ON)

target_include_directories(FirstRobots PRIVATE
  "${MUJOCO_PY_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_link_libraries(FirstRobots PRIVATE "${MUJOCO_LIB}" glfw OpenGL::GL imgui)
if (MSVC)
  target_compile_options(FirstRobots PRIVATE /utf-8)
endif()

# 5. Copy mujoco.dll and models/ next to FirstRobots.exe after build
add_custom_command(TARGET FirstRobots POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${MUJOCO_DLL}"
    "$<TARGET_FILE_DIR:FirstRobots>/mujoco.dll"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
    "${CMAKE_CURRENT_SOURCE_DIR}/models"
    "$<TARGET_FILE_DIR:FirstRobots>/models"
  COMMENT "Copying mujoco.dll and models/ to output directory"
)

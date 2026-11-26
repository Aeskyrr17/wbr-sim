cmake_minimum_required(VERSION 3.20)
project(wbr_control_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(MUJOCO_ROOT "" CACHE PATH "Directory containing MuJoCo include/ and library")
if(NOT MUJOCO_ROOT)
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  execute_process(COMMAND "${Python3_EXECUTABLE}" -c "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)"
    OUTPUT_VARIABLE MUJOCO_ROOT OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE MUJOCO_IMPORT_RESULT)
  if(NOT MUJOCO_IMPORT_RESULT EQUAL 0)
    message(FATAL_ERROR "MuJoCo not found. Install requirements.txt, or set MUJOCO_ROOT.")
  endif()
  set(MUJOCO_ROOT "${MUJOCO_ROOT}" CACHE PATH "Directory containing MuJoCo include/ and library" FORCE)
endif()
find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h HINTS "${MUJOCO_ROOT}/include" REQUIRED NO_DEFAULT_PATH)
if(WIN32)
  find_library(MUJOCO_LIBRARY NAMES mujoco HINTS "${MUJOCO_ROOT}" "${MUJOCO_ROOT}/lib" NO_DEFAULT_PATH)
  if(NOT MUJOCO_LIBRARY AND EXISTS "${MUJOCO_ROOT}/mujoco.dll" AND MINGW)
    set(MUJOCO_LIBRARY "${MUJOCO_ROOT}/mujoco.dll")
  endif()
else()
  find_library(MUJOCO_LIBRARY NAMES mujoco HINTS "${MUJOCO_ROOT}" "${MUJOCO_ROOT}/lib" NO_DEFAULT_PATH)
  if(NOT MUJOCO_LIBRARY)
    # Python wheels may ship only the versioned shared object.
    file(GLOB MUJOCO_WHEEL_LIBRARIES "${MUJOCO_ROOT}/libmujoco.so.*" "${MUJOCO_ROOT}/libmujoco.*.dylib")
    if(MUJOCO_WHEEL_LIBRARIES)
      list(SORT MUJOCO_WHEEL_LIBRARIES ORDER DESCENDING)
      list(GET MUJOCO_WHEEL_LIBRARIES 0 MUJOCO_LIBRARY)
    endif()
  endif()
endif()
if(NOT MUJOCO_LIBRARY)
  message(FATAL_ERROR "MuJoCo library not found under ${MUJOCO_ROOT}")
endif()

find_package(Threads REQUIRED)
set(WBR_CONTROL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/src/wbr_control")
set(WBR_CONTROL_INCLUDES "${WBR_CONTROL_DIR}/controller/include" "${WBR_CONTROL_DIR}/utils/include")

function(wbr_configure_target target)
  if(MINGW)
    target_link_options(${target} PRIVATE -static -static-libgcc -static-libstdc++)
  endif()
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${target} PRIVATE -Wall -Wextra)
  endif()
endfunction()

add_library(wbr_sim SHARED src/simulation.cpp src/mjcf_parameters.cpp
  src/wbr_control/controller/src/controller.cpp
  src/wbr_control/controller/src/control_thread.cpp
  src/wbr_control/controller/src/odometry.cpp
  src/wbr_control/utils/src/pid.cpp)
target_include_directories(wbr_sim
  PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src"
  PRIVATE "${MUJOCO_INCLUDE_DIR}" ${WBR_CONTROL_INCLUDES})
target_link_libraries(wbr_sim PRIVATE "${MUJOCO_LIBRARY}" Threads::Threads)
target_compile_definitions(wbr_sim PRIVATE WBR_SIM_BUILD)
wbr_configure_target(wbr_sim)

add_executable(wbr_headless src/main.cpp)
target_link_libraries(wbr_headless PRIVATE wbr_sim)
wbr_configure_target(wbr_headless)

if(WIN32 AND EXISTS "${MUJOCO_ROOT}/mujoco.dll")
  add_custom_command(TARGET wbr_sim POST_BUILD COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${MUJOCO_ROOT}/mujoco.dll" "$<TARGET_FILE_DIR:wbr_sim>/mujoco.dll")
endif()

enable_testing()
add_executable(wbr_integration_test tests/integration.cpp)
target_link_libraries(wbr_integration_test PRIVATE wbr_sim)
wbr_configure_target(wbr_integration_test)
add_test(NAME integration COMMAND wbr_integration_test)
set_tests_properties(integration PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")

add_test(NAME headless_spin COMMAND wbr_headless --flat --steps 1500 --spin --require-balance)
set_tests_properties(headless_spin PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  PASS_REGULAR_EXPRESSION "\"yaw_rad\":[1-9]")

add_executable(wbr_firmware_test tests/firmware_equivalence.cpp src/wbr_control/controller/src/odometry.cpp)
target_include_directories(wbr_firmware_test PRIVATE ${WBR_CONTROL_INCLUDES})
wbr_configure_target(wbr_firmware_test)
add_test(NAME firmware_equivalence COMMAND wbr_firmware_test)

add_executable(wbr_mjcf_test tests/mjcf_parameters_test.cpp)
target_include_directories(wbr_mjcf_test PRIVATE "${MUJOCO_INCLUDE_DIR}")
target_link_libraries(wbr_mjcf_test PRIVATE wbr_sim "${MUJOCO_LIBRARY}")
wbr_configure_target(wbr_mjcf_test)
add_test(NAME mjcf_parameters COMMAND wbr_mjcf_test)
set_tests_properties(mjcf_parameters PROPERTIES WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")

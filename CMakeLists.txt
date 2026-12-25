cmake_minimum_required(VERSION 3.16)
project(t1_deploy LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(COMMON_INCLUDE "${REPOSITORY_ROOT}/common/include")

# Reuse dependencies installed on this machine, including from a new checkout.
set(_t1_deps_default "$ENV{T1_DEPS_DIR}")
if(NOT _t1_deps_default)
    set(_t1_deps_default "$ENV{HOME}/.local/share/t1-deploy/${CMAKE_SYSTEM_PROCESSOR}")
endif()
set(T1_DEPS_DIR "${_t1_deps_default}" CACHE PATH "Persistent T1 dependency directory")
list(APPEND CMAKE_PREFIX_PATH "${T1_DEPS_DIR}/realsense")

# Locate ONNX Runtime
set(_t1_ort_default "$ENV{ONNXRUNTIME_ROOT}")
if(NOT _t1_ort_default AND EXISTS "${T1_DEPS_DIR}/onnxruntime/include/onnxruntime_cxx_api.h")
    set(_t1_ort_default "${T1_DEPS_DIR}/onnxruntime")
endif()
set(ONNXRUNTIME_ROOT "${_t1_ort_default}" CACHE PATH "Native CPU ONNX Runtime C/C++ distribution")
if(NOT ONNXRUNTIME_ROOT)
    message(FATAL_ERROR "Set ONNXRUNTIME_ROOT to the ONNX Runtime distribution matching this onboard CPU")
endif()

# Locate booster_robotics_sdk (override with -DBOOSTER_SDK_DIR=...)
set(BOOSTER_SDK_ARCH "${CMAKE_SYSTEM_PROCESSOR}")
if(NOT BOOSTER_SDK_ARCH)
    execute_process(
        COMMAND uname -m
        OUTPUT_VARIABLE BOOSTER_SDK_ARCH
        OUTPUT_STRIP_TRAILING_WHITESPACE)
endif()
if(BOOSTER_SDK_ARCH MATCHES "^(AMD64|amd64)$")
    set(BOOSTER_SDK_ARCH x86_64)
endif()

set(BOOSTER_SDK_DIR "$ENV{BOOSTER_SDK_DIR}" CACHE PATH "Path to booster_robotics_sdk root or install prefix")
set(BOOSTER_SDK_ROOT "")
set(BOOSTER_SDK_INCLUDE "")
set(BOOSTER_SDK_LIBRARY "")
set(_booster_candidates)
if(BOOSTER_SDK_DIR)
    list(APPEND _booster_candidates "${BOOSTER_SDK_DIR}")
endif()
list(APPEND _booster_candidates
    "${REPOSITORY_ROOT}/../booster_robotics_sdk"
    "${T1_DEPS_DIR}/booster-robotics-sdk"
    "/usr/local")
foreach(_cand IN LISTS _booster_candidates)
    if(NOT BOOSTER_SDK_LIBRARY)
        if(EXISTS "${_cand}/include/booster/robot/channel/channel_factory.hpp" AND
           EXISTS "${_cand}/lib/${BOOSTER_SDK_ARCH}/libbooster_robotics_sdk.a")
            set(BOOSTER_SDK_ROOT "${_cand}")
            set(BOOSTER_SDK_INCLUDE "${_cand}/include")
            set(BOOSTER_SDK_LIBRARY "${_cand}/lib/${BOOSTER_SDK_ARCH}/libbooster_robotics_sdk.a")
        elseif(EXISTS "${_cand}/include/booster/robot/channel/channel_factory.hpp" AND
               EXISTS "${_cand}/lib/libbooster_robotics_sdk.a")
            set(BOOSTER_SDK_ROOT "${_cand}")
            set(BOOSTER_SDK_INCLUDE "${_cand}/include")
            set(BOOSTER_SDK_LIBRARY "${_cand}/lib/libbooster_robotics_sdk.a")
        endif()
    endif()
endforeach()
if(NOT BOOSTER_SDK_INCLUDE OR NOT BOOSTER_SDK_LIBRARY)
    message(FATAL_ERROR "booster_robotics_sdk not found. Set -DBOOSTER_SDK_DIR=/path/to/booster_robotics_sdk or install to /usr/local")
endif()
message(STATUS "Using booster_robotics_sdk include: ${BOOSTER_SDK_INCLUDE}")
message(STATUS "Using booster_robotics_sdk library: ${BOOSTER_SDK_LIBRARY}")

find_package(Threads REQUIRED)
find_package(Boost REQUIRED)
find_package(yaml-cpp REQUIRED)
find_path(ORT_INCLUDE onnxruntime_cxx_api.h PATHS "${ONNXRUNTIME_ROOT}/include" NO_DEFAULT_PATH)
find_library(ORT_LIBRARY NAMES onnxruntime libonnxruntime.so.1 PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH)
if(NOT ORT_INCLUDE OR NOT ORT_LIBRARY)
    message(FATAL_ERROR "ONNXRUNTIME_ROOT must contain include/onnxruntime_cxx_api.h and lib/libonnxruntime.so")
endif()

# booster_robotics_sdk static library depends on eProsima FastDDS (fastrtps) and FastCDR.
# Prefer booster_robotics_sdk's third_party and /usr/local before system/ROS2 paths so we
# match the FastCDR v2 ABI used to build libbooster_robotics_sdk.a.
set(_booster_dds_prefixes "${BOOSTER_SDK_ROOT}/third_party" "/usr/local")
set(_booster_dds_lib_dirs
    "${BOOSTER_SDK_ROOT}/third_party/lib/${BOOSTER_SDK_ARCH}"
    "${BOOSTER_SDK_ROOT}/third_party/lib"
    "/usr/local/lib")

find_package(fastcdr CONFIG QUIET PATHS ${_booster_dds_prefixes} NO_DEFAULT_PATH)
find_package(fastrtps CONFIG QUIET PATHS ${_booster_dds_prefixes} NO_DEFAULT_PATH)

if(TARGET fastrtps)
    set(BOOSTER_FASTRTPS_TARGET fastrtps)
else()
    find_library(BOOSTER_FASTRTPS_LIBRARY
        NAMES fastrtps fastdds
        PATHS ${_booster_dds_lib_dirs}
        NO_DEFAULT_PATH)
    if(NOT BOOSTER_FASTRTPS_LIBRARY)
        find_package(fastrtps CONFIG QUIET)
        if(TARGET fastrtps)
            set(BOOSTER_FASTRTPS_TARGET fastrtps)
        else()
            find_library(BOOSTER_FASTRTPS_LIBRARY NAMES fastrtps fastdds)
        endif()
    endif()
    if(NOT BOOSTER_FASTRTPS_TARGET AND BOOSTER_FASTRTPS_LIBRARY)
        set(BOOSTER_FASTRTPS_TARGET "${BOOSTER_FASTRTPS_LIBRARY}")
    endif()
endif()
if(NOT BOOSTER_FASTRTPS_TARGET)
    message(FATAL_ERROR "libfastrtps not found. Install FastDDS (e.g. run booster_robotics_sdk/install.sh).")
endif()

if(TARGET fastcdr)
    set(BOOSTER_FASTCDR_TARGET fastcdr)
else()
    find_library(BOOSTER_FASTCDR_LIBRARY
        NAMES fastcdr
        PATHS ${_booster_dds_lib_dirs}
        NO_DEFAULT_PATH)
    if(NOT BOOSTER_FASTCDR_LIBRARY)
        find_package(fastcdr CONFIG QUIET)
        if(TARGET fastcdr)
            set(BOOSTER_FASTCDR_TARGET fastcdr)
        else()
            find_library(BOOSTER_FASTCDR_LIBRARY NAMES fastcdr)
        endif()
    endif()
    if(NOT BOOSTER_FASTCDR_TARGET AND BOOSTER_FASTCDR_LIBRARY)
        set(BOOSTER_FASTCDR_TARGET "${BOOSTER_FASTCDR_LIBRARY}")
    endif()
endif()
if(NOT BOOSTER_FASTCDR_TARGET)
    message(FATAL_ERROR "libfastcdr not found. Install FastCDR (e.g. run booster_robotics_sdk/install.sh).")
endif()
message(STATUS "Using FastRTPS: ${BOOSTER_FASTRTPS_TARGET}")
message(STATUS "Using FastCDR: ${BOOSTER_FASTCDR_TARGET}")

add_library(booster_sdk INTERFACE)
target_include_directories(booster_sdk INTERFACE "${BOOSTER_SDK_INCLUDE}")
if(EXISTS "${BOOSTER_SDK_ROOT}/third_party/include")
    target_include_directories(booster_sdk INTERFACE "${BOOSTER_SDK_ROOT}/third_party/include")
endif()
target_link_libraries(booster_sdk INTERFACE
    "${BOOSTER_SDK_LIBRARY}"
    ${BOOSTER_FASTRTPS_TARGET}
    ${BOOSTER_FASTCDR_TARGET}
    Threads::Threads
    ${CMAKE_DL_LIBS}
    rt)

# Native camera support is detected automatically. Robot builds require it;
# workstations without the SDK can still run simulation and offline policy checks.
option(T1_REQUIRE_REALSENSE "Fail configuration when native RealSense SDK is missing" OFF)
find_package(realsense2 CONFIG QUIET)
if(T1_REQUIRE_REALSENSE AND NOT realsense2_FOUND)
    message(FATAL_ERROR "Install librealsense2 development files or set realsense2_DIR")
endif()
add_library(t1_depth_camera STATIC apps/realsense/src/t1_depth_camera.cpp)
target_include_directories(t1_depth_camera PUBLIC apps/realsense/include)
target_link_libraries(t1_depth_camera PUBLIC Threads::Threads)
if(realsense2_FOUND)
    target_compile_definitions(t1_depth_camera PRIVATE T1_WITH_REALSENSE)
    if(TARGET realsense2::realsense2)
        target_link_libraries(t1_depth_camera PUBLIC realsense2::realsense2)
    elseif(TARGET realsense2)
        target_link_libraries(t1_depth_camera PUBLIC realsense2)
    else()
        target_include_directories(t1_depth_camera PRIVATE ${realsense2_INCLUDE_DIR})
        target_link_libraries(t1_depth_camera PUBLIC ${realsense2_LIBRARY})
    endif()
else()
    message(STATUS "RealSense SDK not found: simulation/offline only; hardware camera startup will report an error")
endif()
add_executable(t1_camera_check apps/realsense/src/camera_check.cpp)
target_link_libraries(t1_camera_check PRIVATE t1_depth_camera)
set_target_properties(t1_camera_check PROPERTIES INSTALL_RPATH "$ORIGIN/../lib"
    INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS t1_camera_check RUNTIME DESTINATION bin)

add_executable(t1_dwaq
    "${REPOSITORY_ROOT}/apps/dwaq/src/main.cpp"
    "${REPOSITORY_ROOT}/apps/dwaq/src/options.cpp"
    "${REPOSITORY_ROOT}/apps/dwaq/src/controller.cpp")
target_include_directories(t1_dwaq PRIVATE "${REPOSITORY_ROOT}/apps/dwaq/include" "${COMMON_INCLUDE}" "${ORT_INCLUDE}")
target_link_libraries(t1_dwaq PRIVATE booster_sdk Boost::boost yaml-cpp "${ORT_LIBRARY}")
target_compile_definitions(t1_dwaq PRIVATE T1_WITH_POLICY
    T1_POLICY_DEFAULT_CONFIG="${REPOSITORY_ROOT}/apps/dwaq/config/t1_locomotion.json")
set_target_properties(t1_dwaq PROPERTIES
    INSTALL_RPATH "$ORIGIN/../lib"
    INSTALL_RPATH_USE_LINK_PATH TRUE)
if(UNIX AND NOT APPLE)
    target_link_options(t1_dwaq PRIVATE "-Wl,--disable-new-dtags")
endif()
install(TARGETS t1_dwaq RUNTIME DESTINATION bin)

add_executable(t1_monitor_bridge
    "${REPOSITORY_ROOT}/apps/monitor/src/monitor_bridge.cpp")
target_include_directories(t1_monitor_bridge PRIVATE "${COMMON_INCLUDE}")
target_link_libraries(t1_monitor_bridge PRIVATE booster_sdk)
set_target_properties(t1_monitor_bridge PROPERTIES
    INSTALL_RPATH "$ORIGIN/../lib"
    INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS t1_monitor_bridge RUNTIME DESTINATION bin)

install(FILES "${REPOSITORY_ROOT}/fastdds_profile.xml" DESTINATION .)
install(FILES "${REPOSITORY_ROOT}/apps/realsense/realsense_web.py" "${REPOSITORY_ROOT}/apps/realsense/requirements.txt" DESTINATION apps/realsense)
install(FILES "${REPOSITORY_ROOT}/apps/realsense/static/realsense.html" DESTINATION apps/realsense/static)
install(PROGRAMS "${REPOSITORY_ROOT}/apps/realsense/realsense.sh" DESTINATION . RENAME realsense)
install(FILES "${REPOSITORY_ROOT}/apps/dwaq/models/policy.onnx" DESTINATION apps/dwaq/models)
install(FILES "${REPOSITORY_ROOT}/apps/dwaq/config/t1_locomotion.json" DESTINATION apps/dwaq/config)
# Preserve SONAME symlinks and their targets from the selected native ORT release.
install(DIRECTORY "${ONNXRUNTIME_ROOT}/lib/" DESTINATION lib
    FILES_MATCHING PATTERN "libonnxruntime.so*" PATTERN "libonnxruntime_providers_shared.so*")
foreach(notice IN ITEMS LICENSE ThirdPartyNotices.txt Privacy.md VERSION_NUMBER)
    install(FILES "${ONNXRUNTIME_ROOT}/${notice}" DESTINATION licenses/onnxruntime OPTIONAL)
endforeach()
install(PROGRAMS "${REPOSITORY_ROOT}/t1" DESTINATION .)
install(PROGRAMS "${REPOSITORY_ROOT}/apps/monitor/monitor.sh" DESTINATION . RENAME monitor)
install(FILES "${REPOSITORY_ROOT}/apps/python_runtime.py" DESTINATION apps)
install(FILES "${REPOSITORY_ROOT}/apps/monitor/joint_monitor.py" "${REPOSITORY_ROOT}/apps/monitor/csv_recorder.py" "${REPOSITORY_ROOT}/apps/monitor/depth_preview.py" "${REPOSITORY_ROOT}/apps/monitor/depth_recording.py" "${REPOSITORY_ROOT}/apps/monitor/requirements.txt" DESTINATION apps/monitor)
install(FILES "${REPOSITORY_ROOT}/apps/monitor/static/joint_monitor.html" DESTINATION apps/monitor/static)
install(FILES "${REPOSITORY_ROOT}/README.md" "${REPOSITORY_ROOT}/ORIGIN.md" "${REPOSITORY_ROOT}/CHANGELOG.md" DESTINATION .)
install(FILES "${REPOSITORY_ROOT}/docs/HARDWARE.md" DESTINATION docs)
install(FILES "${REPOSITORY_ROOT}/docs/WEB.md" DESTINATION docs)
install(FILES "${REPOSITORY_ROOT}/LICENSE" DESTINATION licenses/project)
configure_file("${REPOSITORY_ROOT}/cmake/BUILD_INFO.in" "${CMAKE_CURRENT_BINARY_DIR}/BUILD_INFO.txt" @ONLY)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/BUILD_INFO.txt" DESTINATION .)
set(CPACK_GENERATOR TGZ)
set(CPACK_PACKAGE_NAME "t1-deploy")
set(CPACK_PACKAGE_VERSION "1.0.0")
set(CPACK_PACKAGE_FILE_NAME "t1-deploy-${CMAKE_SYSTEM_NAME}-${CMAKE_SYSTEM_PROCESSOR}")
include(CPack)

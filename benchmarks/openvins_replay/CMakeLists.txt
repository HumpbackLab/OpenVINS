cmake_minimum_required(VERSION 3.16)
project(openvins_replay_benchmark LANGUAGES CXX)

option(REQUIRE_CROSS_BUILD "Fail unless CMake is cross compiling" OFF)
option(REPLAY_LINK_STATIC "Fully static replay executable" OFF)
option(OPENVINS_FP32_BACKEND "Use FP32 for OpenVINS MSCKF backend matrices" OFF)
option(OPENVINS_DISABLE_ACTIVE_RETRIANGULATION
  "Disable post-update active-track triangulation used by visualization" ON)
if(REQUIRE_CROSS_BUILD AND NOT CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "REQUIRE_CROSS_BUILD=ON, but this is a native build")
endif()

find_package(Eigen3 REQUIRED)
if(REPLAY_LINK_STATIC)
  set(Boost_USE_STATIC_LIBS ON)
  set(Boost_USE_STATIC_RUNTIME ON)
endif()
find_package(Boost REQUIRED COMPONENTS system filesystem thread date_time)
find_package(Ceres 1.14 REQUIRED)
set(OPENVINS_OPENCV_ROOT "" CACHE PATH "Optional OpenCV prefix")
if(REPLAY_LINK_STATIC)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d features2d video
    HINTS "${OPENVINS_OPENCV_ROOT}/lib/cmake/opencv4" NO_DEFAULT_PATH)
else()
  find_path(OpenCV_INCLUDE_DIRS opencv2/opencv.hpp
    HINTS "${OPENVINS_OPENCV_ROOT}/include" PATH_SUFFIXES opencv4 REQUIRED)
  set(_SAVED_SUFFIXES "${CMAKE_FIND_LIBRARY_SUFFIXES}")
  set(CMAKE_FIND_LIBRARY_SUFFIXES ".so")
  foreach(COMPONENT core imgproc imgcodecs calib3d features2d video)
    find_library(OPENCV_${COMPONENT} NAMES opencv_${COMPONENT}
      HINTS "${OPENVINS_OPENCV_ROOT}/lib" "${OPENVINS_OPENCV_ROOT}/lib/${CMAKE_LIBRARY_ARCHITECTURE}" REQUIRED)
    list(APPEND OpenCV_LIBS "${OPENCV_${COMPONENT}}")
  endforeach()
  set(CMAKE_FIND_LIBRARY_SUFFIXES "${_SAVED_SUFFIXES}")
endif()

set(OPENVINS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/open_vins" CACHE PATH "OpenVINS source")
if(NOT EXISTS "${OPENVINS_ROOT}/ov_msckf/src/core/VioManager.cpp")
  message(FATAL_ERROR "OpenVINS missing; expected vendored third_party/open_vins")
endif()

set(OPENVINS_BACKEND_ROOT "${OPENVINS_ROOT}/ov_msckf/src")
if(OPENVINS_FP32_BACKEND)
  # Materialized FP32 sources, not a patch generated from an external dirty tree.
  set(OPENVINS_BACKEND_ROOT "${OPENVINS_ROOT}/fp32")
endif()

# Fail early if a cached/external source points back at the gate-deleted variant.
# This is a smoke guard, not a proof of algorithm equivalence.
foreach(UPDATER UpdaterMSCKF UpdaterSLAM)
  file(READ "${OPENVINS_BACKEND_ROOT}/update/${UPDATER}.cpp" UPDATER_SOURCE)
  if(NOT UPDATER_SOURCE MATCHES "if \\(chi2 > [^\n]*chi2_check\\)")
    message(FATAL_ERROR "${UPDATER}: expected upstream chi-square rejection gate")
  endif()
endforeach()

file(GLOB_RECURSE OV_CORE_SOURCES CONFIGURE_DEPENDS "${OPENVINS_ROOT}/ov_core/src/*.cpp")
list(FILTER OV_CORE_SOURCES EXCLUDE REGEX "/test_[^/]*\\.cpp$")
file(GLOB_RECURSE OV_INIT_SOURCES CONFIGURE_DEPENDS "${OPENVINS_ROOT}/ov_init/src/*.cpp")
list(FILTER OV_INIT_SOURCES EXCLUDE REGEX "/test_[^/]*\\.cpp$")
set(OV_MSCKF_SOURCES
  "${OPENVINS_BACKEND_ROOT}/state/State.cpp"
  "${OPENVINS_BACKEND_ROOT}/state/StateHelper.cpp"
  "${OPENVINS_BACKEND_ROOT}/state/Propagator.cpp"
  "${OPENVINS_ROOT}/ov_msckf/src/core/VioManager.cpp"
  "${OPENVINS_ROOT}/ov_msckf/src/core/VioManagerHelper.cpp"
  "${OPENVINS_BACKEND_ROOT}/update/UpdaterHelper.cpp"
  "${OPENVINS_BACKEND_ROOT}/update/UpdaterMSCKF.cpp"
  "${OPENVINS_BACKEND_ROOT}/update/UpdaterSLAM.cpp"
  "${OPENVINS_BACKEND_ROOT}/update/UpdaterZeroVelocity.cpp")

add_library(openvins_full_native STATIC ${OV_CORE_SOURCES} ${OV_INIT_SOURCES} ${OV_MSCKF_SOURCES})
target_compile_features(openvins_full_native PUBLIC cxx_std_17)
target_compile_definitions(openvins_full_native PUBLIC ROS_AVAILABLE=0 ENABLE_ARUCO_TAGS=0)
if(OPENVINS_DISABLE_ACTIVE_RETRIANGULATION)
  target_compile_definitions(openvins_full_native PUBLIC
    OPENVINS_DISABLE_ACTIVE_RETRIANGULATION=1
    OPENVINS_ACTIVE_RETRIANGULATION=0)
else()
  target_compile_definitions(openvins_full_native PUBLIC OPENVINS_ACTIVE_RETRIANGULATION=1)
endif()
target_compile_options(openvins_full_native PRIVATE -O3 -fomit-frame-pointer)
if(OPENVINS_FP32_BACKEND)
  target_compile_options(openvins_full_native PUBLIC
    -include "${CMAKE_CURRENT_SOURCE_DIR}/../replay_common/openvins_fp32_eigen.h")
  target_compile_definitions(openvins_full_native PUBLIC OPENVINS_BACKEND_PRECISION="fp32")
else()
  target_compile_definitions(openvins_full_native PUBLIC OPENVINS_BACKEND_PRECISION="fp64")
endif()
target_include_directories(openvins_full_native PUBLIC
  "${OPENVINS_BACKEND_ROOT}"
  "${OPENVINS_ROOT}/ov_core/src" "${OPENVINS_ROOT}/ov_init/src"
  "${OPENVINS_ROOT}/ov_msckf/src" ${CERES_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(openvins_full_native PUBLIC Eigen3::Eigen ${Boost_LIBRARIES} ${CERES_LIBRARIES} ${OpenCV_LIBS})

add_executable(openvins_replay_benchmark
  openvins_replay_benchmark.cpp ../replay_common/euroc_dataset.cpp)
target_compile_features(openvins_replay_benchmark PRIVATE cxx_std_17)
target_compile_options(openvins_replay_benchmark PRIVATE -O3 -Wall -Wextra -Wpedantic)
target_include_directories(openvins_replay_benchmark PRIVATE ../replay_common)
target_link_libraries(openvins_replay_benchmark PRIVATE openvins_full_native)

set(RUNTIME_CONFIG "${CMAKE_CURRENT_BINARY_DIR}/share/openvins/euroc_mav")
file(MAKE_DIRECTORY "${RUNTIME_CONFIG}")
foreach(FILE estimator_config.yaml kalibr_imu_chain.yaml kalibr_imucam_chain.yaml)
  configure_file("${OPENVINS_ROOT}/config/euroc_mav/${FILE}" "${RUNTIME_CONFIG}/${FILE}" COPYONLY)
endforeach()
target_compile_definitions(openvins_replay_benchmark PRIVATE OPENVINS_CONFIG_DIR="${RUNTIME_CONFIG}")
install(TARGETS openvins_replay_benchmark RUNTIME DESTINATION bin)
install(DIRECTORY "${RUNTIME_CONFIG}/" DESTINATION share/openvins/euroc_mav)

enable_testing()
add_executable(openvins_imu_feed_test test_imu_feed.cpp)
target_compile_features(openvins_imu_feed_test PRIVATE cxx_std_17)
if(REPLAY_LINK_STATIC)
  target_link_options(openvins_imu_feed_test PRIVATE -static)
endif()
add_test(NAME openvins_imu_feed COMMAND openvins_imu_feed_test)

# Nano algorithms are compiled directly, including for host replay. Only
# the separate musl worker requires the vendor SDK or MPP libraries.
get_filename_component(NANO "${CMAKE_CURRENT_SOURCE_DIR}/../../nano" ABSOLUTE)
target_include_directories(openvins_full_native PUBLIC "${NANO}")
target_sources(openvins_full_native PRIVATE "${NANO}/ive-frontend.cpp")
set(RUNNER openvins_mono)
if(OPENVINS_FP32_BACKEND)
  target_compile_definitions(openvins_full_native PUBLIC OPENVINS_FP32_BACKEND=1)
  set(RUNNER openvins_mono_fp32)
endif()
if(REPLAY_LINK_STATIC)
  target_link_options(openvins_full_native INTERFACE -static -fopenmp)
endif()

if(OPENVINS_LIVE)
  if(NOT EXISTS "${TIDE_CAM_DIR}/recording/cv610/live-imu.h")
    message(FATAL_ERROR "TIDE_CAM_DIR must point to tide_cam with recording/cv610/live-imu.h")
  endif()
  find_path(OPENVINS_ZLIB_INCLUDE zlib.h HINTS "${OPENVINS_OPENCV_ROOT}/include" NO_DEFAULT_PATH)
  if(NOT EXISTS "${OPENVINS_ZLIB_INCLUDE}/zlib.h")
    message(FATAL_ERROR "Pass -DOPENVINS_ZLIB_INCLUDE=... with the target zlib headers")
  endif()
  add_executable(${RUNNER}_live "${NANO}/live.cpp")
  target_include_directories(${RUNNER}_live PRIVATE "${TIDE_CAM_DIR}/recording/cv610" "${OPENVINS_ZLIB_INCLUDE}")
  target_link_libraries(${RUNNER}_live PRIVATE openvins_full_native)
  install(TARGETS ${RUNNER}_live RUNTIME DESTINATION bin)
endif()

if(OPENVINS_NPU)
  # Only the NPU variant overrides descriptor extraction and GaussianBlur.
  add_executable(${RUNNER}_npu openvins_replay_benchmark.cpp ../replay_common/euroc_dataset.cpp
    "${NANO}/npu-gaussian.cpp" "${OPENVINS_ROOT}/ov_core/src/track/TrackDescriptor.cpp")
  target_include_directories(${RUNNER}_npu PRIVATE ../replay_common)
  target_compile_definitions(${RUNNER}_npu PRIVATE OPENVINS_NPU_GAUSSIAN=1 OPENVINS_CONFIG_DIR="${RUNTIME_CONFIG}")
  target_link_libraries(${RUNNER}_npu PRIVATE openvins_full_native)
  target_link_options(${RUNNER}_npu PRIVATE "-Wl,--wrap=_ZN2cv12GaussianBlurERKNS_11_InputArrayERKNS_12_OutputArrayENS_5Size_IiEEddi")
  install(TARGETS ${RUNNER}_npu RUNTIME DESTINATION bin)
endif()

# SPDX-License-Identifier: GPL-3.0-or-later
cmake_minimum_required(VERSION 3.13)
project(openvins_camera_worker LANGUAGES C)

add_subdirectory("${TIDE_CAM_DIR}" tide_cam)
set(ive_lib "${TIDE_CAM_SDK_ROOT}/soc/libs/musl/libss_mpi_ive.so")
target_compile_definitions(tide_cam PRIVATE TIDE_CAM_CV610_IVE)
target_link_libraries(tide_cam PUBLIC "${ive_lib}")
install(FILES "${ive_lib}" DESTINATION lib/tidesense-nano)

add_executable(openvins-camera-worker ../live-camera-worker.c ../ive-lk-service.c)
target_include_directories(openvins-camera-worker SYSTEM PRIVATE
    "${TIDE_CAM_SDK_ROOT}/soc/include" "${TIDE_CAM_SDK_ROOT}/soc/config/gcc")
target_link_libraries(openvins-camera-worker PRIVATE tide_cam::tide_cam pthread)
target_compile_options(openvins-camera-worker PRIVATE -Wall -Wextra -Werror)
set_target_properties(openvins-camera-worker PROPERTIES INSTALL_RPATH "\$ORIGIN/../lib/tidesense-nano")
install(TARGETS openvins-camera-worker RUNTIME DESTINATION bin)

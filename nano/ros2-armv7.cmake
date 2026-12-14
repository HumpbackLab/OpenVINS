# SPDX-License-Identifier: GPL-3.0-or-later
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR armv7l)
set(CMAKE_C_COMPILER arm-linux-gnueabihf-gcc)
set(CMAKE_CXX_COMPILER arm-linux-gnueabihf-g++)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-a7 -mfpu=neon-vfpv4 -mfloat-abi=hard")
set(CMAKE_CXX_FLAGS_INIT "${CMAKE_C_FLAGS_INIT}")
set(CMAKE_FIND_ROOT_PATH /usr/arm-linux-gnueabihf)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
# Host IDL generators and target runtime CMake packages are both needed.
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
foreach(pkg rosidl_generator_py rosidl_generator_rs rosidl_generator_type_description
    rosidl_typesupport_fastrtps_c rosidl_typesupport_fastrtps_cpp)
  set(CMAKE_DISABLE_FIND_PACKAGE_${pkg} TRUE CACHE BOOL "Excluded from the Cyclone DDS target" FORCE)
endforeach()

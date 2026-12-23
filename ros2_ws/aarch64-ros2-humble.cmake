# Cross-compile ROS 2 Humble C++ packages for Raspberry Pi (linux/arm64).
# Compiler runs on WSL or Linux; headers and libraries come from the ARM image sysroot.

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# Use the WSL or Linux cross compilers, not the ARM compilers inside the sysroot.
set(CMAKE_C_COMPILER /usr/bin/aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER /usr/bin/aarch64-linux-gnu-g++)
set(CMAKE_MAKE_PROGRAM /usr/bin/make)
set(Python3_EXECUTABLE /usr/bin/python3)
set(PYTHON_EXECUTABLE /usr/bin/python3)
set(CMAKE_AR /usr/bin/aarch64-linux-gnu-ar)
set(CMAKE_RANLIB /usr/bin/aarch64-linux-gnu-ranlib)
set(CMAKE_STRIP /usr/bin/aarch64-linux-gnu-strip)

if(NOT DEFINED SYSROOT_DIR)
  set(SYSROOT_DIR "$ENV{HOME}/sysroot_ros2")
endif()

set(CMAKE_SYSROOT "${SYSROOT_DIR}")
set(CMAKE_FIND_ROOT_PATH
  "${SYSROOT_DIR}"
  "${SYSROOT_DIR}/opt/ros/humble"
  "${SYSROOT_DIR}/usr"
)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

list(APPEND CMAKE_PREFIX_PATH
  "${SYSROOT_DIR}/opt/ros/humble"
  "${SYSROOT_DIR}/usr"
)

set(ENV{PKG_CONFIG_SYSROOT_DIR} "${SYSROOT_DIR}")
set(ENV{PKG_CONFIG_LIBDIR}
  "${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu/pkgconfig:${SYSROOT_DIR}/usr/share/pkgconfig:${SYSROOT_DIR}/opt/ros/humble/lib/pkgconfig"
)

# Keep the Pi image ABI: link against sysroot glibc/libstdc++.
set(_sysroot_lib_dirs
  "-L${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu -L${SYSROOT_DIR}/usr/lib -L${SYSROOT_DIR}/opt/ros/humble/lib"
)
# Ubuntu 24.04 cross libstdc++ needs newer glibc than the 22.04 sysroot.
# Link the sysroot libstdc++ instead.
set(_sysroot_libstdcxx "${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu/libstdc++.so.6")
set(_sysroot_rpath_link
  "-Wl,-rpath-link,${SYSROOT_DIR}/opt/ros/humble/lib -Wl,-rpath-link,${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu"
)
set(CMAKE_EXE_LINKER_FLAGS_INIT
  "--sysroot=${SYSROOT_DIR} ${_sysroot_lib_dirs} ${_sysroot_rpath_link} -nostdlib++"
)
set(CMAKE_SHARED_LINKER_FLAGS_INIT
  "--sysroot=${SYSROOT_DIR} ${_sysroot_lib_dirs} ${_sysroot_rpath_link} -nostdlib++"
)
# Link sysroot libstdc++ at the end so --as-needed does not drop it.
set(CMAKE_CXX_STANDARD_LIBRARIES "${_sysroot_libstdcxx} -lm")
set(CMAKE_LIBRARY_PATH
  "${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu"
  "${SYSROOT_DIR}/opt/ros/humble/lib"
)
# Makefile dependency scanning otherwise looks for ARM libs under the WSL or Linux host.
set(CMAKE_LINK_DEPENDS_USE_LINKER FALSE)

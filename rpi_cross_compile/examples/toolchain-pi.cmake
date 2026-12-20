# Cross toolchain for the Pi Zero 2W on 64-bit Raspberry Pi OS.
# Usage from this directory, on WSL or Linux:
#   cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=toolchain-pi.cmake
#   cmake --build build

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

if(NOT PI_SYSROOT)
  set(PI_SYSROOT "$ENV{HOME}/rpi-sysroot" CACHE PATH "Raspberry Pi sysroot")
endif()
if(NOT EXISTS "${PI_SYSROOT}/usr/include")
  message(FATAL_ERROR "Sysroot not found at ${PI_SYSROOT}. Run sync-sysroot.sh first.")
endif()

set(CMAKE_SYSROOT "${PI_SYSROOT}")
# FORCE replaces a failed configure that cached "compiler not found".
set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc CACHE FILEPATH "Pi C compiler" FORCE)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++ CACHE FILEPATH "Pi C++ compiler" FORCE)
set(CMAKE_CXX_FLAGS_INIT "-mcpu=cortex-a53")
set(CMAKE_C_FLAGS_INIT "-mcpu=cortex-a53")

set(CMAKE_FIND_ROOT_PATH "${CMAKE_SYSROOT}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# Do not try to link a test program while probing the compiler.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

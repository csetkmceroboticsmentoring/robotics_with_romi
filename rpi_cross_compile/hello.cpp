// Cross-compile for 64-bit Raspberry Pi OS from WSL or Linux.
// The sysroot is ~/rpi-sysroot from sync-sysroot.sh. aarch64-linux-gnu-g++ is
// already installed.
//
//   cd ~/robotics_with_romi/rpi_cross_compile
//   aarch64-linux-gnu-g++ --sysroot="$HOME/rpi-sysroot" -mcpu=cortex-a53 -O2 \
//     -o hello hello.cpp
//   scp hello pi@<PI_HOST>:
//   ssh pi@<PI_HOST> ./hello
//
// On the Pi: "hello from <hostname> (aarch64)" and "pointer size 8".

#include <iostream>
#include <sys/utsname.h>

int main() {
    utsname info{};
    uname(&info);
    std::cout << "hello from " << info.nodename
              << " (" << info.machine << ")\n";
    std::cout << "pointer size " << sizeof(void*) << "\n";
    return 0;
}

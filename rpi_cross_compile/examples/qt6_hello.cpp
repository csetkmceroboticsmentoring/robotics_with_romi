// Console Qt 6 example for 64-bit Raspberry Pi OS.
// Cross-compile from WSL or Linux after qt6-base-dev is installed on the Pi
// and sync-sysroot.sh has copied the headers and libraries.
//
//   ssh pi@<PI_HOST> 'sudo apt install qt6-base-dev'
//   PI=pi@<PI_HOST> ~/robotics_with_romi/rpi_cross_compile/sync-sysroot.sh
//   cd ~/robotics_with_romi/rpi_cross_compile/examples
//   cmake -S . -B build
//   cmake --build build
//   scp build/qt6_hello pi@<PI_HOST>:
//   ssh pi@<PI_HOST> ./qt6_hello
//
// On the Pi: "qt 6.8.2 on <hostname> (arm64)".

#include <QString>
#include <QSysInfo>
#include <QTextStream>
#include <QtGlobal>

int main() {
    QTextStream out(stdout);
    out << "qt " << QT_VERSION_STR
        << " on " << QSysInfo::machineHostName()
        << " (" << QSysInfo::currentCpuArchitecture() << ")\n";
    return 0;
}

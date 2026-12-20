// Single-file Qt 6 Widgets example for 64-bit Raspberry Pi OS.
// Cross-compile from WSL or Linux after qt6-base-dev is installed on the Pi
// and sync-sysroot.sh has copied the headers and libraries.
//
//   cd ~/robotics_with_romi/rpi_cross_compile/examples
//   cmake -S . -B build
//   cmake --build build
//   scp build/qt6_gui pi@<PI_HOST>:
//   ssh -Y pi@<PI_HOST> ./qt6_gui
//
// If the Pi has no display, -Y forwards X11 so the window opens on the host.

#include <QApplication>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>

int main(int argc, char *argv[]) {
    QApplication app(argc, argv);

    QWidget window;
    window.setWindowTitle("Qt 6 on Raspberry Pi");

    auto *layout = new QVBoxLayout(&window);
    auto *label = new QLabel("Hello from a cross-compiled Qt 6 GUI");
    auto *button = new QPushButton("Close");
    layout->addWidget(label);
    layout->addWidget(button);

    QObject::connect(button, &QPushButton::clicked, &app, &QApplication::quit);

    window.resize(360, 160);
    window.show();
    return app.exec();
}

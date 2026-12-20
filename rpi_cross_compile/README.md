# Cross-compile for Raspberry Pi on WSL or Linux

These steps target a Raspberry Pi running **64-bit Raspberry Pi OS** (`aarch64`). That includes Zero 2W, Pi 4, and Pi 5. The compiler is `aarch64-linux-gnu`. Set `PI` to the board login before running the scripts:

```bash
export PI=pi@<PI_HOST>
```

Replace `<PI_HOST>` with the Pi host name or IP address.

Example: `PI=prems@zero2w`

Libraries are copied from the target Pi into `~/rpi-sysroot`, and the compiler links against that tree. The sysroot has to come from the Pi you are building for, because glibc and other libraries follow that OS image. Build on WSL or Linux.

## Why cross-compile

The build runs on the WSL or Linux host. The finished binary still matches the Pi.

- **Faster compiles.** The host CPU and memory are much stronger than a Pi, especially a Zero 2W.
- **Fewer out-of-memory failures.** A native C++ or Qt build on a 512 MB Zero 2W can run out of RAM. The host does that work instead.
- **The Pi stays free.** The board can keep running the robot or other programs while the host builds the next binary.
- **The binary still matches the Pi.** `--sysroot` and `~/rpi-sysroot` link against the same glibc and libraries that are installed on that Pi OS image.
- **The Pi needs less software.** After the sysroot is copied, the board only needs the runtime libraries to run the program. The compiler, CMake, and headers can stay on the host.
- **One host can build for the board.** Edit and compile on WSL or Linux, then copy the binary over with `scp`.
- **Source stays off the Pi.** Only the finished binary is copied to the board. Each developer can build on their own host and deploy the same way, which keeps team work simpler.
- **Rebuilds stay cheap.** After the first sysroot sync, `rsync` copies only changed headers and libraries.

The project directory on this PC is:

```text
~/robotics_with_romi/rpi_cross_compile
```

## Layout

```text
rpi_cross_compile/
  README.md
  hello.cpp
  sync-sysroot.sh
  examples/
    README.md
    CMakeLists.txt
    toolchain-pi.cmake
    qt6_hello.cpp
    qt6_gui.cpp
```

## Install the cross compiler

On WSL or Linux (Debian/Ubuntu):

```bash
sudo apt update
sudo apt install build-essential cmake gcc-aarch64-linux-gnu g++-aarch64-linux-gnu python3
```

`gcc-aarch64-linux-gnu` is the C compiler (`aarch64-linux-gnu-gcc`). `g++-aarch64-linux-gnu` is the C++ compiler (`aarch64-linux-gnu-g++`) and depends on the C package. `build-essential` supplies `make`. `cmake` is used by the Qt examples. `python3` rewrites absolute sysroot symlinks in `sync-sysroot.sh`. Check both compilers:

```bash
aarch64-linux-gnu-gcc --version
aarch64-linux-gnu-g++ --version
```

## Install and set up rsync

The copy runs over SSH. Install the client tools on the build machine:

```bash
sudo apt install rsync openssh-client
```

On the Pi, SSH has to be enabled (Raspberry Pi Imager option, or `sudo raspi-config` → Interface Options → SSH). Then install rsync there:

```bash
ssh "$PI"
sudo apt update
sudo apt install rsync
```

`sync-sysroot.sh` also installs rsync on the Pi if it is missing. That step uses `sudo` on the Pi, which asks for a password. Confirm the host name resolves, then pull headers and libraries into `~/rpi-sysroot`:

```bash
cd ~/robotics_with_romi/rpi_cross_compile
PI=pi@<PI_HOST> ./sync-sysroot.sh
```

The script asks for the Pi SSH password once, then copies `/usr/include`, `/usr/lib`, and pkg-config files. It keeps the tree on the Linux filesystem (`~/rpi-sysroot`) so the Pi's symlinks stay intact. `/lib` on current Pi OS is a link to `usr/lib`; the script recreates that link in the sysroot.

A few root-only files, such as CUPS backends, are skipped. The script continues, and those files are not needed for linking. Run the same command again after you install or remove libraries on the Pi.

`SYSROOT` can be overridden:

```bash
PI=pi@<PI_HOST> SYSROOT=$HOME/rpi-sysroot ./sync-sysroot.sh
```

## Build hello.cpp

From the project directory:

```bash
cd ~/robotics_with_romi/rpi_cross_compile
aarch64-linux-gnu-g++ --sysroot="$HOME/rpi-sysroot" -mcpu=cortex-a53 -O2 \
  -o hello hello.cpp
```

`--sysroot` links against the libraries copied from the Pi. `-mcpu=cortex-a53` schedules for the Zero 2W Cortex-A53. That binary also runs on a Pi 4 or Pi 5.

Copy it to the Pi and run it:

```bash
scp ~/robotics_with_romi/rpi_cross_compile/hello "$PI":
ssh "$PI" ./hello
```

Expected output:

```text
hello from <hostname> (aarch64)
pointer size 8
```

`pointer size 8` means the binary is 64-bit.

## Build the Qt 6 examples

The Qt examples live in [`examples/`](examples/). That folder's README shows how to cross-compile `qt6_hello` and `qt6_gui` on WSL or Linux, copy them to the Pi, and run them there.

```bash
ssh "$PI" 'sudo apt install qt6-base-dev'
cd ~/robotics_with_romi/rpi_cross_compile
PI=pi@<PI_HOST> ./sync-sysroot.sh

cd examples
rm -rf build
cmake -S . -B build
cmake --build build
scp build/qt6_hello build/qt6_gui "$PI":~/
```

# Raspberry Pi cross-compile examples

Qt 6 examples for 64-bit Raspberry Pi OS. Build them on a WSL or Linux host with `aarch64-linux-gnu-g++`, then copy the binaries to the Pi and run them there.

The host compiler links against `~/rpi-sysroot`, which `../sync-sysroot.sh` copies from the target Pi. The Pi only needs the matching runtime libraries.

## Examples

| Binary | Source | What it does |
|---|---|---|
| `qt6_hello` | `qt6_hello.cpp` | Prints the Qt version, host name, and CPU architecture |
| `qt6_gui` | `qt6_gui.cpp` | Single-file Widgets window with a label and a Close button |

## File structure

```text
examples/
  README.md
  CMakeLists.txt
  toolchain-pi.cmake    aarch64 compiler, sysroot, and -mcpu=cortex-a53
  qt6_hello.cpp         Console Qt Core example
  qt6_gui.cpp           Single-file Qt Widgets example
```

## Prerequisites

On the WSL or Linux host:

- `aarch64-linux-gnu-g++`, `cmake`, and `python3`
- Sysroot at `~/rpi-sysroot` from `../sync-sysroot.sh`

On the Pi:

```bash
sudo apt install qt6-base-dev
```

Then refresh the sysroot so the Qt headers and libraries are on the host:

```bash
cd ~/robotics_with_romi/rpi_cross_compile
PI=pi@<PI_HOST> ./sync-sysroot.sh
```

`qt6-base-dev` is needed on the Pi for the headers. After the sysroot is synced, the Pi only needs the Qt runtime packages to run the binaries. Those runtime libraries are already present when `qt6-base-dev` is installed.

## Build

Cross-compile on the host:

```bash
cd ~/robotics_with_romi/rpi_cross_compile/examples
rm -rf build
cmake -S . -B build
cmake --build build
```

`CMakeLists.txt` loads `toolchain-pi.cmake`. That file selects `aarch64-linux-gnu-g++`, `~/rpi-sysroot`, and `-mcpu=cortex-a53`.

The binaries are written to:

```text
rpi_cross_compile/examples/build/qt6_hello
rpi_cross_compile/examples/build/qt6_gui
```

Confirm they are 64-bit ARM executables:

```bash
file build/qt6_hello build/qt6_gui
```

Each file should report `ARM aarch64`.

If a previous configure in `build/` failed, remove that directory before running `cmake` again.

## Deploy

Copy the binaries to the Pi:

```bash
scp build/qt6_hello build/qt6_gui pi@<PI_HOST>:~/
```

Replace `pi@<PI_HOST>` with the Pi user and host name or IP address.

## Run

Run the console example from the host:

```bash
ssh pi@<PI_HOST> ./qt6_hello
```

Expected output:

```text
qt 6.8.2 on <hostname> (arm64)
```

Qt reports this CPU as `arm64`. The version string matches the Qt installed on the Pi.

Run the GUI example from the host with X11 forwarding. If the Pi has no display, the window opens on the WSL or Linux host:

```bash
ssh -Y pi@<PI_HOST> ./qt6_gui
```

`-Y` enables trusted X11 forwarding. A window titled `Qt 6 on Raspberry Pi` opens on the host. Close it with the button or the window close control.

## Notes

- Build on the host. A native Qt build on a Raspberry Pi is slow. A Zero 2W also has only 512 MB of RAM, so those builds can run out of memory.
- The sysroot must come from the same Pi OS image that will run the binary.
- Re-run `PI=pi@<PI_HOST> ../sync-sysroot.sh` after installing or removing libraries on the Pi.
- `-mcpu=cortex-a53` matches the Zero 2W. The same binary also runs on a Pi 4 or Pi 5.
- If the Pi has no display, run `qt6_gui` with `ssh -Y` so the window opens on the host.

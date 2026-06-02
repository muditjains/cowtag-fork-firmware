# Local Build + Flash Guide (XIAO nRF54L15)

This guide explains your exact command sequence and what each command does.

## 1) Go to the app folder

```bash
cd /opt/nordic/ncs/v3.2.4/zephyr/samples/basic/blinky
```

- `cd`: changes terminal directory.
- You move into this sample project so `west` uses this app's `CMakeLists.txt`, `prj.conf`, overlays, and `src/main.c`.

## 2) Load Zephyr environment helpers

```bash
source /opt/nordic/ncs/v3.2.4/zephyr/zephyr-env.sh
```

- `source`: runs the script in your current shell session.
- `zephyr-env.sh`: sets Zephyr-related environment variables and helper paths expected by build tools.

## 3) Put NCS toolchain binaries first in PATH

```bash
export PATH=/opt/nordic/ncs/toolchains/185bb0e3b6/bin:$PATH
```

- `export`: sets environment variables for this shell session.
- `PATH=...:$PATH`: prepends Nordic toolchain binaries so `west`, `cmake`, `ninja`, `python`, etc. resolve to the intended versions.

## 4) Tell Zephyr where SDK is installed

```bash
export ZEPHYR_SDK_INSTALL_DIR=/opt/nordic/ncs/toolchains/185bb0e3b6/opt/zephyr-sdk
```

- Points build system to Zephyr SDK (compiler, linker, host tools).

## 5) Sanity-check active tools

```bash
which west
python3 --version
```

- `which west`: confirms which `west` binary will run.
- `python3 --version`: confirms Python version used in this shell.
- For NCS v3.2.4, use Python 3.10+ (3.12 from toolchain is fine).

## 6) Build (clean/pristine)

```bash
west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build -p always
```

Meaning of each part:

- `west build`: run Zephyr/NCS configure + compile.
- `-b xiao_nrf54l15/nrf54l15/cpuapp`: target board and SoC core.
- `-d build`: use `build/` directory for outputs.
- `-p always`: always make build directory pristine first (full clean reconfigure).

Output artifacts include:

- `build/zephyr/zephyr.elf`
- `build/zephyr/zephyr.hex`

## 7) Flash to board

```bash
west flash -d build --runner openocd --serial 8C5553CA
```

Meaning of each part:

- `west flash`: program firmware to the connected device.
- `-d build`: flash from this build directory.
- `--runner openocd`: use OpenOCD backend for programming/debug transport.
- `--serial 8C5553CA`: choose a specific debugger/programmer by serial number.

Important:

- Do **not** include a trailing comma in serial (use `8C5553CA`, not `8C5553CA,`).

## Full one-shot sequence

```bash
cd /opt/nordic/ncs/v3.2.4/zephyr/samples/basic/blinky
source /opt/nordic/ncs/v3.2.4/zephyr/zephyr-env.sh
export PATH=/opt/nordic/ncs/toolchains/185bb0e3b6/bin:$PATH
export ZEPHYR_SDK_INSTALL_DIR=/opt/nordic/ncs/toolchains/185bb0e3b6/opt/zephyr-sdk
which west
python3 --version
west build -b xiao_nrf54l15/nrf54l15/cpuapp -d build -p always
west flash -d build --runner openocd --serial 8C5553CA
```


## For Screen
screen /dev/cu.usbmodem07AD3A9E3 115200
screen /dev/cu.usbmodem746E617A3 115200



usbmodem07AD3A9E3 - Mudit Board
usbmodem746E617A3 - Richards Board on the orange cowtag

## Quick troubleshooting

- `TypeError ... unsupported operand type(s) for |` in west scripts:
  - wrong Python (too old). Re-run env setup above and verify `python3 --version`.
- `Could NOT find Python3 ... required at least 3.10`:
  - PATH/environment not pointing to NCS toolchain Python.
- `FATAL ERROR ... openocd ... DP initialisation failed`:
  - board/debugger connection issue (USB cable/port/board power/debug probe).
- `ninja: error: loading 'build.ninja'`:
  - build folder missing; run `west build ...` first.

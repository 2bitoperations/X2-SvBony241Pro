# X2 Power Control Driver — SVBony SV241 Pro USB Power Hub

TheSkyX Professional Edition plugin that exposes the SVBony SV241 Pro as a
**Power Control Box** device. It talks to the hub over its USB serial port and
needs no other software.

---

## What This Driver Does

- Switches 4 × 12V DC outputs, USB hub power, and a 0–15.3V adjustable output on/off
- Controls 2 × dew heater ports via PWM (0–100% duty cycle)
- Auto dew-point tracking: reads DS18B20 (ambient) + SHT40 (humidity), computes
  dew point via the Magnus formula, and drives heater PWM automatically
- Monitors INA219 (bus voltage, current, power), DS18B20, and SHT40 sensors
- Optionally restores all circuit states at connect
- Communicates over USB virtual serial port at 115200 baud 8N1

---

## Circuit Layout

| Circuit | Label             | Type                            |
|---------|-------------------|---------------------------------|
| 0–3     | DC Port 1–4 (12V) | Switchable 12V DC               |
| 4–5     | Dew Heater 1–2    | PWM-controlled, manual or auto  |
| 6       | USB Hub Power     | Switchable (USB-C + USB1 + USB2)|
| 7       | Adjustable Output | Regulated 0–15.3V               |

---

## Install

Download the zip for your platform from the
[latest release](https://github.com/2bitoperations/X2-SvBony241Pro/releases/latest),
unzip it, and run the installer inside:

| Platform | Zip | Installer |
|---|---|---|
| Windows 10/11, 64-bit | `x2svbony241pro-<ver>-windows-x64.zip` | double-click `install.cmd` |
| macOS 10.13+, Apple Silicon or Intel | `x2svbony241pro-<ver>-macos-universal.zip` | `./install.sh` in Terminal |
| Linux x86_64 (glibc 2.31+, e.g. Ubuntu 20.04+) | `x2svbony241pro-<ver>-linux-x86_64.zip` | `./install.sh` |
| Linux arm64 (Raspberry Pi OS 64-bit bullseye+) | `x2svbony241pro-<ver>-linux-arm64.zip` | `./install.sh` |

The plugin is a single self-contained library. Nothing else needs to be
installed on any platform.

The installer finds TheSkyX from the location it records on first launch. If
that doesn't work, point it at TheSkyX yourself: `./install.sh --tsx <folder>`,
or `install.ps1 -TsxPath <folder>` on Windows. Uninstall with `--uninstall`
(`-Uninstall` on Windows).

**Linux:** the installer offers the udev rule (see below). It also warns if
your user isn't in the `dialout` group, which TheSkyX needs to open the
serial port.

Restart TheSkyX, then select **SVBony SV241 Pro** under
**Telescope Setup > Power Control Box**.

---

## Linux udev Rule

[`99-sv241pro.rules`](99-sv241pro.rules) adds the stable name
`/dev/ttyUSBSV241Pro`, which points at whichever `/dev/ttyUSBx` the hub lands
on. Use it as the port in TheSkyX. `./install.sh` offers to install the rule;
you can also run `./install.sh --udev-only` or `make udev-install` at any time.
Replug the cable afterwards.

> If you have other CH340/CH341 devices, you may need to pin the rule to a
> specific USB port path (`KERNELS=="N-N.N"`). Run
> `udevadm info -a -n /dev/ttyUSBSV241Pro` to find it.

---

## Build from Source

**TL;DR:** `make clean install`

| Target | What it does |
|---|---|
| `make` | Build the plugin for this OS (validates the .ui file if `uic` is present) |
| `make install` | Build, then run `./install.sh` |
| `make udev-install` | Linux: install the udev rule (sudo) |
| `make check-deps` | Fail if the plugin links anything a stock OS doesn't ship |
| `make dist` | Build, check deps and stage the release folder in `dist/` |
| `make clean` | Remove build artifacts |

Prerequisites: a C++11 compiler and `make`. That means GCC on Linux, the
Xcode command line tools on macOS, and MSYS2 MinGW64 (`mingw-w64-x86_64-gcc
make`) on Windows. Nothing else is needed.

CI ([`.github/workflows/build.yml`](.github/workflows/build.yml)) builds all
four platforms. Every push to `main` publishes a `v1.<commit count>` release.

---

## Troubleshooting / Log File

Errors are always written to `x2svbony241pro.log` in TheSkyX's per-user
folder, regardless of the debug setting:

- **macOS / Linux:** `~/Library/Application Support/Software Bisque/TheSkyX Professional Edition/`
- **Windows:** `Documents\Software Bisque\TheSkyX Professional Edition\`

Set **Debug logging** in the settings dialog to *Commands* or *Full I/O* for
more detail. Those messages also appear in TheSkyX's Communication Log window.

---

## Protocol

See **[PROTOCOL.md](PROTOCOL.md)**.

---

## Attribution & License

The protocol documentation in `PROTOCOL.md` was derived from the INDI driver for
the SVBony SV241 Pro, authored by **Tetsuya Kakura** and published under the
**GNU General Public License v2.0 or later**
([indi-lib/indi](https://github.com/indilib/indi),
`drivers/power/svbony_powerbox.cpp`).

Because this project's documentation and implementation are derived from
GPL-licensed work, this project is released under the same terms:

**GNU General Public License v2.0 or later (GPL-2.0+)**

See [LICENSE](LICENSE). TheSkyX X2 interface headers in `licensedinterfaces/`
are © Software Bisque. Contributions welcome via pull request.

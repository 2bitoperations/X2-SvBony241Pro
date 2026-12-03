# Agent Guide

This is a TheSkyX X2 Power Control Box plugin for the SVBony SV241 Pro USB
Power Hub. See [README.md](README.md) for user-facing docs,
[PROTOCOL.md](PROTOCOL.md) for the serial protocol.

## Build & install

Build out of tree: `make OUT=/tmp/<plugin>build check all`. The rclone Drive
mount can't execute binaries, and building there would sync object files to
Drive. `make OUT=<dir> install` installs from that folder. Never cmake. Builds
must be warning-free. The `UI OK.` line confirms the .ui file passed `uic`
validation (only when `uic` is installed).

**Zero runtime dependencies is a hard rule.** The plugin must load on a stock
Windows / macOS / Linux install with nothing extra installed:

- Linux: `-static-libstdc++ -static-libgcc -Wl,--exclude-libs,ALL`; only glibc
  may be NEEDED. CI builds in Debian bullseye and enforces glibc <= 2.31
  (`MAX_GLIBC`). Local builds on newer distros show newer glibc symbols
  from their static libstdc++; that's expected.
- macOS: one universal (arm64 + x86_64) dylib, min 10.13, ad-hoc signed.
  Only `/usr/lib` and `/System/Library` may be linked.
- Windows: MSYS2 MinGW64 with `-static`; only Windows system DLLs may be
  imported (no `libstdc++-6`, `libgcc_s_seh-1`, `libwinpthread-1`).
- Only `sbPlugInName2` and `sbPlugInFactory2` are exported:
  `-fvisibility=hidden`, `PlugInExport` in `main.h`, and the
  `exports.linux` / `exports.macos` linker lists.
- C++11, `-fno-exceptions`.

`make check` runs `scripts/check-deps.sh` (plus any plugin-specific checks)
and is part of `make dist`. Never add a library dependency to get around it.
Vendor the source and compile it in instead.

Targets: Linux x86_64, Linux arm64, macOS universal, Windows x64. All four are
built by `.github/workflows/build.yml`, which also smoke-tests the installers
against a fake TheSkyX folder. Every push to `main` publishes
`v<VERSION_MAJOR>.<commit count>`.

## Kept identical across the X2 plugins

X2-SvBony241Pro, X2-ZWO-CAA-Rotator and X2-ZWO-EFW-FilterWheel share these
files verbatim, or verbatim apart from a marked per-plugin block. Change all
three together:

| File | Per-repo part |
|---|---|
| `Makefile` | settings block at the top, "Per-plugin rules" at the bottom |
| `install.sh` | title line, settings block at the top |
| `install.ps1` | title line, settings block at the top (must stay ASCII, CRLF) |
| `.github/workflows/build.yml` | `env.PLUGIN` |
| `scripts/check-deps.sh`, `version.h`, `x2filelog.h`, `x2dialog.h`, `main.h`, `exports.linux`, `exports.macos`, `install.cmd`, `.gitignore` (above "Per-plugin") | none |
| `grpPlugin` block in the `.ui` | none (copy it verbatim; only indentation differs) |

Version: `<VERSION_MAJOR>.<build>`. `VERSION_MAJOR` is set in the Makefile, and
build is the git commit count, injected as `-DBUILD_NUMBER` by CI.
`driverInfoDetailedInfo()` reports
`<Name> X2 plugin v<ver> (<git hash>). <one-line description>`.

Logging: `logDebug(minLevel, fmt, ...)`; 1=Errors, 2=Commands, 3=Full I/O.
Messages go to TheSkyX's Communication Log (prefixed `[<Plugin>]`) when the
dialog level is >= minLevel, and to `<plugin>.log` in TheSkyX's per-user
folder (`x2filelog.h`). Errors always reach the file.

Dialogs share one frame (see `x2dialog.h`), top to bottom:

1. `lblTitle`: the device's full name.
2. `grpDevice` "Connected Device": `comboDevice` picker (if the plugin has
   one), then `lblModelVal` / `lblFirmwareVal` / `lblSerialVal` (and any
   device-specific rows). Fill them with `x2SetDeviceValue()` from **cached**
   state only: the dialog never talks to the device to populate labels.
3. Device-specific groups.
4. `grpPlugin` "Plugin": Version, Log file, Debug logging
   (`comboDebugLevel`). Filled by `x2FillPluginGroup()`. The XML block is
   identical in every plugin.

Caption labels end in `:` with no space before it; form layouts right-align
captions (`labelAlignment`).

## Architecture

Single class `X2Svbony241Pro` in `x2svbony241pro.h/.cpp` implements:

| Interface | Purpose |
|---|---|
| `PowerControlDriverInterface` | Core API: `numberOfCircuits`, `circuitState`, `setCircuitState` |
| `ModalSettingsDialogInterface` | Settings dialog: `execModalSettingsDialog` |
| `X2GUIEventInterface` | UI callbacks: `uiEvent` |
| `CircuitLabelsInterface` | Per-circuit label strings |
| `SerialPortParams2Interface` | Serial port selection |

All binary I/O: `buildFrame` → `sendFrame` → `readFrame`. All device commands:
`cmd*` methods. Never call `SerXInterface` directly outside those helpers.

Circuit ↔ device port mapping: `kPortIndex[]` table; see header comment block.
Device ports 0x04 (DC5) and 0x06 (USB group 1) exist but are not exposed as X2 circuits.

Settings persistence: `BasicIniUtilInterface`, section `"SV241Pro"`, keys
scoped by `m_nInstanceIndex`. `saveDewConfig`/`loadDewConfig` for dew settings;
`saveCircuitStates`/`restoreCircuitStates` for on/off state.

## Code rules

- **C++11** only (`-std=gnu++11`). No C++14/17. No exceptions. No RTTI except
  `dynamic_cast` in `queryAbstraction`.
- Error returns: `SB_OK` / `ERR_*` from `sberrorx.h`. Never throw.
- Do not add new base classes without updating `queryAbstraction`.
- `licensedinterfaces/` is vendored (Software Bisque copyright). The
  `X2_FLAT_INCLUDES` patch in `x2guiinterface.h` is load-bearing — do not
  upgrade headers without re-verifying it.

## UI file rules

Widget naming: `lbl` `spin` `dblSpin` `combo` `btn` `grp` `progress` `chk`
prefixes; layouts/spacers use plain descriptive names. Caption labels end in
`:` with no space before it ("Debug logging:").

**`pushButtonOK` and `pushButtonCancel` must keep those exact names.** The X2
framework hardcodes them to wire up accept/reject. Renaming breaks the OK button.

**No `QScrollArea`.** Crashes TheSkyX on OK click during dialog teardown.

**`uiEvent` event strings derive from widget names:** `"on_<objectName>_<signal>"`.
When renaming a widget, update the matching `strcmp` in `uiEvent()`.

**Dialog geometry is ignored.** `X2ModalUIUtil` ignores the `.ui` file's
`geometry` and `minimumSize` properties — dialog size is controlled by TheSkyX
internally. Two-column `QHBoxLayout` also does not render correctly.

## Serial port and the ESP32 reset (Linux)

Measured on hardware (CH340 + ESP32 auto-reset circuit):

| Lines | ESP32 |
|---|---|
| RTS asserted (any DTR) | Held in reset — USB hub power drops, every USB device behind the box disconnects |
| RTS released | Runs (boots if it was held) |
| DTR alone | No effect |

The Linux `ch341` driver asserts DTR+RTS on every `open()` unless the saved
termios speed is `B0`, and again whenever the speed changes from `B0` to a real
rate. So `SerXInterface::open()` always resets the box. On Linux all port I/O
goes through the `port*()` helpers on a private fd that is left at `B0`: the
chip keeps running at its last real rate (115200 8N1), and later opens never
touch RTS. Only the first open after the CH340 enumerates resets the box.
Do not route Linux I/O back through `m_pSerX`, and do not set a real baud on
the fd except in `portOpen()`/`portResetDevice()`.

macOS and Windows still go through `SerXInterface` (the `port*()` helpers are
`#if SB_LINUX_BUILD`). Whether their serial drivers pulse RTS on open, and so
reset the box, hasn't been measured.

## Sensor decoding

Firmware encoding: `wire_value = (physical + offset) × 100` as big-endian uint32.
Offsets: DS18B20 = 255.5, SHT40 temp/RH = 254.0.

- **Do not** use the DS18B20 datasheet formula (int16 × 0.0625) — gives ~800 °C.
- **Do not** use the SHT40 native ADC formula — firmware doesn't send raw counts.
- **Do not** apply a Magnus Psat correction to SHT40 RH — the enclosure is open
  so RH reads ambient correctly; correction overcorrects (~52 % → ~74 %).
- Dew point input: DS18B20 temperature + SHT40 RH. SHT40 self-heats ~5–6 °C
  so its temperature is not used for the dew algorithm (display only as "Hub temp").

## What didn't work

| Approach | Why |
|---|---|
| `QScrollArea` | TSX crashes on OK — X2GUI teardown can't handle the extra container |
| Renaming `pushButtonOK`/`pushButtonCancel` | X2 hardcodes these names |
| Magnus Psat correction on SHT40 RH | Overcorrects in open enclosure |
| DS18B20 decode as int16 × 0.0625 | Wrong formula; firmware uses offset encoding |
| Blocking `nanosleep` in `establishLink()` | Hangs TSX UI thread 5–15 s |
| Opening via `SerXInterface` on Linux | Kernel asserts RTS on open → ESP32 reset → USB hub power drop on every connect |
| Clearing DTR/RTS right after `open()` | Too late: a 0.8 ms RTS pulse still resets the ESP32 |
| Asserting DTR+RTS together "to keep the ESP32 running" | Wrong: RTS asserted *is* the reset; only releasing RTS lets it run |
| Reading sensors before warmup guard | ESP32 returns sentinel values for ~15 s post-reset |
| `geometry`/`minimumSize` in .ui | Ignored by `X2ModalUIUtil` |
| Two-column `QHBoxLayout` | Does not render correctly under TheSkyX's `QUiLoader` |

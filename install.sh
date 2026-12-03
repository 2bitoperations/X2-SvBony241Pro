#!/usr/bin/env bash
# install.sh — install the SVBony SV241 Pro X2 plugin into TheSkyX (Linux, macOS)
#
# Usage:
#   ./install.sh               install the plugin (on Linux, also offers the udev rule)
#   ./install.sh --udev        install the plugin and the udev rule without asking
#   ./install.sh --no-udev     install the plugin only
#   ./install.sh --udev-only   install just the udev rule (Linux)
#   ./install.sh --uninstall   remove the plugin (add --udev to remove the rule too)
#   ./install.sh --tsx <dir>   use this TheSkyX folder instead of looking it up
#
# Run it from the folder holding the plugin files (the release zip, or the
# repo after `make`; with `make OUT=<dir>`, pass OUT=<dir> to find the library). No sudo needed unless TheSkyX is owned by another user;
# the udev step asks for sudo itself.

set -euo pipefail

# ── Per-plugin settings (the rest of this file is identical in all X2 plugins) ──
PLUGIN_NAME="SVBony SV241 Pro"
LIB_BASE="libx2svbony241pro"
UI_FILE="sv241pro.ui"
LIST_FILE="powercontrollist Svbony.txt"
PLUGIN_SUBDIR="PowerControlPlugIns"
DEVICE_MENU="Telescope Setup > Power Control Box"
UDEV_RULE="99-sv241pro.rules"
UDEV_SUBSYSTEM="tty"
UDEV_REQUIRED=0       # 1: the plugin can't open the device without the rule
SERIAL_GROUP="dialout" # group that owns the device node, if membership matters
# ──────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OS="$(uname -s)"

if [[ -t 1 ]]; then B=$'\033[1m'; Y=$'\033[1;33m'; R=$'\033[0;31m'; G=$'\033[0;32m'; N=$'\033[0m'
else B=''; Y=''; R=''; G=''; N=''; fi
info()  { printf '%s\n' "$*"; }
warn()  { printf '%sWARNING:%s %s\n' "$Y" "$N" "$*" >&2; }
fatal() { printf '%sERROR:%s %s\n' "$R" "$N" "$*" >&2; exit 1; }

usage() { sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

# ── Arguments ─────────────────────────────────────────────────────────────────
ACTION=install
UDEV=ask
TSX_PATH=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --udev)      UDEV=yes ;;
        --no-udev)   UDEV=no ;;
        --udev-only) ACTION=udev-only ;;
        --uninstall) ACTION=uninstall ;;
        --tsx)       shift; TSX_PATH="${1:?--tsx needs a folder}" ;;
        -h|--help)   usage 0 ;;
        *)           warn "unknown option: $1"; usage 1 ;;
    esac
    shift
done

case "$OS" in
    Linux)  LIB_NAME="${LIB_BASE}.so" ;;
    Darwin) LIB_NAME="${LIB_BASE}.dylib" ;;
    *)      fatal "Unsupported OS: $OS (use install.ps1 on Windows)" ;;
esac

# ── udev rule (Linux) ─────────────────────────────────────────────────────────
udev_rule_installed() {
    [[ -f "/etc/udev/rules.d/$UDEV_RULE" ]] &&
        cmp -s "$SCRIPT_DIR/$UDEV_RULE" "/etc/udev/rules.d/$UDEV_RULE"
}

install_udev_rule() {
    [[ -f "$SCRIPT_DIR/$UDEV_RULE" ]] || fatal "$UDEV_RULE not found next to this script."
    info "Installing udev rule /etc/udev/rules.d/$UDEV_RULE (sudo)..."
    # Read the rule as the user and write it as root: root may not be able to
    # read the source folder (network or FUSE mounts).
    sudo tee "/etc/udev/rules.d/$UDEV_RULE" < "$SCRIPT_DIR/$UDEV_RULE" > /dev/null
    sudo chmod 644 "/etc/udev/rules.d/$UDEV_RULE"
    sudo udevadm control --reload-rules
    sudo udevadm trigger --subsystem-match="$UDEV_SUBSYSTEM" --action=add
    sudo udevadm settle || true
    info "${G}udev rule installed.${N} If the $PLUGIN_NAME is plugged in, unplug and replug it."
}

remove_udev_rule() {
    if [[ -f "/etc/udev/rules.d/$UDEV_RULE" ]]; then
        info "Removing udev rule /etc/udev/rules.d/$UDEV_RULE (sudo)..."
        sudo rm -f "/etc/udev/rules.d/$UDEV_RULE"
        sudo udevadm control --reload-rules
    fi
}

maybe_udev() {
    [[ "$OS" == Linux && -n "$UDEV_RULE" ]] || return 0
    if udev_rule_installed; then
        info "udev rule $UDEV_RULE is already installed."
        return 0
    fi
    local answer=n
    case "$UDEV" in
        yes) answer=y ;;
        no)  answer=n ;;
        ask)
            if [[ -t 0 ]]; then
                local why="gives the device a stable name"
                [[ "$UDEV_REQUIRED" == 1 ]] && why="lets TheSkyX open the device without root"
                read -r -p "Install the udev rule $UDEV_RULE ($why; uses sudo)? [Y/n] " answer
                answer="${answer:-y}"
            fi ;;
    esac
    if [[ "$answer" =~ ^[Yy] ]]; then
        install_udev_rule
    elif [[ "$UDEV_REQUIRED" == 1 ]]; then
        warn "Without the udev rule TheSkyX can't open the $PLUGIN_NAME. Install it later with: $0 --udev-only"
    else
        info "Tip: run '$0 --udev-only' later to install the udev rule."
    fi
}

check_serial_group() {
    [[ "$OS" == Linux && -n "$SERIAL_GROUP" ]] || return 0
    # $USER isn't always set (containers, cron, some sudo setups).
    local who="${SUDO_USER:-$(id -un)}"
    if ! id -nG "$who" | tr ' ' '\n' | grep -qx "$SERIAL_GROUP"; then
        warn "User $who is not in the '$SERIAL_GROUP' group, so TheSkyX can't open the serial port."
        warn "Fix: sudo usermod -aG $SERIAL_GROUP $who   (then log out and back in)"
    fi
}

if [[ "$ACTION" == udev-only ]]; then
    [[ "$OS" == Linux ]] || fatal "udev rules are Linux-only."
    install_udev_rule
    check_serial_group
    exit 0
fi

# ── Locate TheSkyX ────────────────────────────────────────────────────────────
# TheSkyX records its install folder (on macOS, the .app's Contents folder) here:
INSTALL_PATH_TXT="$HOME/Library/Application Support/Software Bisque/TheSkyX Professional Edition/TheSkyXInstallPath.txt"

if [[ -z "$TSX_PATH" && -f "$INSTALL_PATH_TXT" ]]; then
    TSX_PATH="$(head -n 1 "$INSTALL_PATH_TXT" | tr -d '\r')"
fi
if [[ -z "$TSX_PATH" || ! -d "$TSX_PATH" ]]; then
    if [[ "$OS" == Darwin ]]; then
        app="$(find /Applications -maxdepth 2 -name 'TheSkyX*.app' -print -quit 2>/dev/null || true)"
        [[ -n "$app" ]] && TSX_PATH="$app/Contents"
    else
        [[ -d "$HOME/TheSkyX" ]] && TSX_PATH="$HOME/TheSkyX"
    fi
fi
[[ -n "$TSX_PATH" && -d "$TSX_PATH" ]] ||
    fatal "Couldn't find TheSkyX. Start it once so it records its location, or pass --tsx <folder>."

if   [[ -d "$TSX_PATH/PlugIns" ]];                      then PLUGINS_ROOT="$TSX_PATH/PlugIns"   # macOS
elif [[ -d "$TSX_PATH/Resources/Common/PlugIns64" ]];    then PLUGINS_ROOT="$TSX_PATH/Resources/Common/PlugIns64"
elif [[ -d "$TSX_PATH/Resources/Common/PlugInsARM64" ]]; then PLUGINS_ROOT="$TSX_PATH/Resources/Common/PlugInsARM64"
elif [[ -d "$TSX_PATH/Resources/Common/PlugIns" ]];      then PLUGINS_ROOT="$TSX_PATH/Resources/Common/PlugIns"
else fatal "No PlugIns folder under $TSX_PATH. Is that a TheSkyX install?"; fi

PLUGIN_DIR="$PLUGINS_ROOT/$PLUGIN_SUBDIR"
LIST_DIR="$TSX_PATH/Resources/Common/Miscellaneous Files"
[[ -d "$LIST_DIR" ]] || fatal "Missing folder: $LIST_DIR"

# ── Uninstall ─────────────────────────────────────────────────────────────────
if [[ "$ACTION" == uninstall ]]; then
    info "Removing the $PLUGIN_NAME plugin from $TSX_PATH ..."
    for f in "$PLUGIN_DIR/$LIB_NAME" "$PLUGIN_DIR/$UI_FILE" "$LIST_DIR/$LIST_FILE"; do
        if [[ -e "$f" ]]; then rm -f "$f"; info "  removed $f"; fi
    done
    [[ "$UDEV" == yes && "$OS" == Linux ]] && remove_udev_rule
    info "Done. Restart TheSkyX."
    exit 0
fi

# ── Install ───────────────────────────────────────────────────────────────────
LIB_SRC="${OUT:-$SCRIPT_DIR}/$LIB_NAME"
[[ "$LIB_SRC" == /* ]] || LIB_SRC="$SCRIPT_DIR/$LIB_SRC"
[[ -f "$LIB_SRC" ]] || fatal "$LIB_SRC not found (in a source checkout, run 'make' first, or set OUT=<build dir>)."
for f in "$UI_FILE" "$LIST_FILE"; do
    [[ -f "$SCRIPT_DIR/$f" ]] || fatal "$f not found next to this script."
done

info "Installing the $PLUGIN_NAME plugin into $TSX_PATH ..."
mkdir -p "$PLUGIN_DIR"
# rm first: overwriting a loaded library in place can crash a running TheSkyX,
# and on macOS it invalidates the code signature cache.
rm -f "$PLUGIN_DIR/$LIB_NAME"
cp "$LIB_SRC"               "$PLUGIN_DIR/";  info "  -> $PLUGIN_DIR/$LIB_NAME"
cp "$SCRIPT_DIR/$UI_FILE"    "$PLUGIN_DIR/";  info "  -> $PLUGIN_DIR/$UI_FILE"
cp "$SCRIPT_DIR/$LIST_FILE"  "$LIST_DIR/";    info "  -> $LIST_DIR/$LIST_FILE"
chmod 755 "$PLUGIN_DIR/$LIB_NAME"

if [[ "$OS" == Darwin ]]; then
    # Files from a downloaded zip carry the quarantine flag, which stops
    # TheSkyX from loading the plugin.
    xattr -d com.apple.quarantine "$PLUGIN_DIR/$LIB_NAME" "$PLUGIN_DIR/$UI_FILE" \
        "$LIST_DIR/$LIST_FILE" 2>/dev/null || true
fi

# If run with sudo, hand the files to whoever owns TheSkyX.
if [[ $EUID -eq 0 ]]; then
    if [[ "$OS" == Darwin ]]; then owner="$(stat -f '%u' "$TSX_PATH")"; else owner="$(stat -c '%u' "$TSX_PATH")"; fi
    chown "$owner" "$PLUGIN_DIR/$LIB_NAME" "$PLUGIN_DIR/$UI_FILE" "$LIST_DIR/$LIST_FILE" || true
fi

maybe_udev
check_serial_group

info ""
info "${G}${B}Installed.${N} Restart TheSkyX, then choose ${B}$PLUGIN_NAME${N} under ${B}$DEVICE_MENU${N}."

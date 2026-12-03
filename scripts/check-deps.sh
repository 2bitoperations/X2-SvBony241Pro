#!/usr/bin/env bash
# check-deps.sh — fail if an X2 plugin binary needs anything the OS doesn't ship.
#
# Usage: scripts/check-deps.sh <libfoo.so|libfoo.dylib|libfoo.dll>
#
# The plugins must load on a stock install of each OS with nothing extra
# installed, so every dynamic dependency has to be on the allow-list below.
# Shared verbatim between the X2 plugins (X2-SvBony241Pro, X2-ZWO-CAA-Rotator,
# X2-ZWO-EFW-FilterWheel).

set -euo pipefail

LIB="${1:?usage: $0 <plugin library>}"
[[ -f "$LIB" ]] || { echo "check-deps: $LIB not found" >&2; exit 1; }

fail=0
bad() { echo "  NOT ALLOWED: $*" >&2; fail=1; }

case "$LIB" in
*.so)
    echo "check-deps: $LIB (Linux)"
    # glibc only. libstdc++/libgcc_s must be linked statically.
    while read -r dep; do
        case "$dep" in
            libc.so.6|libm.so.6|libpthread.so.0|libdl.so.2|librt.so.1|ld-linux*.so.*) echo "  ok  $dep" ;;
            *) bad "$dep" ;;
        esac
    done < <(readelf -d "$LIB" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p')

    # Report the newest glibc symbol version used; that's the oldest distro
    # the plugin will load on.
    maxglibc="$(objdump -T "$LIB" | grep -o 'GLIBC_[0-9.]*' | sort -uV | tail -1 || true)"
    echo "  needs ${maxglibc:-no versioned glibc symbols}"
    # CI sets MAX_GLIBC (e.g. 2.31) to enforce the supported floor. Local
    # builds on a newer distro pick up newer symbols from its static libstdc++.
    if [[ -n "${MAX_GLIBC:-}" && -n "$maxglibc" ]]; then
        newest="$(printf '%s\n%s\n' "GLIBC_$MAX_GLIBC" "$maxglibc" | sort -V | tail -1)"
        [[ "$newest" == "GLIBC_$MAX_GLIBC" ]] || bad "$maxglibc is newer than MAX_GLIBC=$MAX_GLIBC"
    fi

    # Only the two X2 entry points should be exported.
    exports="$(nm -D --defined-only "$LIB" | awk '$2 ~ /^[TDBW]$/ {print $3}' | sort)"
    for sym in $exports; do
        case "$sym" in
            sbPlugInName2|sbPlugInFactory2) ;;
            *) bad "exported symbol $sym" ;;
        esac
    done
    ;;

*.dylib)
    echo "check-deps: $LIB (macOS)"
    # Only libraries that ship with macOS (/usr/lib, /System/Library).
    while read -r dep; do
        case "$dep" in
            /usr/lib/*|/System/Library/*) echo "  ok  $dep" ;;
            *) bad "$dep" ;;
        esac
    done < <(otool -L "$LIB" | tail -n +2 | awk '{print $1}' | grep -v "$(basename "$LIB")")

    archs="$(lipo -archs "$LIB")"
    echo "  architectures: $archs"
    [[ "$archs" == *arm64* ]]  || bad "missing arm64 slice"
    [[ "$archs" == *x86_64* ]] || bad "missing x86_64 slice"
    codesign --verify "$LIB" || bad "code signature invalid"
    ;;

*.dll)
    echo "check-deps: $LIB (Windows)"
    # Windows system DLLs only — no libstdc++-6, libgcc_s_seh-1, libwinpthread-1, hidapi.
    while read -r dep; do
        lc="$(echo "$dep" | tr '[:upper:]' '[:lower:]')"
        case "$lc" in
            kernel32.dll|user32.dll|advapi32.dll|msvcrt.dll|ucrtbase.dll|api-ms-win-*.dll|\
            setupapi.dll|hid.dll|cfgmgr32.dll|ws2_32.dll|shell32.dll|ole32.dll|bcrypt.dll|ntdll.dll)
                echo "  ok  $dep" ;;
            *) bad "$dep" ;;
        esac
    done < <("$(command -v x86_64-w64-mingw32-objdump || echo objdump)" -p "$LIB" | sed -n 's/^\s*DLL Name: //p')
    ;;

*)
    echo "check-deps: don't know how to check $LIB" >&2
    exit 1
    ;;
esac

if [[ $fail -ne 0 ]]; then
    echo "check-deps: FAILED — see NOT ALLOWED above. $LIB must load on a stock OS." >&2
    exit 1
fi
echo "check-deps: OK"

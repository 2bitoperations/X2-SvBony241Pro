#pragma once

// version.h — plugin version. Shared verbatim between the X2 plugins
// (X2-SvBony241Pro, X2-ZWO-CAA-Rotator, X2-ZWO-EFW-FilterWheel).
//
// Version is <major>.<build>, where build is the git commit count, injected by
// CI as -DBUILD_NUMBER=<n> (the same number as the v<major>.<n> release tag).
// Local builds have no BUILD_NUMBER and report "<major>.0-dev".

#include <stdlib.h>

#define X2_STR_(x) #x
#define X2_STR(x)  X2_STR_(x)

// Set by the Makefile from VERSION_MAJOR (the release tag uses the same value).
#ifndef PLUGIN_VERSION_MAJOR
#  define PLUGIN_VERSION_MAJOR 1
#endif

#ifdef BUILD_NUMBER
#  define PLUGIN_VERSION_STRING X2_STR(PLUGIN_VERSION_MAJOR) "." X2_STR(BUILD_NUMBER)
#else
#  define PLUGIN_VERSION_STRING X2_STR(PLUGIN_VERSION_MAJOR) ".0-dev"
#endif

// driverInfoVersion() must return a double; TheSkyX shows it in the driver
// info. Note 1.19 and 1.190 both print as "1.19"-ish; the detailed info string
// carries the exact version and git hash.
#define PLUGIN_VERSION_DOUBLE  (atof(PLUGIN_VERSION_STRING))

// Git commit hash injected by the Makefile via -DGIT_HASH=\"...\".
#ifndef GIT_HASH
#  define GIT_HASH "unknown"
#endif

#pragma once

// x2filelog.h — persistent plugin log file. Shared verbatim between
// the X2 plugins (X2-SvBony241Pro, X2-ZWO-CAA-Rotator, X2-ZWO-EFW-FilterWheel).
//
// TheSkyX's Communication Log window is only visible while it is open, so the
// plugins also append to a plain text file in TheSkyX's per-user folder (the
// one holding TheSkyXInstallPath.txt), which exists on every install:
//
//   Linux / macOS : ~/Library/Application Support/Software Bisque/TheSkyX Professional Edition/<name>.log
//   Windows       : Documents\Software Bisque\TheSkyX Professional Edition\<name>.log
//
// If that folder is missing the log goes to the home folder instead.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <windows.h>
#  include <shlobj.h>
#else
#  include <sys/stat.h>
#endif

static inline bool x2DirExists(const char* path)
{
#ifdef _WIN32
    DWORD a = GetFileAttributesA(path);
    return a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY);
#else
    struct stat st;
    return stat(path, &st) == 0 && S_ISDIR(st.st_mode);
#endif
}

// Fill out with the full path of <logName> (e.g. "x2caarotator.log").
static inline void x2LogFilePath(const char* logName, char* out, size_t outLen)
{
    char dir[600];
    dir[0] = '\0';

#ifdef _WIN32
    char docs[MAX_PATH];
    if (SHGetFolderPathA(NULL, CSIDL_PERSONAL, NULL, 0, docs) == S_OK) {
        snprintf(dir, sizeof(dir),
                 "%s\\Software Bisque\\TheSkyX Professional Edition", docs);
        if (!x2DirExists(dir))
            snprintf(dir, sizeof(dir), "%s", docs);
    } else {
        const char* tmp = getenv("TEMP");
        snprintf(dir, sizeof(dir), "%s", tmp ? tmp : ".");
    }
    snprintf(out, outLen, "%s\\%s", dir, logName);
#else
    const char* home = getenv("HOME");
    if (home && home[0]) {
        snprintf(dir, sizeof(dir),
                 "%s/Library/Application Support/Software Bisque/TheSkyX Professional Edition",
                 home);
        if (!x2DirExists(dir))
            snprintf(dir, sizeof(dir), "%s", home);
    } else {
        snprintf(dir, sizeof(dir), "/tmp");
    }
    snprintf(out, outLen, "%s/%s", dir, logName);
#endif
}

// Append "[YYYY-MM-DD HH:MM:SS] <line>\n" to the plugin's log file.
static inline void x2FileLogAppend(const char* logName, const char* line)
{
    char path[700];
    x2LogFilePath(logName, path, sizeof(path));

    char stamp[32];
    time_t now = time(NULL);
    struct tm* t = localtime(&now);
    if (!t || !strftime(stamp, sizeof(stamp), "%Y-%m-%d %H:%M:%S", t))
        snprintf(stamp, sizeof(stamp), "0000-00-00 00:00:00");

    FILE* f = fopen(path, "a");
    if (f) {
        fprintf(f, "[%s] %s\n", stamp, line);
        fclose(f);
    }
}

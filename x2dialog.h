#pragma once

// x2dialog.h — settings-dialog parts shared verbatim between the X2 plugins
// (X2-SvBony241Pro, X2-ZWO-CAA-Rotator, X2-ZWO-EFW-FilterWheel).
//
// Every plugin's .ui has the same "Plugin" group (grpPlugin) at the bottom:
//
//   Version:        lblPluginVersionVal   "v1.22 (c178f77)"
//   Log file:       lblLogFileVal         full path from x2filelog.h
//   Debug logging:  comboDebugLevel       Off / Errors only / Commands / Full I/O
//
// and the same "Connected Device" group (grpDevice) near the top, with
// lblModelVal / lblFirmwareVal / lblSerialVal where the device reports them.
// Fill the device values from cached state only: the dialog must not talk to
// the device just to populate labels.

#include "licensedinterfaces/x2guiinterface.h"
#include "version.h"
#include "x2filelog.h"

// Shown when the device isn't linked (model) or a value isn't known (others).
#define X2_NOT_CONNECTED "(not connected)"
#define X2_UNKNOWN       "\xE2\x80\x94"     // em dash, as in the .ui placeholders

// Fill the shared Plugin group. logName is the plugin's log file name
// ("x2caarotator.log"); debugLevel is 0..3 (clamped).
static inline void x2FillPluginGroup(X2GUIExchangeInterface* dx,
                                     const char* logName, int debugLevel)
{
    if (!dx)
        return;
    dx->setText("lblPluginVersionVal", "v" PLUGIN_VERSION_STRING " (" GIT_HASH ")");

    char path[700];
    x2LogFilePath(logName, path, sizeof(path));
    dx->setText("lblLogFileVal", path);

    if (debugLevel < 0) debugLevel = 0;
    if (debugLevel > 3) debugLevel = 3;
    dx->setCurrentIndex("comboDebugLevel", debugLevel);
}

// Fill one Connected Device value: text if non-empty, else the placeholder.
static inline void x2SetDeviceValue(X2GUIExchangeInterface* dx, const char* widget,
                                    bool linked, const char* text)
{
    if (!dx)
        return;
    if (!linked)
        dx->setText(widget, X2_NOT_CONNECTED);
    else
        dx->setText(widget, (text && text[0]) ? text : X2_UNKNOWN);
}

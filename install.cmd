@echo off
rem install.cmd - double-click to install the plugin into TheSkyX (runs install.ps1).
rem Pass -Uninstall to remove it.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0install.ps1" %*
pause

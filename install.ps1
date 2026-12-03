# install.ps1 - install the SVBony SV241 Pro X2 plugin into TheSkyX (Windows)
#
# Easiest: double-click install.cmd in the unzipped release folder.
# From PowerShell:
#   .\install.ps1                 install
#   .\install.ps1 -Uninstall      remove
#   .\install.ps1 -TsxPath <dir>  use this TheSkyX folder instead of looking it up
#
# TheSkyX lives under Program Files, so this asks for administrator rights
# (a UAC prompt) when needed. The plugin is a self-contained 64-bit DLL; it
# needs no other DLLs or runtimes.

param(
    [switch]$Uninstall,
    [string]$TsxPath = "",
    [switch]$Elevated      # internal: set on the re-launched admin copy
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# -- Per-plugin settings (the rest of this file is shared with X2-ZWO-CAA-Rotator) --
$PluginName   = "SVBony SV241 Pro"
$LibName      = "libx2svbony241pro.dll"
$UiFile       = "sv241pro.ui"
$ListFile     = "powercontrollist Svbony.txt"
$PluginSubdir = "PowerControlPlugIns"
$DeviceMenu   = "Telescope Setup > Power Control Box"
# ------------------------------------------------------------------------------

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
# TheSkyX 64-bit reads "<type>list64 <name>.txt"; older builds read the plain name.
$ListFile64 = $ListFile -replace '^(\w+list) ', '${1}64 '

# The elevated copy runs in its own window; keep it open so the result is readable.
function Finish([int]$code) {
    if ($Elevated) { Read-Host "Press Enter to close" | Out-Null }
    exit $code
}

function Fail([string]$msg) {
    Write-Host ""
    Write-Host "ERROR: $msg" -ForegroundColor Red
    Finish 1
}

# -- Locate TheSkyX (as the logged-in user, before any elevation) --------------
function Find-TheSkyX {
    $docs = [Environment]::GetFolderPath('MyDocuments')
    foreach ($edition in @("TheSkyX Professional Edition", "TheSky Professional Edition 64")) {
        $txt = Join-Path $docs "Software Bisque\$edition\TheSkyXInstallPath.txt"
        if (Test-Path $txt) {
            $p = (Get-Content -LiteralPath $txt -TotalCount 1).Trim()
            if ($p -and (Test-Path $p)) { return $p }
        }
    }
    foreach ($root in @($env:ProgramFiles, ${env:ProgramFiles(x86)})) {
        if (-not $root) { continue }
        foreach ($edition in @("TheSkyX Professional Edition", "TheSky Professional Edition 64")) {
            $p = Join-Path $root "Software Bisque\$edition"
            if (Test-Path $p) { return $p }
        }
    }
    return $null
}

if (-not $TsxPath) { $TsxPath = Find-TheSkyX }
if (-not $TsxPath -or -not (Test-Path $TsxPath)) {
    Fail "Couldn't find TheSkyX. Start it once so it records its location, or run: .\install.ps1 -TsxPath '<TheSkyX folder>'"
}

$common = Join-Path $TsxPath "Resources\Common"
if (Test-Path (Join-Path $common "PlugIns64")) {
    $pluginDir = Join-Path $common "PlugIns64\$PluginSubdir"
} elseif (Test-Path (Join-Path $common "PlugIns")) {
    Fail "$TsxPath looks like 32-bit TheSkyX (no PlugIns64 folder). This plugin is 64-bit only."
} else {
    Fail "No PlugIns64 folder under $common. Is that a TheSkyX install?"
}
$listDir = Join-Path $common "Miscellaneous Files"
if (-not (Test-Path $listDir)) { Fail "Missing folder: $listDir" }

# -- Elevate if we can't write there -------------------------------------------
$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()
           ).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $isAdmin) {
    $probe = Join-Path $listDir (".x2probe-" + [guid]::NewGuid())
    try { New-Item -ItemType File -Path $probe -ErrorAction Stop | Out-Null; Remove-Item $probe; $canWrite = $true }
    catch { $canWrite = $false }
    if (-not $canWrite) {
        Write-Host "TheSkyX is under a protected folder; asking for administrator rights..."
        $argList = @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$($MyInvocation.MyCommand.Path)`"",
                     '-TsxPath', "`"$TsxPath`"", '-Elevated')
        if ($Uninstall) { $argList += '-Uninstall' }
        $p = Start-Process powershell.exe -Verb RunAs -ArgumentList $argList -Wait -PassThru
        exit $p.ExitCode
    }
}

# -- Uninstall -----------------------------------------------------------------
if ($Uninstall) {
    Write-Host "Removing the $PluginName plugin from $TsxPath ..."
    foreach ($f in @((Join-Path $pluginDir $LibName), (Join-Path $pluginDir $UiFile),
                     (Join-Path $listDir $ListFile), (Join-Path $listDir $ListFile64))) {
        if (Test-Path -LiteralPath $f) { Remove-Item -LiteralPath $f -Force; Write-Host "  removed $f" }
    }
    Write-Host "Done. Restart TheSkyX."
    Finish 0
}

# -- Install -------------------------------------------------------------------
foreach ($f in @($LibName, $UiFile, $ListFile)) {
    if (-not (Test-Path -LiteralPath (Join-Path $ScriptDir $f))) { Fail "$f not found next to this script." }
}

Write-Host "Installing the $PluginName plugin into $TsxPath ..."
New-Item -ItemType Directory -Force -Path $pluginDir | Out-Null

$copies = @(
    @{ Src = $LibName;  Dst = (Join-Path $pluginDir $LibName) },
    @{ Src = $UiFile;   Dst = (Join-Path $pluginDir $UiFile) },
    @{ Src = $ListFile; Dst = (Join-Path $listDir $ListFile) },
    @{ Src = $ListFile; Dst = (Join-Path $listDir $ListFile64) }
)
foreach ($c in $copies) {
    try {
        Copy-Item -LiteralPath (Join-Path $ScriptDir $c.Src) -Destination $c.Dst -Force
    } catch {
        Fail "Couldn't write $($c.Dst). If TheSkyX is running, close it and try again. ($($_.Exception.Message))"
    }
    # Drop the "downloaded from the internet" mark so Windows doesn't block the DLL.
    Unblock-File -LiteralPath $c.Dst -ErrorAction SilentlyContinue
    Write-Host "  -> $($c.Dst)"
}

Write-Host ""
Write-Host "Installed." -ForegroundColor Green
Write-Host "Restart TheSkyX, then choose $PluginName under $DeviceMenu."
Finish 0

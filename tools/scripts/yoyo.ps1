# Build, flash and update helpers behind the .bat files in tools/

param(
    [Parameter(Mandatory = $true)]
    [ValidateSet("Build", "BuildAndFlash", "Update")]
    [string]$Action
)

. (Join-Path $PSScriptRoot "common.ps1")

# Kept apart from the build/Debug and build/Release folders that VS Code configures, so the two never share a CMake cache
$BuildDir = Join-Path $RepoRoot "build\tools"
$BuildType = "Release"
$Binary = Join-Path $BuildDir "mx.bin"

# STM32 system bootloader
$DfuId = "0483:df11"
$DfuPnpId = "VID_0483&PID_DF11"

# Board USB console
$ConsolePnpId = "VID_1209&PID_0001"

# Set once the user has been told to slide the boot switch left, so they can be told to slide it back
$script:BootSwitchLeft = $false

# ---------------------------------------------------------------- prerequisites

function Get-Git {
    Write-Step "Checking for Git"
    $git = Find-Git
    if (-not $git) {
        Stop-WithError "Git is not installed.`n$InstallHint"
    }
    # The build looks Git up on PATH to stamp the commit into the firmware
    $env:Path = (Split-Path $git) + ";" + $env:Path
    Write-Ok $git
    return $git
}

function Get-Toolchain {
    Write-Step "Checking for the compiler tools"
    $tools = Find-Toolchain
    $missing = @(Get-MissingTools $tools)
    if ($missing.Count -gt 0) {
        Stop-WithError "These compiler tools are not installed: $($missing -join ", ")`n$InstallHint"
    }
    foreach ($name in @("Gcc", "CMake", "Ninja")) {
        Write-Ok $tools[$name]
    }
    # The toolchain file calls the compiler by name, so its folder has to be on PATH
    $env:Path = (Split-Path $tools.Gcc) + ";" + (Split-Path $tools.Ninja) + ";" + (Split-Path $tools.CMake) + ";" + $env:Path
    return $tools
}

function Get-DfuUtil {
    Write-Step "Checking for dfu-util"
    $dfu = Find-DfuUtil
    if (-not $dfu) {
        Stop-WithError "dfu-util is not installed.`n$InstallHint"
    }
    Write-Ok $dfu
    return $dfu
}

# ---------------------------------------------------------------- build

function Invoke-Configure($Tools) {
    $toolchainFile = (Join-Path $RepoRoot "cmake\gcc-arm-none-eabi.cmake") -replace '\\', '/'
    $arguments = @(
        "-S", $RepoRoot,
        "-B", $BuildDir,
        "-G", "Ninja",
        "-DCMAKE_MAKE_PROGRAM=$($Tools.Ninja -replace '\\', '/')",
        "-DCMAKE_TOOLCHAIN_FILE=$toolchainFile",
        "-DCMAKE_BUILD_TYPE=$BuildType",
        # Always the flight application, whatever an earlier configure of this folder selected
        "-DEXPERIMENT=",
        "-DCALIBRATION_BENCH=OFF",
        # The toolchain file appends to these, so clearing them stops the flags piling up across configures
        "-DCMAKE_C_FLAGS=",
        "-DCMAKE_CXX_FLAGS="
    )
    return Invoke-Tool $Tools.CMake $arguments -Echo
}

function Invoke-Build {
    Assert-ProjectFolder
    Get-Git | Out-Null
    $tools = Get-Toolchain

    Write-Step "Preparing the build ($BuildType)"
    Invoke-Configure $tools | Out-Null
    if ($script:ToolExitCode -ne 0) {
        # A cache left by different tool versions or a moved folder cannot be reconfigured in place
        Write-Note "Preparing failed. Retrying with a clean build folder."
        if (Test-Path $BuildDir) {
            Remove-Item -Recurse -Force $BuildDir
        }
        Invoke-Configure $tools | Out-Null
        if ($script:ToolExitCode -ne 0) {
            Stop-WithError @"
The build could not be prepared (CMake failed). The messages above say why.

If you recently installed or updated the compiler tools, restart the computer
and try again. If it still fails, send the messages above to a developer.
"@
        }
    }

    Write-Step "Compiling the firmware"
    $output = Invoke-Tool $tools.CMake @("--build", $BuildDir) -Echo
    if ($script:ToolExitCode -ne 0) {
        $errors = @($output | Where-Object { $_ -match '(error|Error)[: ]|undefined reference' } | Select-Object -First 15)
        $summary = if ($errors.Count -gt 0) {
            "The first errors were:`n  " + ($errors -join "`n  ")
        } else {
            "Scroll up to the first line containing 'error' to see the cause."
        }
        Stop-WithError @"
The firmware did not compile.

$summary

If you did not change any code, run "Update from GitHub" in case the fix is
already there, otherwise send these messages to a developer.
"@
    }
    if (-not (Test-Path $Binary)) {
        Stop-WithError "The build reported success but did not produce $Binary"
    }
    Write-Ok "Firmware: $Binary"
}

# ---------------------------------------------------------------- flash

function Get-DfuDeviceCount([string]$Dfu) {
    $lines = Invoke-Tool $Dfu @("-l")
    $devices = @{}
    foreach ($line in $lines) {
        if ($line -notmatch "Found DFU: \[$DfuId\]") {
            continue
        }
        # dfu-util prints one line per memory region, so lines are grouped by device
        if ($line -match 'serial="([^"]*)"' -and $Matches[1] -ne "UNKNOWN") {
            $devices[$Matches[1]] = $true
        } elseif ($line -match 'path="([^"]*)"') {
            $devices[$Matches[1]] = $true
        } else {
            $devices[$line] = $true
        }
    }
    return $devices.Count
}

function Get-PnpDevices([string]$HardwareId) {
    return @(Get-CimInstance Win32_PnPEntity | Where-Object { $_.PNPDeviceID -like "USB\$HardwareId*" })
}

function Wait-ForDfu([string]$Dfu, [int]$Seconds) {
    $deadline = (Get-Date).AddSeconds($Seconds)
    while ((Get-Date) -lt $deadline) {
        if ((Get-DfuDeviceCount $Dfu) -gt 0) {
            return $true
        }
        Start-Sleep -Milliseconds 500
    }
    return $false
}

# Asks running firmware to jump to the bootloader over its USB console. False when there is no single console or the board never reached DFU
function Request-DfuOverConsole([string]$Dfu) {
    $consoles = @(Get-PnpDevices $ConsolePnpId | Where-Object { $_.Name -match '\((COM\d+)\)' } | ForEach-Object {
        [void]($_.Name -match '\((COM\d+)\)')
        $Matches[1]
    })
    if ($consoles.Count -ne 1) {
        return $false
    }
    Write-Note "Found the board's console on $($consoles[0]), asking it to enter flashing mode."
    $port = $null
    try {
        $port = New-Object System.IO.Ports.SerialPort $consoles[0], 115200
        $port.DtrEnable = $true
        $port.WriteTimeout = 1000
        $port.Open()
        $port.Write("dfu`r`n")
        Start-Sleep -Milliseconds 300
        $port.Close()
    } catch {
        # The port disappears mid-write once the board has jumped, so only a failed open matters
        if ($port -and -not $port.IsOpen -and ($_.Exception.Message -match 'denied|in use')) {
            Write-Note "$($consoles[0]) is in use by another program. Close any serial monitor and try again."
        }
    }
    return Wait-ForDfu $Dfu 15
}

function Assert-OneDfuDevice([string]$Dfu) {
    $count = Get-DfuDeviceCount $Dfu
    if ($count -gt 1) {
        Stop-WithError "$count boards are in flashing (DFU) mode. Unplug all but the one you want to flash and run the script again.$(Get-BootSwitchReminder)"
    }
    return $count -eq 1
}

# Appended to messages shown after the user may have slid the boot switch left
function Get-BootSwitchReminder {
    if ($script:BootSwitchLeft) {
        return "`n`nSlide the boot switch back to the right when you are done, so the board starts normally."
    }
    return ""
}

function Enter-Dfu([string]$Dfu) {
    Write-Step "Looking for the board"
    if (Assert-OneDfuDevice $Dfu) {
        Write-Ok "Board is in flashing (DFU) mode"
        return
    }
    if ((Request-DfuOverConsole $Dfu) -and (Assert-OneDfuDevice $Dfu)) {
        Write-Ok "Board is in flashing (DFU) mode"
        return
    }
    # TODO: Set up hands-free flashing of the flight firmware through its USB console
    while ($true) {
        Write-Host ""
        Write-Host "    The board needs to be put into flashing (DFU) mode:" -ForegroundColor Yellow
        Write-Host "      1. Make sure the board is plugged in over USB."
        Write-Host "      2. Slide the boot switch left."
        Write-Host "      3. Press reset."
        $script:BootSwitchLeft = $true
        $answer = Read-Host "    Press Enter when done, or type Q then Enter to give up"
        if ($answer -match '^\s*q') {
            Stop-WithError "Flashing cancelled. The firmware was built but not sent to the board.$(Get-BootSwitchReminder)"
        }
        if ((Wait-ForDfu $Dfu 10) -and (Assert-OneDfuDevice $Dfu)) {
            Write-Ok "Board is in flashing (DFU) mode"
            return
        }
        if ((Get-PnpDevices $DfuPnpId).Count -gt 0) {
            Stop-WithError @"
Windows can see the board in flashing mode ("STM32 BOOTLOADER"), but dfu-util
cannot talk to it. This needs a one-time driver install:
  1. Download Zadig from https://zadig.akeo.ie/ and run it.
  2. Choose Options > List All Devices.
  3. Pick "STM32 BOOTLOADER" from the list.
  4. Make sure WinUSB is selected on the right, then click Install Driver
     (or Replace Driver).
  5. Run this script again.$(Get-BootSwitchReminder)
"@
        }
        Write-Note "The board was not found in flashing mode. Check the USB cable (some cables only carry power) and try again."
    }
}

function Invoke-Flash {
    $dfu = Get-DfuUtil
    Enter-Dfu $dfu

    Write-Step "Sending the firmware to the board"
    $output = Invoke-Tool $dfu @("-d", $DfuId, "-a", "0", "-s", "0x08000000:leave", "-D", $Binary) -Echo
    # The leave request after a good download often reports an error, so the download line decides
    if (-not ($output -match "File downloaded successfully")) {
        Stop-WithError @"
Sending the firmware failed. The messages above say why.

Put the board back into flashing mode and run the script again.
If it keeps failing, try another USB cable or port.$(Get-BootSwitchReminder)
"@
    }
    Write-Ok "Firmware written. The board restarts into the new firmware."
    if ($script:BootSwitchLeft) {
        Write-Host ""
        Write-Host "    Now slide the boot switch back to the right, so the board starts normally next time." -ForegroundColor Yellow
    }
}

# ---------------------------------------------------------------- update

function Invoke-Git([string]$Git, [string[]]$Arguments, [switch]$Echo) {
    $output = Invoke-Tool $Git (@("-C", $RepoRoot) + $Arguments) -Echo:$Echo
    if (($output -join "`n") -match "dubious ownership") {
        Write-Note "Git does not trust this folder because it is owned by another Windows user."
        $safePath = $RepoRoot -replace '\\', '/'
        if (Read-YesNo "Tell Git to trust this folder?") {
            Invoke-Tool $Git @("config", "--global", "--add", "safe.directory", $safePath) | Out-Null
            $output = Invoke-Tool $Git (@("-C", $RepoRoot) + $Arguments) -Echo:$Echo
        } else {
            Stop-WithError "Git refused to work in this folder. Run this, then try again:`n    git config --global --add safe.directory `"$safePath`""
        }
    }
    return $output
}

function Invoke-Update {
    $git = Get-Git

    Write-Step "Checking this copy of the project"
    Invoke-Git $git @("rev-parse", "--is-inside-work-tree") | Out-Null
    if ($script:ToolExitCode -ne 0) {
        Stop-WithError @"
This folder is not linked to GitHub, so it cannot be updated (it was probably
downloaded as a .zip). Get a linked copy instead by running this in a new folder:
    git clone $RepoUrl
"@
    }
    $upstream = (Invoke-Git $git @("rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{u}") | Select-Object -First 1)
    if ($script:ToolExitCode -ne 0) {
        Stop-WithError "The current branch is not linked to a branch on GitHub, so there is nothing to update from. Ask a developer to set it up."
    }
    Write-Ok "Updates come from $upstream"

    # Untracked files are left alone, since Git refuses to overwrite them anyway
    $changed = @(Invoke-Git $git @("status", "--porcelain", "--untracked-files=no") | Where-Object { $_.Trim() })
    if ($changed.Count -gt 0) {
        Write-Note "These files have been changed on this computer:"
        $changed | Select-Object -First 20 | ForEach-Object { Write-Host "      $_" }
        if ($changed.Count -gt 20) {
            Write-Host "      ... and $($changed.Count - 20) more"
        }
        Write-Note "They have to be set aside before updating. They are kept, not deleted."
        if (-not (Read-YesNo "Set these changes aside and continue?")) {
            Stop-WithError "Update cancelled. Nothing was changed."
        }
        $label = "Set aside by update script on " + (Get-Date -Format "yyyy-MM-dd HH:mm")
        Invoke-Git $git @("stash", "push", "-m", $label) -Echo | Out-Null
        if ($script:ToolExitCode -ne 0) {
            Stop-WithError "Your changes could not be set aside, so the update was stopped. Nothing was changed."
        }
        Write-Ok "Changes saved as `"$label`". A developer can restore them with: git stash pop"
    }

    Write-Step "Downloading updates from GitHub"
    Invoke-Git $git @("fetch", "--prune") -Echo | Out-Null
    if ($script:ToolExitCode -ne 0) {
        Stop-WithError @"
Could not reach GitHub. Check the internet connection and try again.
If you are on a school or work network, it may be blocking GitHub.
"@
    }

    $behind = [int](Invoke-Git $git @("rev-list", "--count", "HEAD..@{u}") | Select-Object -First 1)
    $ahead = [int](Invoke-Git $git @("rev-list", "--count", "@{u}..HEAD") | Select-Object -First 1)
    if ($behind -eq 0) {
        Write-Ok "Already up to date."
        return
    }
    if ($ahead -gt 0) {
        Stop-WithError @"
This copy has $ahead saved change(s) (commits) that are not on GitHub, and GitHub
has $behind new one(s). They cannot be combined automatically, so nothing was changed.
Ask a developer to merge them.
"@
    }

    Write-Host "    New changes:"
    Invoke-Git $git @("log", "--oneline", "--no-decorate", "HEAD..@{u}") | Select-Object -First 30 | ForEach-Object { Write-Host "      $_" }
    Invoke-Git $git @("merge", "--ff-only", "@{u}") -Echo | Out-Null
    if ($script:ToolExitCode -ne 0) {
        Stop-WithError @"
The update could not be applied. The messages above say why.
A file in the way usually means a new file from GitHub has the same name as a
file you created; move that file somewhere else and run the script again.
"@
    }
    Write-Ok "Updated to the latest version ($behind new change(s))."
}

# ---------------------------------------------------------------- main

Invoke-Main {
    switch ($Action) {
        "Build" {
            Invoke-Build
        }
        "BuildAndFlash" {
            Invoke-Build
            Invoke-Flash
        }
        "Update" {
            Invoke-Update
        }
    }
}

# Shared output, tool lookup and error handling for the scripts in tools/

$ErrorActionPreference = "Stop"
Set-StrictMode -Version 2

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$RepoUrl = "https://github.com/deltaqyto/RocketryYoYo.git"
$DfuUtilDir = Join-Path $RepoRoot "tools\dfu-util"
$InstallHint = "Double-click tools\install.bat to install it, then run this script again."

# Preferred over any other installed version, since these are the versions the project is set up with
$BundleVersions = @{
    "gnu-tools-for-stm32" = "14.3.1+st.2"
    "cmake" = "4.0.1+st.3"
    "ninja" = "1.13.1+st.1"
}

# Any python in the same series is accepted
$PythonVersion = "3.14.10"
$PythonSeries = "3.14"
$GroundDir = Join-Path $RepoRoot "ground_station"
$VenvDir = Join-Path $GroundDir ".venv"
$VenvPython = Join-Path $VenvDir "Scripts\python.exe"
# Holds the hash of the requirements.txt last installed into the environment
$PackageStamp = Join-Path $VenvDir "requirements.sha256"

# ---------------------------------------------------------------- output

function Write-Step([string]$Text) {
    Write-Host ""
    Write-Host "==> $Text" -ForegroundColor Cyan
}

function Write-Ok([string]$Text) {
    Write-Host "    OK  $Text" -ForegroundColor Green
}

function Write-Note([string]$Text) {
    Write-Host "    $Text" -ForegroundColor Yellow
}

# Thrown for problems the user can fix, so the message is shown without a PowerShell stack trace
function Stop-WithError([string]$Message) {
    $exception = New-Object System.Exception $Message
    $exception.Data["Friendly"] = $true
    throw $exception
}

function Read-YesNo([string]$Question) {
    while ($true) {
        $answer = Read-Host "    $Question [Y/N]"
        if ($answer -match '^\s*(y|yes)\s*$') {
            return $true
        }
        if ($answer -match '^\s*(n|no)\s*$') {
            return $false
        }
        Write-Host "    Please type Y or N, then press Enter."
    }
}

# Runs $Body and prints a success or failure banner. The exit code is 0 on success and 1 on failure
function Invoke-Main([scriptblock]$Body) {
    try {
        & $Body
        Write-Host ""
        Write-Host "==================== SUCCESS ====================" -ForegroundColor Green
        exit 0
    } catch {
        Write-Host ""
        Write-Host "==================== FAILED =====================" -ForegroundColor Red
        if ($_.Exception.Data.Contains("Friendly")) {
            Write-Host $_.Exception.Message -ForegroundColor Red
        } else {
            Write-Host "Something unexpected went wrong. Send this to a developer:" -ForegroundColor Red
            Write-Host ($_ | Out-String)
            Write-Host $_.ScriptStackTrace
        }
        exit 1
    }
}

# ---------------------------------------------------------------- running programs

$script:ToolExitCode = 0

# Runs a program and returns its output lines as strings, with -Echo also printing them as they arrive. The exit code is left in $script:ToolExitCode
function Invoke-Tool {
    param(
        [string]$Exe,
        [string[]]$Arguments = @(),
        [switch]$Echo
    )
    # Native stderr turns into terminating errors under "Stop", and tools like git and dfu-util print progress there
    $previous = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    try {
        $lines = @(& $Exe @Arguments 2>&1 | ForEach-Object {
            $line = "$_"
            if ($Echo) {
                Write-Host $line
            }
            $line
        })
        $script:ToolExitCode = $LASTEXITCODE
    } finally {
        $ErrorActionPreference = $previous
    }
    return $lines
}

function Find-FirstFile([string[]]$Patterns) {
    foreach ($pattern in $Patterns) {
        $found = Get-Item -Path $pattern -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($found) {
            return $found.FullName
        }
    }
    return $null
}

# ---------------------------------------------------------------- project

function Assert-ProjectFolder {
    if (-not (Test-Path (Join-Path $RepoRoot "CMakeLists.txt"))) {
        Stop-WithError @"
The project files were not found next to this tools folder.
Looked in: $RepoRoot

If you opened this from inside a .zip file, extract the whole zip to a folder first
and run the script from there. Better still, get the project with Git so it can be updated:
    git clone $RepoUrl
"@
    }
}

# ---------------------------------------------------------------- finding tools

function Find-Git {
    $onPath = Get-Command git.exe -ErrorAction SilentlyContinue
    if ($onPath) {
        return $onPath.Source
    }
    return Find-FirstFile @(
        "$env:ProgramFiles\Git\cmd\git.exe",
        "${env:ProgramFiles(x86)}\Git\cmd\git.exe",
        "$env:LOCALAPPDATA\Programs\Git\cmd\git.exe"
    )
}

function Get-BundleRoot {
    if ($env:CUBE_BUNDLE_PATH) {
        return $env:CUBE_BUNDLE_PATH
    }
    return Join-Path $env:LOCALAPPDATA "stm32cube\bundles"
}

# Finds an exe inside an STM32Cube bundle, preferring the project's pinned version and then the newest
function Find-BundleTool([string]$Bundle, [string]$Exe) {
    $folder = Join-Path (Get-BundleRoot) $Bundle
    if (-not (Test-Path $folder)) {
        return $null
    }
    $pinned = Join-Path $folder "$($BundleVersions[$Bundle])\bin\$Exe"
    if (Test-Path $pinned) {
        return $pinned
    }
    $versions = Get-ChildItem -Path $folder -Directory | Sort-Object -Descending {
        $parsed = $null
        if ([version]::TryParse(($_.Name -split '\+')[0], [ref]$parsed)) {
            $parsed
        } else {
            [version]"0.0"
        }
    }
    foreach ($version in $versions) {
        $candidate = Join-Path $version.FullName "bin\$Exe"
        if (Test-Path $candidate) {
            return $candidate
        }
    }
    return $null
}

function Find-BuildTool([string]$Bundle, [string]$Exe, [string]$CltFolder, [string[]]$OtherPatterns) {
    $found = Find-BundleTool $Bundle $Exe
    if ($found) {
        return $found
    }
    # STM32CubeCLT, ST's standalone command line toolset
    $found = Find-FirstFile @("C:\ST\STM32CubeCLT*\$CltFolder\bin\$Exe")
    if ($found) {
        return $found
    }
    $onPath = Get-Command $Exe -ErrorAction SilentlyContinue
    if ($onPath) {
        return $onPath.Source
    }
    return Find-FirstFile $OtherPatterns
}

# Paths of the compiler tools, with $null for any that are not installed
function Find-Toolchain {
    return @{
        Gcc = Find-BuildTool "gnu-tools-for-stm32" "arm-none-eabi-gcc.exe" "GNU-tools-for-STM32" @(
            "$env:ProgramFiles\Arm GNU Toolchain arm-none-eabi\*\bin\arm-none-eabi-gcc.exe",
            "${env:ProgramFiles(x86)}\Arm GNU Toolchain arm-none-eabi\*\bin\arm-none-eabi-gcc.exe"
        )
        CMake = Find-BuildTool "cmake" "cmake.exe" "CMake" @("$env:ProgramFiles\CMake\bin\cmake.exe")
        Ninja = Find-BuildTool "ninja" "ninja.exe" "Ninja" @()
    }
}

# Names of the tools that Find-Toolchain could not find
function Get-MissingTools($Tools) {
    $missing = @()
    if (-not $Tools.Gcc) {
        $missing += "ARM compiler (arm-none-eabi-gcc)"
    }
    if (-not $Tools.CMake) {
        $missing += "CMake"
    }
    if (-not $Tools.Ninja) {
        $missing += "Ninja"
    }
    return $missing
}

function Find-VsCode {
    $onPath = Get-Command code.cmd -ErrorAction SilentlyContinue
    if ($onPath) {
        return $onPath.Source
    }
    return Find-FirstFile @(
        "$env:LOCALAPPDATA\Programs\Microsoft VS Code\bin\code.cmd",
        "$env:ProgramFiles\Microsoft VS Code\bin\code.cmd"
    )
}

function Find-DfuUtil {
    $found = Find-FirstFile @(Join-Path $DfuUtilDir "dfu-util.exe")
    if ($found) {
        return $found
    }
    $onPath = Get-Command dfu-util.exe -ErrorAction SilentlyContinue
    if ($onPath) {
        return $onPath.Source
    }
    return $null
}

# ---------------------------------------------------------------- node

function Find-Node {
    $onPath = Get-Command node.exe -ErrorAction SilentlyContinue
    if ($onPath) {
        return $onPath.Source
    }
    return Find-FirstFile @(
        "$env:ProgramFiles\nodejs\node.exe",
        "${env:ProgramFiles(x86)}\nodejs\node.exe",
        "$env:LOCALAPPDATA\Programs\nodejs\node.exe"
    )
}

# ---------------------------------------------------------------- python

# The interpreter's x.y.z, or $null if it does not run
function Get-PythonVersion([string]$Exe, [string[]]$Prefix = @()) {
    # Spaces and quotes are mangled on the way to a native program, so the script avoids both
    $lines = @(Invoke-Tool $Exe ($Prefix + @("-c", "import sys;print(*sys.version_info[:3],sep=chr(46))")))
    if ($script:ToolExitCode -ne 0 -or $lines.Count -eq 0) {
        return $null
    }
    return $lines[-1].Trim()
}

function Test-PythonSeries([string]$Exe) {
    return (Get-PythonVersion $Exe) -like "$PythonSeries.*"
}

# Path of an installed Python $PythonSeries, or $null
function Find-Python {
    $candidates = @(
        "$env:LOCALAPPDATA\Programs\Python\Python314\python.exe",
        "$env:ProgramFiles\Python314\python.exe"
    )
    # The WindowsApps python.exe is a Microsoft Store shortcut, not an interpreter
    $candidates += @(Get-Command python.exe -All -ErrorAction SilentlyContinue | Where-Object { $_.Source -notmatch '\\WindowsApps\\' } | ForEach-Object { $_.Source })
    $launcher = Get-Command py.exe -ErrorAction SilentlyContinue
    if ($launcher) {
        $lines = @(Invoke-Tool $launcher.Source @("-3.14", "-c", "import sys;print(sys.executable)"))
        if ($script:ToolExitCode -eq 0 -and $lines.Count -gt 0) {
            $candidates += $lines[-1].Trim()
        }
    }
    foreach ($candidate in $candidates) {
        if ((Test-Path $candidate) -and (Test-PythonSeries $candidate)) {
            return $candidate
        }
    }
    return $null
}

# False when the environment is missing, broken, or runs on another interpreter
function Test-GroundVenv {
    if (-not (Test-Path $VenvPython)) {
        return $false
    }
    return Test-PythonSeries $VenvPython
}

# Installs requirements.txt into the environment if it has changed since the last install. False if pip failed
function Sync-GroundPackages {
    $requirements = Join-Path $GroundDir "requirements.txt"
    $hash = (Get-FileHash -Path $requirements -Algorithm SHA256).Hash
    if ((Test-Path $PackageStamp) -and ((Get-Content -Path $PackageStamp -Raw).Trim() -eq $hash)) {
        return $true
    }
    Invoke-Tool $VenvPython @("-m", "pip", "install", "--disable-pip-version-check", "-r", $requirements) -Echo | Out-Null
    if ($script:ToolExitCode -ne 0) {
        return $false
    }
    Set-Content -Path $PackageStamp -Value $hash -Encoding ascii
    return $true
}

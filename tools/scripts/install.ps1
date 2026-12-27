# Installs everything the build, flash, update and ground station scripts need

. (Join-Path $PSScriptRoot "common.ps1")

$CubeExtension = "stmicroelectronics.stm32-vscode-extension"
$DfuUtilUrl = "https://dfu-util.sourceforge.net/releases/dfu-util-0.11-binaries.tar.xz"

# Picks up PATH changes made by an installer that ran during this session
function Update-SessionPath {
    $machine = [Environment]::GetEnvironmentVariable("Path", "Machine")
    $user = [Environment]::GetEnvironmentVariable("Path", "User")
    $env:Path = "$machine;$user"
}

# True once the package is installed. Asks first, since winget may raise a Windows permission prompt
function Install-WithWinget([string]$Id, [string]$Name, [string]$Version = "") {
    if (-not (Get-Command winget.exe -ErrorAction SilentlyContinue)) {
        Write-Note "The Windows package installer (winget) is not available, so $Name has to be installed by hand."
        return $false
    }
    if (-not (Read-YesNo "Install $Name now? Windows may ask for permission.")) {
        return $false
    }
    $arguments = @("install", "--id", $Id, "--exact", "--source", "winget", "--accept-package-agreements", "--accept-source-agreements")
    if ($Version) {
        $arguments += @("--version", $Version)
    }
    Invoke-Tool "winget.exe" $arguments -Echo | Out-Null
    Update-SessionPath
    if ($script:ToolExitCode -ne 0) {
        Write-Note "The installer reported a problem (code $script:ToolExitCode)."
        return $false
    }
    return $true
}

function Install-Git {
    Write-Step "Git"
    $git = Find-Git
    if (-not $git) {
        if (Install-WithWinget "Git.Git" "Git") {
            $git = Find-Git
        }
    }
    if (-not $git) {
        return $false
    }
    Write-Ok $git
    return $true
}

function Install-CubeExtension([string]$Code) {
    $installed = Invoke-Tool $Code @("--list-extensions")
    if ($installed -contains $CubeExtension) {
        Write-Ok "STM32Cube extension is installed"
        return
    }
    if (-not (Read-YesNo "Install the STM32Cube extension into VS Code now?")) {
        return
    }
    Invoke-Tool $Code @("--install-extension", $CubeExtension) -Echo | Out-Null
    if ($script:ToolExitCode -ne 0) {
        Write-Note "The extension did not install automatically. Install it by hand as described at the end."
    }
}

# The compiler tools come as STM32Cube bundles, which the VS Code extension downloads
function Install-Toolchain {
    Write-Step "Compiler tools (ARM GCC, CMake, Ninja)"
    $tools = Find-Toolchain
    $missing = @(Get-MissingTools $tools)
    if ($missing.Count -eq 0) {
        foreach ($name in @("Gcc", "CMake", "Ninja")) {
            Write-Ok $tools[$name]
        }
        return $true
    }
    Write-Note ("Missing: " + ($missing -join ", "))
    $code = Find-VsCode
    if (-not $code) {
        if (Install-WithWinget "Microsoft.VisualStudioCode" "VS Code") {
            $code = Find-VsCode
        }
    }
    if (-not $code) {
        return $false
    }
    Write-Ok "VS Code: $code"
    Install-CubeExtension $code
    if (Read-YesNo "Open this project in VS Code now so it can download the tools?") {
        Invoke-Tool $code @($RepoRoot) | Out-Null
        Write-Note "When VS Code offers to install the STM32Cube tools (bundles), accept and wait for it to finish."
    }
    return $false
}

function Install-DfuUtil {
    Write-Step "dfu-util"
    $dfu = Find-DfuUtil
    if ($dfu) {
        Write-Ok $dfu
        return $true
    }
    if (-not (Read-YesNo "Download dfu-util now?")) {
        return $false
    }
    $work = Join-Path $env:TEMP ("yoyo-dfu-util-" + [guid]::NewGuid())
    New-Item -ItemType Directory -Path $work | Out-Null
    try {
        # Windows PowerShell 5.1 does not offer TLS 1.2 by default, and SourceForge requires it
        [Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
        $archive = Join-Path $work "dfu-util.tar.xz"
        Write-Host "    Downloading $DfuUtilUrl"
        # The progress bar slows Invoke-WebRequest down many times over
        $ProgressPreference = "SilentlyContinue"
        Invoke-WebRequest -Uri $DfuUtilUrl -OutFile $archive -UseBasicParsing
        $tar = Join-Path $env:SystemRoot "System32\tar.exe"
        if (-not (Test-Path $tar)) {
            Write-Note "This version of Windows has no built-in tar, so the download cannot be unpacked automatically."
            return $false
        }
        Invoke-Tool $tar @("-xf", $archive, "-C", $work) -Echo | Out-Null
        if ($script:ToolExitCode -ne 0) {
            Write-Note "The download could not be unpacked."
            return $false
        }
        $exe = Get-ChildItem -Path $work -Recurse -Filter "dfu-util.exe" | Sort-Object { $_.Directory.Name -ne "win64" } | Select-Object -First 1
        if (-not $exe) {
            Write-Note "The download did not contain dfu-util.exe."
            return $false
        }
        # Copy the whole folder, since the exe may depend on DLLs beside it
        New-Item -ItemType Directory -Force -Path $DfuUtilDir | Out-Null
        Copy-Item -Path (Join-Path $exe.DirectoryName "*") -Destination $DfuUtilDir -Recurse -Force
    } catch {
        Write-Note "Downloading dfu-util failed: $($_.Exception.Message)"
        return $false
    } finally {
        Remove-Item -Recurse -Force -Path $work -ErrorAction SilentlyContinue
    }
    $dfu = Find-DfuUtil
    if (-not $dfu) {
        return $false
    }
    Write-Ok $dfu
    return $true
}

function Install-Python {
    Write-Step "Python $PythonSeries"
    $python = Find-Python
    if (-not $python) {
        if (Install-WithWinget "Python.Python.3.14" "Python $PythonVersion" $PythonVersion) {
            $python = Find-Python
        }
    }
    if (-not $python) {
        return $null
    }
    Write-Ok $python
    return $python
}

function Install-GroundStation([string]$Python) {
    Write-Step "Ground station packages"
    if (-not (Test-GroundVenv)) {
        # Rebuilt from scratch, since an environment cannot be moved onto another interpreter
        if (Test-Path $VenvDir) {
            Remove-Item -Recurse -Force -Path $VenvDir
        }
        Invoke-Tool $Python @("-m", "venv", $VenvDir) -Echo | Out-Null
        if ($script:ToolExitCode -ne 0 -or -not (Test-GroundVenv)) {
            Write-Note "The Python environment could not be created."
            return $false
        }
    }
    if (-not (Sync-GroundPackages)) {
        Write-Note "The packages did not install."
        return $false
    }
    Write-Ok $VenvDir
    return $true
}

function Install-Node {
    Write-Step "Node.js"
    $node = Find-Node
    if (-not $node) {
        if (Install-WithWinget "OpenJS.NodeJS.LTS" "Node.js LTS") {
            $node = Find-Node
        }
    }
    if (-not $node) {
        return $false
    }
    Write-Ok $node
    return $true
}

# Installs the webui packages the ground station launch scripts need
function Install-WebUIPackages([string]$Node) {
    Write-Step "Ground station web interface packages"
    $webui = Join-Path $GroundDir "webui"
    if (Test-Path (Join-Path $webui "node_modules")) {
        Write-Ok $webui
        return $true
    }
    $npm = Get-Command npm.cmd -ErrorAction SilentlyContinue
    if (-not $npm) {
        $npmPath = Join-Path (Split-Path $Node) "npm.cmd"
        if (Test-Path $npmPath) {
            $npm = @{ Source = $npmPath }
        }
    }
    if (-not $npm) {
        return $false
    }
    Push-Location $webui
    try {
        Invoke-Tool $npm.Source @("install") -Echo | Out-Null
        if ($script:ToolExitCode -ne 0) {
            return $false
        }
    } finally {
        Pop-Location
    }
    Write-Ok $webui
    return $true
}

$GitHelp = @"
Git:
  Install it from https://git-scm.com/download/win (the default options are fine).
"@

$ToolchainHelp = @"
Compiler tools (they come with the STM32Cube extension for VS Code):
  1. Install VS Code from https://code.visualstudio.com/
  2. In VS Code, open Extensions (Ctrl+Shift+X), search for
     "STM32Cube for Visual Studio Code" by STMicroelectronics and install it.
  3. Use File > Open Folder and open:
     $RepoRoot
  4. When VS Code offers to install the STM32Cube tools (bundles) for this
     project, accept and wait for it to finish.
  Experienced users can instead install the Arm GNU Toolchain, CMake and Ninja
  and put them on PATH.
"@

$DfuUtilHelp = @"
dfu-util:
  1. Download dfu-util-0.11-binaries.tar.xz from
     https://dfu-util.sourceforge.net/releases/
  2. Extract it (7-Zip from https://www.7-zip.org/ can open .tar.xz files).
  3. Create this folder:
     $DfuUtilDir
  4. Copy everything from the extracted win64 folder into it, so that
     dfu-util.exe sits directly inside tools\dfu-util.
"@

$PythonHelp = @"
Python ${PythonVersion}:
  1. Download the Windows installer (64-bit) from
     https://www.python.org/downloads/release/python-$($PythonVersion -replace '\.', '')/
  2. Run it with the default options.
  3. Run install.bat again to set up the ground station packages.
"@

$NodeHelp = @"
Node.js:
  Install it from https://nodejs.org/ (the LTS installer with the default
  options), then run install.bat again.
"@

$WebUIHelp = @"
Ground station web interface packages:
  Check the internet connection and run install.bat again. If it still
  fails, send the messages above to a developer.
"@

$GroundStationHelp = @"
Ground station packages:
  Check the internet connection and run install.bat again. If it still
  fails, send the messages above to a developer.
"@

Invoke-Main {
    Assert-ProjectFolder
    $help = @()
    if (-not (Install-Git)) {
        $help += $GitHelp
    }
    if (-not (Install-Toolchain)) {
        $help += $ToolchainHelp
    }
    if (-not (Install-DfuUtil)) {
        $help += $DfuUtilHelp
    }
    $python = Install-Python
    if (-not $python) {
        $help += $PythonHelp
    } elseif (-not (Install-GroundStation $python)) {
        $help += $GroundStationHelp
    }
    $node = Install-Node
    if (-not $node) {
        $help += $NodeHelp
    } elseif (-not (Install-WebUIPackages $node)) {
        $help += $WebUIHelp
    }
    if ($help.Count -gt 0) {
        Stop-WithError ("Some software is still missing. Install it as described below, then run install.bat again to check.`n`n" + ($help -join "`n"))
    }
    Write-Host ""
    Write-Ok "Everything is installed."
}

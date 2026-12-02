@echo off
rem Run as one parsed block
(
    title Yoyo - Install required software
    "%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\install.ps1"
    echo.
    pause
    exit /b
)

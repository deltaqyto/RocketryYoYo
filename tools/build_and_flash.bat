@echo off
(
    title Yoyo - Build and flash
    "%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\yoyo.ps1" -Action BuildAndFlash
    echo.
    pause
    exit /b
)

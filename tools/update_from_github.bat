@echo off
(
    title Yoyo - Update from GitHub
    "%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\yoyo.ps1" -Action Update
    echo.
    pause
    exit /b
)

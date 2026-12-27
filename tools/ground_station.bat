@echo off
(
    title Yoyo - Ground station
    "%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\yoyo.ps1" -Action GroundStation
    echo.
    pause
    exit /b
)

@echo off
rem Launch the YoYo ground station:
rem FastAPI backend on http://127.0.0.1:8383
rem Vite dev server on http://127.0.0.1:5173

setlocal
title Yoyo - WebUI
cd /d "%~dp0"

where npm >nul 2>nul
if errorlevel 1 (
    echo npm not found on PATH - install Node.js first.
    pause
    exit /b 1
)

if not exist .venv\Scripts\python.exe (
    echo The ground station Python environment was not found - run install.bat first.
    pause
    exit /b 1
)

if not exist webui\node_modules (
    echo Installing dependencies...
    pushd webui
    call npm install
    if errorlevel 1 (
        echo npm install failed.
        pause
        exit /b 1
    )
    popd
)

start "Yoyo - Ground station backend" cmd /k "title Yoyo - Ground station backend && .venv\Scripts\python.exe -m yoyo_ground"

cd webui

echo Starting Vite dev server on http://127.0.0.1:5173 ...
call npm run dev

echo.
pause
endlocal

@echo off
rem Installe PX4 SITL + agent XRCE + px4_msgs dans Ubuntu 24.04 (WSL). Long : 20 a 40 min.
cd /d "%~dp0..\.."
set DISTRO=Ubuntu
wsl -d Ubuntu-24.04 -e true >nul 2>&1 && set DISTRO=Ubuntu-24.04
for /f "delims=" %%p in ('wsl -d %DISTRO% wslpath -a "%CD%"') do set REPO=%%p
wsl -d %DISTRO% bash -lc "bash '%REPO%/scripts/setup_px4.sh'"
pause

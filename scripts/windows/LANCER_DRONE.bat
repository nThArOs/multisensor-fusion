@echo off
rem Lance la simulation du drone d'inspection (fenetres Gazebo et RViz via WSLg).
cd /d "%~dp0..\.."
set DISTRO=Ubuntu
wsl -d Ubuntu-24.04 -e true >nul 2>&1 && set DISTRO=Ubuntu-24.04
for /f "delims=" %%p in ('wsl -d %DISTRO% wslpath -a "%CD%"') do set REPO=%%p
wsl -d %DISTRO% bash -lc "bash '%REPO%/scripts/run_inspection.sh'"
pause

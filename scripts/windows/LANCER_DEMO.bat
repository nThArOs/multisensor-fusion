@echo off
setlocal
cd /d "%~dp0..\.."
set DISTRO=
wsl -d Ubuntu-24.04 -e true >nul 2>&1 && set DISTRO=Ubuntu-24.04
if not defined DISTRO (
  for /f "delims=" %%c in ('wsl -d Ubuntu -e lsb_release -cs 2^>nul') do if "%%c"=="noble" set DISTRO=Ubuntu
)
if not defined DISTRO (
  echo Ubuntu 24.04 introuvable : lance d'abord INSTALLER_GAZEBO.bat.
  pause
  exit /b
)
echo Lancement de Gazebo + perception + RViz (fermer cette fenetre arrete tout)...
wsl -d %DISTRO% --cd "%CD%" -- bash scripts/run_demo.sh
pause

@echo off
setlocal
cd /d "%~dp0..\.."
echo ============================================================
echo  Installation ROS 2 Jazzy + Gazebo Harmonic dans WSL (Ubuntu 24.04)
echo ============================================================
call :find_distro
if not defined DISTRO (
  echo Ubuntu 24.04 introuvable dans WSL : installation...
  echo Une fenetre va te demander de creer ton utilisateur Linux.
  wsl --install -d Ubuntu-24.04
  echo.
  echo Une fois ton utilisateur cree, relance INSTALLER_GAZEBO.bat.
  pause
  exit /b
)
echo Distribution utilisee : %DISTRO%
echo Ton mot de passe Linux va etre demande (rien ne s'affiche quand tu le tapes, c'est normal).
echo.
wsl -d %DISTRO% --cd "%CD%" -- bash scripts/setup_wsl_ubuntu.sh
echo.
if errorlevel 1 (echo ECHEC : envoie logs\setup.log a Claude.) else (echo OK : lance maintenant LANCER_DEMO.bat)
pause
exit /b

:find_distro
set DISTRO=
wsl -d Ubuntu-24.04 -e true >nul 2>&1 && set DISTRO=Ubuntu-24.04 && exit /b
for /f "delims=" %%c in ('wsl -d Ubuntu -e lsb_release -cs 2^>nul') do if "%%c"=="noble" set DISTRO=Ubuntu
exit /b

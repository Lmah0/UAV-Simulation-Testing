@echo off
rem Double-click to open the simulator menu.
setlocal
set WSL_UTF8=1
if exist "%~dp0distro.txt" set /p DISTRO=<"%~dp0distro.txt"
if defined DISTRO goto run
echo Your WSL systems:
wsl.exe -l -v
echo.
set /p DISTRO=Type the NAME of the Ubuntu system to use, then press Enter: 
if not defined DISTRO goto end
>"%~dp0distro.txt" echo %DISTRO%
:run
wsl.exe -d %DISTRO% --cd "%~dp0." bash ./sim menu
:end
echo.
pause

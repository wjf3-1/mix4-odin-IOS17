@echo off
setlocal
set "IMG=%~dp0..\boot\odin-unixnu-boot.img"
if not exist "%IMG%" (
    echo Missing %IMG%
    pause
    exit /b 1
)
fastboot devices
fastboot flash boot_a "%IMG%"
if errorlevel 1 (
    echo Flash failed!
    pause
    exit /b 1
)
fastboot reboot
pause

@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0record_pwm_test.ps1" %*
set "pwm_recorder_exit=%errorlevel%"
pause
exit /b %pwm_recorder_exit%

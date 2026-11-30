@echo off
call C:\WinDDKð0.16385.1in\setenv.bat C:\WinDDKð0.16385.1\ fre x64 WLH no_oacr
cd /d %~dp0
build -cZ

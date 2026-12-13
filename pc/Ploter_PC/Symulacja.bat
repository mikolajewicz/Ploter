@echo off
cd /d "%~dp0"
py ploter.py --symulacja
if errorlevel 1 pause

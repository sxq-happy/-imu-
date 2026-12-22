@echo off
chcp 65001 >nul
title BMI270 IMU Monitor
echo Starting BMI270 Monitor at http://127.0.0.1:8765 ...
python "%~dp0imu_monitor.py" --open
pause

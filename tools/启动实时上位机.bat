@echo off
title BMI270 实时上位机 (COM36)
echo 正在启动 BMI270 实时上位机...
echo 浏览器将打开 http://127.0.0.1:8765
start "" http://127.0.0.1:8765
python "%~dp0imu_monitor.py"
pause

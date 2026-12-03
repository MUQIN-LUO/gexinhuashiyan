@echo off
chcp 65001 >nul
echo 正在停止 共享头盔锁 服务...
taskkill /f /im python.exe >nul 2>&1
echo 已停止。
timeout /t 2 /nobreak >nul

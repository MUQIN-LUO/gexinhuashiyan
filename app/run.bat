@echo off
chcp 65001 >nul
cd /d "%~dp0"

echo ============================================
echo   共享头盔锁 - 控制面板
echo ============================================
echo.

rem 先杀掉可能还开着的旧实例
taskkill /f /im python.exe /fi "WINDOWTITLE eq serve.py*" >nul 2>&1

echo [1/3] 启动后台服务...
start "HelmetLockServer" /min python -u serve.py

echo [2/3] 等待服务就绪...
timeout /t 4 /nobreak >nul

echo [3/3] 打开浏览器...
start "" http://127.0.0.1:8765

echo.
echo 服务已启动。窗口最小化在任务栏（标题: HelmetLockServer）。
echo 手机请用 - 页面底部显示的 IP 地址 访问。
echo.
echo 关闭服务：直接关掉那个最小化的窗口，或运行 stop.bat
echo.
pause

@echo off
chcp 65001 >nul
cd /d "%~dp0web"
if not exist "node_modules" (
  echo [RViz2 Web] 首次运行，正在安装前端依赖...
  call npm install
)
echo [RViz2 Web] 启动本地服务并打开浏览器 (自动扫描当前 Wi-Fi / 热点下的车机)...
start "" "http://localhost:5173"
call npm run dev

#!/usr/bin/env bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${ROOT}/web"
if [ ! -d "node_modules" ]; then
  echo "[RViz2 Web] 首次运行，正在安装前端依赖..."
  npm install
fi
echo "[RViz2 Web] 启动服务: http://localhost:5173 （将自动扫描当前 Wi-Fi / 热点下的车机）"
exec npm run dev

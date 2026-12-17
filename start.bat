@echo off
cd /d "%~dp0web"
if not exist "node_modules" (
  echo [RViz2 Web] Installing dependencies...
  call npm install
)
echo [RViz2 Web] Starting server on http://localhost:5173 ...
start "" /min powershell -NoProfile -WindowStyle Hidden -Command "for($i=0;$i -lt 40;$i++){try{$c=New-Object Net.Sockets.TcpClient('127.0.0.1',5173);$c.Close();Start-Process 'http://localhost:5173';break}catch{Start-Sleep -Milliseconds 300}}"
call npm run dev
pause

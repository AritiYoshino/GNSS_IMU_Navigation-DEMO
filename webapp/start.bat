@echo off
rem 启动 GNSS/INS 可视化平台后端并打开浏览器
cd /d "%~dp0"
start "" http://127.0.0.1:8000
python backend\server.py --port 8000

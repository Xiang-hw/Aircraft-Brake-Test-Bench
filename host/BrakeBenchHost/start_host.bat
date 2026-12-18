@echo off
cd /d "%~dp0"
echo Starting BrakeBenchHost Web Console at http://127.0.0.1:8765 ...
python server.py
pause

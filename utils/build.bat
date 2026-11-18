@echo off
cd /d "%~dp0"

pyinstaller --onefile --windowed --name GP30Reader rfid_tag_reader.py
if errorlevel 1 (
    echo [ERROR] build failed
    pause
    exit /b 1
)

echo [INFO] build successful - dist\GP30Reader.exe
pause